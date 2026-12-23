#include "Common.hpp"

// The extension object: made when the frame starts (it reads the properties and links the actions, conditions and
// expressions), updated every frame by Handle(), destroyed when the frame ends.
//
//  - construction, destruction and the per-frame update
//  - the helpers that actions, conditions and expressions share (Resolve, SteerDirection, ...)
//  - the on-screen debug drawing
//
// The actions, conditions and expressions themselves are in Actions.cpp, Conditions.cpp and Expressions.cpp.

///
/// CONSTRUCTION, DESTRUCTION AND THE PER-FRAME UPDATE
///

#ifdef _WIN32
Extension::Extension(RunObject* const _rdPtr, const EDITDATA* const edPtr, const CreateObjectInfo* const cobPtr) :
	rdPtr(_rdPtr), rhPtr(_rdPtr->get_rHo()->get_AdRunHeader()), Runtime(this), FusionDebugger(this)
#elif defined(__ANDROID__)
Extension::Extension(const EDITDATA* const edPtr, const jobject javaExtPtr, const CreateObjectInfo* const cobPtr) :
	javaExtPtr(javaExtPtr, "Extension::javaExtPtr from Extension ctor"),
	Runtime(this, this->javaExtPtr), FusionDebugger(this)
#else
Extension::Extension(const EDITDATA* const edPtr, void* const objCExtPtr, const CreateObjectInfo* const cobPtr) :
	objCExtPtr(objCExtPtr), Runtime(this, objCExtPtr), FusionDebugger(this)
#endif
{
	// The ID numbers are the places in the lists of DarkExt.json. Until the first release they are also the places in
	// the menus; after it they must never change, or events in existing projects break (see the README, "For
	// developers"). test/check_signatures.py checks all of this.
	LinkAction(0, AddObjectsAsObstacles);
	LinkAction(1, AddBackdropObstacles);
	LinkAction(2, RemoveObjectsAsObstacles);
	LinkAction(3, RemoveBackdropObstacles);
	LinkAction(4, RemoveAllObstacles);
	LinkAction(5, RefreshBackdrops);
	LinkAction(6, RefreshBackdropsInArea);
	LinkAction(7, SetBackdropPrecision);
	LinkAction(8, AddObjectsAsTerrain);
	LinkAction(9, AddAreaAsTerrain);
	LinkAction(10, RemoveObjectsFromTerrain);
	LinkAction(11, RemoveAllTerrain);
	LinkAction(12, SetPathfinderSizePercent);
	LinkAction(13, GivePersonalSpace);
	LinkAction(14, RemovePersonalSpace);
	LinkAction(15, RemoveAllPersonalSpace);
	LinkAction(16, MakeObjectsFlee);
	LinkAction(17, StopObjectsFleeing);
	LinkAction(18, SetPathfindingResolution);
	LinkAction(19, RebuildMap);
	LinkAction(20, RebuildMapToFitFrame);
	LinkAction(21, LimitCellsPerFrame);
	LinkAction(22, SetTargetFollowCells);
	LinkAction(23, SetMovingTargetUpdate);
	LinkAction(24, SetMaxChaseDistance);
	LinkAction(25, SetCrowdSpreading);
	LinkAction(26, SetMaskObstacleUpdate);
	LinkAction(27, DebugShowMap);
	LinkAction(28, DebugShowObject);
	LinkAction(29, DebugShowAllObjects);

	LinkCondition(0, PositionIsObstacle);
	LinkCondition(1, ObjectIsOverTerrain);
	LinkCondition(2, ObjectIsOverAnyTerrain);
	LinkCondition(3, ObjectHasClearPath);
	LinkCondition(4, AllObjectsHaveClearPath);
	LinkCondition(5, PathBetweenPositionsIsClear);
	LinkCondition(6, ObjectHasReached);
	LinkCondition(7, AllObjectsHaveReached);
	LinkCondition(8, ObjectIsFleeing);
	LinkCondition(9, ObjectReachedFleeDestination);
	LinkCondition(10, ObjectCanSeeObject);
	LinkCondition(11, LineOfSightBetweenPositions);
	LinkCondition(12, OnWarning);

	LinkExpression(0, IsObstacle);
	LinkExpression(1, ObstacleCells);
	LinkExpression(2, TerrainAt);
	LinkExpression(3, TerrainCostAt);
	LinkExpression(4, Direction);
	LinkExpression(5, DirectionAt);
	LinkExpression(6, DirectionToNearest);
	LinkExpression(7, FleeingDirection);
	LinkExpression(8, PathDistance);
	LinkExpression(9, PathDistanceAt);
	LinkExpression(10, DistanceToNearest);
	LinkExpression(11, NearestTarget);
	LinkExpression(12, HasReached);
	LinkExpression(13, HasPath);
	LinkExpression(14, HasPathAt);
	LinkExpression(15, MapWidth);
	LinkExpression(16, MapHeight);
	LinkExpression(17, CellSize);
	LinkExpression(18, PathMemory);
	LinkExpression(19, RememberedPaths);
	LinkExpression(20, LastWarning);

	// Warnings: a new frame starts, so ones silenced before are given again. "On warning" is triggered for the warnings
	// from here on (including those the properties give just below).
	FlowLog::Log::Get().output = FusionRuntime::DebugOutput;
	FlowLog::Log::Get().ForgetRepeats();
	warningsSeen = FlowLog::Log::Get().Count();

	// Nothing may be thrown out of here: DarkEdif does not catch it, and the game would end
	FP_TRY
	// Properties set in the Fusion editor
	const int cell = (std::max)(2, (int)edPtr->Props.GetPropertyNum("Pathfinding resolution: cell size (pixels)"sv));
	int width = (int)edPtr->Props.GetPropertyNum("Map width (cells, 0 = whole frame)"sv);
	int height = (int)edPtr->Props.GetPropertyNum("Map height (cells, 0 = whole frame)"sv);
	sys.cellsPerFrame = (std::size_t)(std::max)(0, (int)edPtr->Props.GetPropertyNum("Limit path calculations (cells per frame, 0 = no limit)"sv));
	sys.precision = (std::min)((std::max)((int)edPtr->Props.GetPropertyNum("Follow targets every N cells"sv), 1), 64);
	sys.followEvery = (std::min)((std::max)((int)edPtr->Props.GetPropertyNum("Update moving targets every N frames"sv), 1), 600);
	sys.maxChaseDistance = (std::max)(0.f, edPtr->Props.GetPropertyNum("Maximum chase distance (pixels, 0 = no limit)"sv));
	sys.crowdCost = (std::min)((std::max)(edPtr->Props.GetPropertyNum("Crowd spreading (0 = off, 1 to 10)"sv), 0.f), 10.f);
	maskUpdateEvery = (std::min)((std::max)((int)edPtr->Props.GetPropertyNum("Update obstacles from other extensions every N frames"sv), 1), 600);
	readBackdropsOnStart = edPtr->Props.IsPropChecked("Add backdrops as obstacles on start"sv);
	debugShowMap = edPtr->Props.IsPropChecked("Debug: show the map on screen"sv);
	debugShowAll = edPtr->Props.IsPropChecked("Debug: show all object outlines on screen"sv);

	int frameWidth, frameHeight;
	FrameSizeInCells(cell, frameWidth, frameHeight);
	NewMap(width > 0 ? width : frameWidth, height > 0 ? height : frameHeight, cell, 0, 0, "Properties");

	// Shown in Fusion's debugger (when the game is run with the debugger), under this object
	FusionDebugger.AddItemToDebugger(_T("Map: "), nullptr, [](Extension* const ext, std::tstring& out) {
		const FlowPath::Map& m = ext->sys.map;
		out = std::to_tstring(m.width) + _T(" x ") + std::to_tstring(m.height) + _T(" cells of ") + std::to_tstring((int)m.cellSize) +
			_T(" px, ") + std::to_tstring(m.ObstacleCount()) + _T(" hold obstacles");
	}, nullptr, 500);
	FusionDebugger.AddItemToDebugger(_T("Remembered paths: "), 0, [](Extension* const ext) { return (int)ext->sys.fields.size(); }, nullptr, 500);
	FusionDebugger.AddItemToDebugger(_T("Path memory: "), nullptr, [](Extension* const ext, std::tstring& out) {
		char text[64];
		std::snprintf(text, sizeof text, "%.1f of %.0f MB%s", ext->sys.PathMemory() / 1048576.0, ext->sys.memoryBudget / 1048576.0,
			ext->sys.MemoryFull() ? " (full)" : "");
		out = DarkEdif::UTF8ToTString(text);
	}, nullptr, 500);
	FusionDebugger.AddItemToDebugger(_T("Objects with personal space: "), 0, [](Extension* const ext) { return (int)ext->sys.crowd.agents.size(); }, nullptr, 500);
	FusionDebugger.AddItemToDebugger(_T("Last warning: "), nullptr, [](Extension* const, std::tstring& out) {
		const std::string& last = FlowLog::Log::Get().Last();
		out = last.empty() ? std::tstring(_T("none")) : DarkEdif::UTF8ToTString(last);
	}, nullptr, 500);
	FP_CATCH_VOID("Create")
	// Something went wrong before there was a map (out of memory): one cell, so everything else can go on
	if (sys.map.CellCount() == 0)
		sys.ResizeMap(1, 1, 16.f, 0.f, 0.f);
}

Extension::~Extension()
{
	// (debugPainter frees the images it made for drawing)
}

// Objects destroyed while they were obstacles or terrain would otherwise stay on the map for good (and fleeing
// objects in the lists for good).
void Extension::ForgetDestroyedObjects()
{
	for (auto it = objectObstacles.begin(); it != objectObstacles.end();)
	{
		if (Runtime.RunObjPtrFromFixed(it->first))
		{
			++it;
			continue;
		}
		sys.map.AddObjectCells(it->second.cells, -1);
		it = objectObstacles.erase(it);
	}
	for (auto it = maskObstacles.begin(); it != maskObstacles.end();)
	{
		if (Runtime.RunObjPtrFromFixed(it->first))
		{
			++it;
			continue;
		}
		FlowPath::ForgetMaskObstacle(sys.map, it->second);
		it = maskObstacles.erase(it);
	}
	std::vector<int> gone;
	for (const auto& area : sys.map.terrain)
		if (!FlowPath::Map::IsPositionArea(area.first) && !Runtime.RunObjPtrFromFixed((int)area.first))
			gone.push_back((int)area.first);
	for (const int key : gone)
		sys.map.RemoveTerrain(key);
	for (auto it = fleeing.begin(); it != fleeing.end();)
		it = Runtime.RunObjPtrFromFixed(it->first) ? std::next(it) : fleeing.erase(it);
	for (auto it = fleeReached.begin(); it != fleeReached.end();)
		it = Runtime.RunObjPtrFromFixed(it->first) ? std::next(it) : fleeReached.erase(it);
}

// Runs every frame
REFLAG Extension::Handle()
{
	FP_TRY
	if (readBackdropsOnStart)
	{
		readBackdropsOnStart = false;
		AddBackdrops(-1); // (all layers)
	}
	// Backdrop refreshes asked for in the last two frames, read again now that Fusion has added what was pasted
	if (!laterRefreshes.empty())
	{
		const std::vector<LaterRefresh> todo = laterRefreshes;
		laterRefreshes.clear();
		for (LaterRefresh r : todo)
		{
			ReadBackdropsAgain(r.all ? sys.map.AllCells() : sys.map.RectToCells(r.x0, r.y0, r.x1, r.y1));
			if (--r.framesLeft > 0)
				laterRefreshes.push_back(r);
		}
	}
	ForgetDestroyedObjects();
	// Objects added as obstacles by their collision mask: their solid parts may have changed or moved
	if ((!maskObstacles.empty() || AnyWaitsForMask()) && --maskFramesLeft <= 0)
	{
		maskFramesLeft = maskUpdateEvery;
		if (UpdateMaskObstacles())
			sys.map.Refresh();
	}
	// Objects with personal space: note where everybody is this frame
	if (!avoidGroups.empty())
		RefreshAgents();
	WarnBigMap();
	// Forgets path fields nobody asks for any more, and continues calculations within the per-frame limit
	sys.Update();
	// When paths in use had to be dropped for memory in the last frame, say so (once a second at most, and five times
	// in all; see Logger.hpp)
	if (sys.MemoryFull(2) && sys.tick >= nextMemoryWarning)
	{
		nextMemoryWarning = sys.tick + 60;
		FlowLog::Warn("PathMemoryFull", "Path memory limit reached: paths recalculated every frame. The paths in use do not all fit in "
			"%.0f MB (%zu remembered now); fewer different destinations, a bigger cell size or a smaller map help",
			sys.memoryBudget / 1048576.0, sys.fields.size());
	}
	// "On warning", once for each warning since the last frame
	ReportWarnings();

	// On-screen debug drawing: cover the window so Fusion asks the object to draw, and redraw every frame.
	// When it is turned off, one last redraw clears the screen.
	if (DebugDrawingOn() || debugWasShown)
	{
		debugWasShown = DebugDrawingOn();
		// If Fusion never asks the object to draw, say why that usually is
		if (debugWasShown && ++debugFramesWithoutDisplay == 60)
			FlowLog::Warn("DebugNoDisplay", "Debug drawing is on, but Fusion has not asked the object to draw for 60 frames. "
				"If the object was in this frame before this version, delete it and insert it again; also check it is visible (not hidden by an event or at start).");
		DebugCoverWindow();
		rdPtr->get_roc()->set_changed(true);
		return REFLAG::DISPLAY;
	}
	return REFLAG::NONE;
	FP_CATCH("Handle", REFLAG::NONE)
}

// On a big map, working out one path takes long enough to be seen as a stutter (14 ms for 512 x 512 cells on a fast
// computer; a game at 60 frames per second has 16 for everything). When as much as that was done in one frame and the
// work is not spread over frames, says once what helps.
void Extension::WarnBigMap()
{
	constexpr std::size_t BigMap = 100000, MuchWork = 250000; // cells
	const std::size_t cells = sys.map.CellCount(), built = sys.CellsBuiltThisFrame();
	if (bigMapWarned || sys.cellsPerFrame != 0 || cells <= BigMap || built <= MuchWork)
		return;
	bigMapWarned = true;
	FlowLog::Warn("BigMap", "This map has %d cells, and %d were gone through for paths in one frame, which can make the game stutter. "
		"\"Limit path calculations per frame\" spreads that over frames: try %d, a quarter of the map", (int)cells, (int)built, (int)(cells / 4));
}

// Triggers "On warning" once for each warning given since the last time (at most FlowLog::Log::MaxKept per frame:
// a warning given by the events of "On warning" itself waits for the next frame). Not done the moment a warning is
// given, because that is often in the middle of another action, condition or expression.
void Extension::ReportWarnings()
{
	const FlowLog::Log& log = FlowLog::Log::Get();
	const int until = log.Count();
	std::string w;
	while (warningsSeen < until && log.Next(warningsSeen, w))
	{
		currentWarning = w;
		Runtime.GenerateEvent(OnWarningId);
	}
	currentWarning.clear(); // (outside "On warning", LastWarning$ gives the latest)
}

#if DARKEDIF_DISPLAY_TYPE == DARKEDIF_DISPLAY_MANUAL

void Extension::Display()
{
	// Called by Fusion when it draws this object: the on-screen debug drawing (end of this file)
	FP_TRY
	debugFramesWithoutDisplay = 0;
	if (DebugDrawingOn())
		DebugDraw();
	FP_CATCH_VOID("Display")
}


// DarkEdif asks for these too: Fusion works out the object's rectangle itself, and as the object draws itself (Display)
// it has no image or collision mask to give.
void Extension::GetZoneInfos() {}
DarkEdif::Surface* Extension::GetDisplaySurface() { return nullptr; }
DarkEdif::CollisionMask* Extension::GetCollisionMask(std::uint32_t) { return nullptr; }

#endif // DARKEDIF_DISPLAY_MANUAL

// DarkEdif calls these for an ID without a function (a DarkExt.json that does not match the Link calls above, which
// check_signatures.py prevents). A warning, not a message box: that would stop a player's game.
void Extension::UnlinkedAction(int ID)
{
	FlowLog::Warn("UnlinkedAction", "Action %d is unknown to this version of the extension", ID);
}

long Extension::UnlinkedCondition(int ID)
{
	FlowLog::Warn("UnlinkedCondition", "Condition %d is unknown to this version of the extension", ID);
	return 0;
}

long Extension::UnlinkedExpression(int ID)
{
	FlowLog::Warn("UnlinkedExpression", "Expression %d is unknown to this version of the extension", ID);
	// (a string expression must give a string: Fusion would crash on none)
	if ((std::size_t)ID < Edif::SDK->ExpressionInfos.size() && Edif::SDK->ExpressionInfos[ID]->Flags.ef == ExpReturnType::String)
		return (long)Runtime.CopyString(_T(""));
	return 0;
}

///
/// SHARED BY ACTIONS, CONDITIONS AND EXPRESSIONS
///

// Looks up an object by its Fixed value (Fixed("Enemy") in the expression editor).
// Gives its hotspot position, the radius pathfinding should use for it (its own size, scaled by the size percent)
// and, optionally, its current Fusion direction (0-31, -1 if unknown).
bool Extension::Resolve(int fixedValue, float& x, float& y, float& radius, int* currentDirection)
{
	if (fixedValue == 0 || fixedValue == -1)
	{
		FlowLog::Warn("ResolveInvalid", "Fixed value %d is not an object: the object may not exist (yet), or Fixed(\"...\") was used on an object type without instances", fixedValue);
		return false;
	}
	auto ro = Runtime.RunObjPtrFromFixed(fixedValue);
	if (!ro)
	{
		FlowLog::Warn("ResolveGone", "Fixed value %d could not be turned into an object: it has been destroyed, or does not exist yet", fixedValue);
		return false;
	}
	HeaderObject* const ho = ro->get_rHo();
	x = (float)ho->get_X();
	y = (float)ho->get_Y();
	radius = PathRadius(ho, sizePercent);
	if (debugShowAll)
		DebugNoteType(ho);

	if (currentDirection)
	{
		// Fusion's own direction number for this object (0-31); the roc structure is null for objects without movement
		rCom* const roc = ro->get_roc();
		*currentDirection = roc ? (((roc->get_dir() % 32) + 32) % 32) : -1;
	}
	return true;
}

// "Show all object outlines": remembers the object type of an object the pathfinder works with (a short list)
void Extension::DebugNoteType(HeaderObject* ho)
{
	const short oil = rhPtr->GetOIListIndexFromOi(ho->get_Oi());
	if (oil >= 0 && std::find(debugSeenTypes.begin(), debugSeenTypes.end(), oil) == debugSeenTypes.end())
		debugSeenTypes.push_back(oil);
}

// Collects every instance of the objects that keep their distance from each other (all instances, whatever is
// currently picked, including ones created since) into the crowd.
void Extension::RefreshAgents()
{
	sys.crowd.Clear();
	const auto addInstances = [this](const AvoidGroup& g)
	{
		for (auto pObj : DarkEdif::ObjectIterator(rhPtr, g.oil, DarkEdif::Selection::All))
		{
			if (!pObj)
				continue;
			HeaderObject* const ho = pObj->get_rHo();
			if (!ho)
				continue;
			FlowPath::Agent a;
			a.id = ho->GetFixedValue();
			a.x = (float)ho->get_X();
			a.y = (float)ho->get_Y();
			a.r = g.radius > 0.f ? g.radius : InscribedRadius(ho); // personal space around the hotspot, when there is room
			a.rMin = g.minRadius > 0.f ? (std::min)(g.minRadius, a.r) : -1.f; // when crowded (see System::UpdateSpacing)
			a.pathR = PathRadius(ho, sizePercent);                 // what pathfinding uses for this object
			sys.crowd.Add(a); // Crowd ignores unusable values (not finite, absurd sizes)
		}
	};
	// An object can be in here twice, by its own type and through a qualifier (a negative list number). It counts once,
	// as it was added first (Crowd::Rebuild): its own type's personal space goes before a qualifier's.
	for (const AvoidGroup& g : avoidGroups)
		if (g.oil >= 0) addInstances(g);
	for (const AvoidGroup& g : avoidGroups)
		if (g.oil < 0) addInstances(g);
	sys.crowd.Rebuild();
	sys.UpdateSpacing();
}

// Reaching the destination. A crowd can never all stand on the target: it clumps up around it. So "reached" means: within `distance` pixels of
// the target by path, or touching (with the personal-space circle) a chain of crowd members that leads to one that
// is, while that clump is packed round the target (so a long queue with room left in front keeps moving; see
// System::CrowdReached). The answer for the whole crowd is worked out once per tick and target.
const std::vector<char>& Extension::ReachedSet(int fixedB, float bx, float by, int distance)
{
	// (the crowd changes size when personal space is given or removed during the frame: answer afresh then)
	const std::size_t count = sys.crowd.agents.size();
	if (reachAnswersTick != sys.tick || reachAnswersAgents != count)
	{
		reachAnswers.clear();
		reachAnswersTick = sys.tick;
		reachAnswersAgents = count;
	}
	for (const ReachAnswer& a : reachAnswers)
		if (a.fixedB == fixedB && a.distance == distance)
			return a.reached;
	reachAnswers.push_back({ fixedB, distance, sys.CrowdReached(bx, by, fixedB, (float)distance) });
	return reachAnswers.back().reached;
}

bool Extension::ReachedDestination(int fixedA, float ax, float ay, float aRadius, int fixedB, float bx, float by, int distance)
{
	distance = (std::max)(distance, 0);
	if (const FlowPath::Agent* self = sys.crowd.Find(fixedA))
	{
		const std::vector<char>& set = ReachedSet(fixedB, bx, by, distance);
		const std::size_t idx = (std::size_t)(self - sys.crowd.agents.data());
		if (idx < set.size())
			return set[idx] != 0;
	}
	// Not part of a crowd: judged on its own
	const FlowPath::Sample s = sys.Query(ax, ay, bx, by, aRadius, fixedB);
	return s.reachable && s.distance <= (float)distance;
}

// Shared by the object expressions that give a direction (Direction, DirectionToNearest, FleeingDirection).
float Extension::SteerDirection(int fixedA, float ax, float ay, float aRadius, int currentDir, FlowPath::Sample sample, int directions)
{
	// Keep distance from the other objects of the crowd (the object asking is excluded), without being pushed into
	// walls. A mover that has no path at all is still pushed apart from its neighbours, so they don't stack up.
	if (const FlowPath::Agent* self = sys.crowd.Find(fixedA))
	{
		const FlowPath::Vec2 push = sys.crowd.Separation(*self);
		if (!FlowPath::SeparateWithoutPath(sample, push))
			FlowPath::ApplyCrowd(sys.map, aRadius, ax, ay, sample, push);
	}
	// An object on its way that has not moved for a while: its body is probably stuck against a wall
	const bool onItsWay = sample.reachable && !sample.atTarget && (sample.vec.x != 0.f || sample.vec.y != 0.f);
	if (onItsWay && sys.unstick.Note(fixedA, ax, ay, sys.tick))
	{
		const auto ro = Runtime.RunObjPtrFromFixed(fixedA);
		FlowPath::BodyRect body;
		if (ro && ObjectRect(rhPtr, ro->get_rHo(), body.left, body.top, body.right, body.bottom))
			sys.unstick.Help(sys.map, fixedA, body, directions, sys.tick, sample);
	}
	const float result = FlowPath::FormatDirection(sample, directions);
	if (result >= 0.f || currentDir < 0)
		return result;

	// No path, already arrived, or safe: hand back the object's own current direction, so it keeps its heading
	// instead of receiving an invalid value. (Use HasPath / PathDistance if you need to react to these cases.)
	return (directions <= 1 || directions >= 360) ? (float)currentDir * 11.25f : (float)currentDir;
}

// The nearest of several destinations. One field leads to every instance of the target object at once, so each
// object heads for whichever is nearest by path. The Fixed value of any instance stands for all instances of that
// object. The field is shared by every object of the same size and recalculated when an instance is created,
// destroyed or moves to another cell.
const std::vector<FlowPath::Target>* Extension::InstancesOf(int fixedValue, int& groupId)
{
	if (fixedValue == 0 || fixedValue == -1)
	{
		FlowLog::Warn("NearestInvalid", "Fixed value %d is not an object: give the Fixed value of any instance of the objects to look for", fixedValue);
		return nullptr;
	}
	auto ro = Runtime.RunObjPtrFromFixed(fixedValue);
	HeaderObject* const any = ro ? ro->get_rHo() : nullptr;
	if (!any)
	{
		FlowLog::Warn("NearestGone", "Fixed value %d could not be turned into an object: it has been destroyed, or does not exist yet", fixedValue);
		return nullptr;
	}
	objInfoList* const type = any->get_OiList();
	const short oi = any->get_Oi();
	groupId = oi;
	if (instanceListsTick != sys.tick)
	{
		instanceLists.clear();
		instanceListsTick = sys.tick;
	}
	for (const InstanceList& l : instanceLists)
		if (l.key == oi)
			return &l.targets;

	// Every instance of the type, picked or not: from the type's first instance along the chain of the next ones
	InstanceList list;
	list.key = oi;
	int guard = 0;
	for (short n = type ? type->get_Object() : (short)-1; n >= 0 && guard < 100000; ++guard)
	{
		auto obj = rhPtr->GetObjectListOblOffsetByIndex((std::size_t)n);
		HeaderObject* const ho = obj ? obj->get_rHo() : nullptr;
		if (!ho)
			break;
		n = ho->get_NumNext();
		if ((ho->get_Flags() & HeaderObjectFlags::Destroyed) != HeaderObjectFlags::None)
			continue; // (destroyed in this frame, still in the list until the frame ends)
		FlowPath::Target t;
		t.id = ho->GetFixedValue();
		t.x = (float)ho->get_X();
		t.y = (float)ho->get_Y();
		list.targets.push_back(t);
	}
	instanceLists.push_back(std::move(list));
	return &instanceLists.back().targets;
}

// Shared by the three "nearest" expressions: asking all three for the same objects in one frame costs one lookup each.
FlowPath::Sample Extension::AskNearest(int fixedA, int fixedAnyTarget, float& ax, float& ay, float& aRadius, int* currentDirection, int* nearestId)
{
	if (nearestId)
		*nearestId = FlowPath::System::NoTarget;
	int group = 0;
	if (!Resolve(fixedA, ax, ay, aRadius, currentDirection))
		return FlowPath::Sample();
	const std::vector<FlowPath::Target>* const targets = InstancesOf(fixedAnyTarget, group);
	if (!targets)
		return FlowPath::Sample();
	return sys.QueryNearest(ax, ay, aRadius, group, *targets, nearestId);
}

// Objects told to flee ("Make object flee from object"). The object runs from all the threat instances it was told to
// flee from at once, so it never runs from one into another (see System::QueryFleeMany in FlowField.hpp). It stops
// fleeing once it is the safe distance away from all of them by path, or has reached the best spot it can (the
// farthest it can get, a corner it cannot leave, or as close as the others let it get), so it never stands pushing
// into a wall or its neighbours. When a threat is gone (destroyed), it keeps fleeing from where it last was, until it
// is that far from there too (or "Stop fleeing" is used).
bool Extension::StillFleeing(int fixedValue, float x, float y, float radius, FlowPath::Sample* answer)
{
	const auto it = fleeing.find(fixedValue);
	if (it == fleeing.end())
		return false;
	FleeState& f = it->second;
	// Where its threats are now; one that is gone stays where it was last seen
	for (FlowPath::Target& t : f.threats)
		if (const auto obj = Runtime.RunObjPtrFromFixed(t.id))
			if (HeaderObject* const ho = obj->get_rHo())
			{
				t.x = (float)ho->get_X();
				t.y = (float)ho->get_Y();
			}
	if (f.threats.empty())
	{
		fleeing.erase(it);
		return false;
	}
	const FlowPath::Sample s = sys.QueryFleeMany(x, y, radius, f.group, f.threats, f.safeDistance, f.stretch);
	// Safe, at the best spot it can reach, or no longer getting anywhere (the spot it runs to is taken by others, or
	// it is pinned in a corner by them): fleeing is over, it has arrived.
	// (No answer yet, while the fields are still being calculated, is not the end.)
	if (s.safe || s.atTarget || (s.reachable && f.progress.Stalled(s, sys.tick, sys.map.cellSize)))
	{
		fleeing.erase(it);
		fleeReached[fixedValue] = { x, y };
		return false;
	}
	if (answer)
		*answer = s;
	return true;
}

///
/// ON-SCREEN DEBUG DRAWING
///
// Fusion only asks an object to draw itself when it is on screen, so while debug drawing is on the (invisible)
// object is stretched over the visible window every frame. When Fusion then calls Display(), what to draw is collected
// here as filled rectangles, and drawn straight onto the game window by debugPainter (Runtime.cpp). Objects drawn in
// front of this object (a higher layer, or in front on the same layer) can cover the drawing.

static_assert(DARKEDIF_DISPLAY_TYPE == DARKEDIF_DISPLAY_MANUAL, "Debug drawing needs the manual display type (OEFLAGS SPRITES + MANUAL_DISPLAY_EXT)");

void Extension::DebugCoverWindow()
{
	HeaderObject* const ho = rdPtr->get_rHo();
	const bool on = DebugDrawingOn();
	int wx, wy, ww, wh;
	FusionRuntime::WindowRect(rhPtr, wx, wy, ww, wh);
	ho->SetSize(on ? (std::max)(1, ww) : 1, on ? (std::max)(1, wh) : 1);
	ho->SetPosition(wx + ho->get_ImgXSpot(), wy + ho->get_ImgYSpot());
}

void Extension::DebugDraw()
{
	int wx, wy, ww, wh;
	FusionRuntime::WindowRect(rhPtr, wx, wy, ww, wh);
	if (ww <= 0 || wh <= 0)
		return;
	sys.map.Refresh();

	std::vector<FlowPath::DebugFill>& fills = debugFills;
	fills.clear();
	const float vx0 = (float)wx, vy0 = (float)wy, vx1 = (float)(wx + ww), vy1 = (float)(wy + wh);
	if (debugShowMap)
		FlowPath::CollectDebugCells(sys.map, vx0, vy0, vx1, vy1, fills);

	// Each shown object type, in a colour of its own: a line round the space its hotspot can reach for its size, and
	// per instance its pathfinding size (a circle in the same colour), personal space (green), rectangle (dark red)
	// and hotspot (magenta cross).
	// The chosen object types, and with "all object outlines" every type the pathfinder works with
	std::vector<short> shown(debugObjects);
	if (debugShowAll)
	{
		const auto add = [&](short oil) { if (oil >= 0 && std::find(shown.begin(), shown.end(), oil) == shown.end()) shown.push_back(oil); };
		for (const short oil : debugSeenTypes) add(oil);
		for (const AvoidGroup& g : avoidGroups) // (each object type of a qualifier)
			for (objInfoList* const type : DarkEdif::QualifierOIListIterator(rhPtr, g.oil, DarkEdif::Selection::All))
				if (type) add(rhPtr->GetOIListIndexFromOi(type->get_Oi()));
	}
	for (std::size_t n = 0; n < shown.size(); ++n)
	{
		const short oil = shown[n];
		const FlowPath::Rgba color = FlowPath::DebugTypeColor(n);
		std::vector<HeaderObject*> objects;
		float radius = 0.f;
		for (auto pObj : DarkEdif::ObjectIterator(rhPtr, oil, DarkEdif::Selection::All))
		{
			if (!pObj)
				continue;
			HeaderObject* const ho = pObj->get_rHo();
			if (!ho)
				continue;
			objects.push_back(ho);
			radius = (std::max)(radius, PathRadius(ho, sizePercent));
		}
		if (radius > 0.f)
			FlowPath::CollectDebugReach(sys.map, radius, color, (int)n, vx0, vy0, vx1, vy1, fills);
		for (HeaderObject* const ho : objects)
		{
			const float x = (float)ho->get_X(), y = (float)ho->get_Y();
			float left, top, right, bottom;
			if (ObjectRect(rhPtr, ho, left, top, right, bottom))
				FlowPath::CollectDebugOutline(left, top, right, bottom, FlowPath::Rgba{ 160, 0, 0, 255 }, fills);
			FlowPath::CollectDebugCircle(x, y, PathRadius(ho, sizePercent), color, fills);
			if (const FlowPath::Agent* agent = sys.crowd.Find(ho->GetFixedValue()))
				FlowPath::CollectDebugCircle(agent->x, agent->y, agent->r, FlowPath::Rgba{ 60, 220, 60, 255 }, fills);
			const FlowPath::Rgba cross{ 255, 0, 255, 255 };
			fills.push_back({ (int)x - 4, (int)y, (int)x + 5, (int)y + 1, cross });
			fills.push_back({ (int)x, (int)y - 4, (int)x + 1, (int)y + 5, cross });
		}
	}

	// The status lines at the top left of the window
	const bool noMask = std::any_of(objectObstacles.begin(), objectObstacles.end(), [this](const auto& kv) { return CoversTheMap(kv.second); });
	FlowPath::CollectDebugStatus(sys, wx + 4, wy + 4, fills, noMask ? "NO COLLISION MASK: A WHOLE OBJECT IS AN OBSTACLE (TURN ON ITS COLLISION)" : nullptr);

	debugPainter.Draw(rhPtr, fills);
}
