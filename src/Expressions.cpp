#include "Common.hpp"

// Looks up an object by its Fixed value (Fixed("Enemy") in the expression editor).
// Gives its hotspot position, the radius pathfinding should use for it (its own size, scaled by the size percent)
// and, optionally, its current Fusion direction (0-31, -1 if unknown).
bool Extension::Resolve(int fixedValue, float& x, float& y, float& radius, int* currentDirection)
{
#ifdef _WIN32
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
		*currentDirection = roc ? (((roc->rcDir % 32) + 32) % 32) : -1;
	}
	return true;
#else
	(void)fixedValue; (void)x; (void)y; (void)radius; (void)currentDirection;
	return false;
#endif
}

// "Show all object outlines": remembers the object type of an object the pathfinder works with (a short list)
void Extension::DebugNoteType(HeaderObject* ho)
{
#ifdef _WIN32
	const short oil = rhPtr->GetOIListIndexFromOi(ho->get_Oi());
	if (oil >= 0 && std::find(debugSeenTypes.begin(), debugSeenTypes.end(), oil) == debugSeenTypes.end())
		debugSeenTypes.push_back(oil);
#else
	(void)ho;
#endif
}

// Collects every instance of the objects that keep their distance from each other (all instances, whatever is
// currently picked, including ones created since) into the crowd.
void Extension::RefreshAgents()
{
	FlowLog::Mark(FlowLog::C_RefreshAgents, (int)avoidGroups.size());
	sys.crowd.Clear();
#ifdef _WIN32
	for (const AvoidGroup& g : avoidGroups)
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
#endif
	sys.crowd.Rebuild();
	sys.UpdateSpacing();
}

// ---- Reaching the destination ----------------------------------------------------------------------------------
// A crowd can never all stand on the target: it clumps up around it. So "reached" means: within `distance` pixels of
// the target by path, or touching (with the personal-space circle) a chain of crowd members that leads to one that
// is, while that clump is packed round the target (so a long queue with room left in front keeps moving; see
// System::CrowdReached). The answer for the whole crowd is worked out once per tick and target.
const std::vector<char>& Extension::ReachedSet(int fixedB, float bx, float by, int distance)
{
	const std::size_t count = sys.crowd.agents.size();
	if (reachCache.tick != sys.tick || reachCache.fixedB != fixedB || reachCache.distance != distance || reachCache.agents != count)
	{
		reachCache.reached = sys.CrowdReached(bx, by, fixedB, (float)distance);
		reachCache.tick = sys.tick; reachCache.fixedB = fixedB; reachCache.distance = distance; reachCache.agents = count;
	}
	return reachCache.reached;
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

// 1 if the object has reached its destination (see above), otherwise 0. Evaluated per instance inside an action.
int Extension::HasReached(int fixedA, int fixedB, int distance)
{
	FlowLog::Mark(FlowLog::C_HasReached, fixedA, fixedB, (float)distance);
	FP_TRY
	float ax, ay, ar, bx, by, br;
	if (!Resolve(fixedA, ax, ay, ar) || !Resolve(fixedB, bx, by, br))
		return 0;
	return ReachedDestination(fixedA, ax, ay, ar, fixedB, bx, by, distance) ? 1 : 0;
	FP_CATCH("HasReached", 0)
}

// ---- Direction -------------------------------------------------------------------------------------------------
// Every question goes to the path field of the target's cell (made on first use and shared by everyone heading
// there), so the cost per call stays the same however many objects ask. Asking HasPath, PathDistance and Direction
// for the same two objects in one frame works the path out once (see System::Query).

float Extension::Direction(int fixedA, int fixedB, int directions)
{
	FlowLog::Mark(FlowLog::C_Direction, fixedA, fixedB, (float)directions);
	FP_TRY
	float ax, ay, ar, bx, by, br;
	int currentDir = -1;
	if (!Resolve(fixedA, ax, ay, ar, &currentDir) || !Resolve(fixedB, bx, by, br))
		return -1.f;
	return SteerDirection(fixedA, ax, ay, ar, currentDir, sys.Query(ax, ay, bx, by, ar, fixedB), directions);
	FP_CATCH("Direction", -1.f)
}

// Shared by the object expressions that give a direction (Direction, DirectionToNearest, FleeDirection).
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
	const float result = FlowPath::FormatDirection(sample, directions);
	if (result >= 0.f || currentDir < 0)
		return result;

	// No path, already arrived, or safe: hand back the object's own current direction, so it keeps its heading
	// instead of receiving an invalid value. (Use HasPath / PathDistance if you need to react to these cases.)
	return (directions <= 1 || directions >= 360) ? (float)currentDir * 11.25f : (float)currentDir;
}

float Extension::DirectionAt(float ax, float ay, float bx, float by, float radius, int directions)
{
	FlowLog::Mark(FlowLog::C_DirectionAt, (int)ax, (int)ay, bx, by);
	FP_TRY
	return FlowPath::FormatDirection(sys.Query(ax, ay, bx, by, radius), directions);
	FP_CATCH("DirectionAt", -1.f)
}

// ---- Distance and reachability -----------------------------------------------------------------------------------

float Extension::PathDistance(int fixedA, int fixedB)
{
	FlowLog::Mark(FlowLog::C_PathDistance, fixedA, fixedB);
	FP_TRY
	float ax, ay, ar, bx, by, br;
	if (!Resolve(fixedA, ax, ay, ar) || !Resolve(fixedB, bx, by, br))
		return -1.f;
	const FlowPath::Sample s = sys.Query(ax, ay, bx, by, ar, fixedB);
	return s.reachable ? s.distance : -1.f;
	FP_CATCH("PathDistance", -1.f)
}

float Extension::PathDistanceAt(float ax, float ay, float bx, float by, float radius)
{
	FlowLog::Mark(FlowLog::C_PathDistanceAt, (int)ax, (int)ay, bx, by);
	FP_TRY
	const FlowPath::Sample s = sys.Query(ax, ay, bx, by, radius);
	return s.reachable ? s.distance : -1.f;
	FP_CATCH("PathDistanceAt", -1.f)
}

// 1 only for a clear path: one that exists and leads to the target itself (not just to the nearest spot the
// object can reach when the target stands in a wall or somewhere too narrow for it).
int Extension::HasPath(int fixedA, int fixedB)
{
	FlowLog::Mark(FlowLog::C_HasPath, fixedA, fixedB);
	FP_TRY
	float ax, ay, ar, bx, by, br;
	if (!Resolve(fixedA, ax, ay, ar) || !Resolve(fixedB, bx, by, br))
		return 0;
	return sys.Query(ax, ay, bx, by, ar, fixedB).Clear() ? 1 : 0;
	FP_CATCH("HasPath", 0)
}

int Extension::HasPathAt(float ax, float ay, float bx, float by, float radius)
{
	FlowLog::Mark(FlowLog::C_HasPathAt, (int)ax, (int)ay, bx, by);
	FP_TRY
	return sys.Query(ax, ay, bx, by, radius).Clear() ? 1 : 0;
	FP_CATCH("HasPathAt", 0)
}

// ---- Nearest of several destinations ------------------------------------------------------------------------------
// One field leads to every instance of the target object at once, so each object heads for whichever is nearest by
// path. Pass the Fixed value of any instance: it stands for all instances of that object. The field is shared by
// every object of the same size and recalculated when an instance is created, destroyed or moves to another cell.

const std::vector<FlowPath::Target>* Extension::InstancesOf(int fixedValue, int& groupId)
{
#ifdef _WIN32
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
		FlowPath::Target t;
		t.id = ho->GetFixedValue();
		t.x = (float)ho->get_X();
		t.y = (float)ho->get_Y();
		list.targets.push_back(t);
		n = ho->get_NumNext();
	}
	instanceLists.push_back(std::move(list));
	return &instanceLists.back().targets;
#else
	(void)fixedValue; (void)groupId;
	return nullptr;
#endif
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

float Extension::DirectionToNearest(int fixedA, int fixedAnyTarget, int directions)
{
	FlowLog::Mark(FlowLog::C_DirectionToNearest, fixedA, fixedAnyTarget, (float)directions);
	FP_TRY
	float ax, ay, ar;
	int currentDir = -1;
	const FlowPath::Sample s = AskNearest(fixedA, fixedAnyTarget, ax, ay, ar, &currentDir, nullptr);
	if (!s.reachable && currentDir < 0)
		return -1.f;
	return SteerDirection(fixedA, ax, ay, ar, currentDir, s, directions);
	FP_CATCH("DirectionToNearest", -1.f)
}

// The path length to the nearest instance, or -1 if none can be reached.
float Extension::DistanceToNearest(int fixedA, int fixedAnyTarget)
{
	FlowLog::Mark(FlowLog::C_DistanceToNearest, fixedA, fixedAnyTarget);
	FP_TRY
	float ax, ay, ar;
	const FlowPath::Sample s = AskNearest(fixedA, fixedAnyTarget, ax, ay, ar, nullptr, nullptr);
	return s.reachable ? s.distance : -1.f;
	FP_CATCH("DistanceToNearest", -1.f)
}

// The Fixed value of the nearest instance (by path), or -1 if none can be reached.
int Extension::NearestTarget(int fixedA, int fixedAnyTarget)
{
	FlowLog::Mark(FlowLog::C_NearestTarget, fixedA, fixedAnyTarget);
	FP_TRY
	float ax, ay, ar;
	int id = FlowPath::System::NoTarget;
	AskNearest(fixedA, fixedAnyTarget, ax, ay, ar, nullptr, &id);
	return id != FlowPath::System::NoTarget ? id : -1;
	FP_CATCH("NearestTarget", -1)
}

// ---- Fleeing --------------------------------------------------------------------------------------------------------
// The direction away from a threat along real paths, avoiding dead ends (see System::QueryFlee in FlowField.hpp).
// Once the object is safeDistance pixels from the threat by path, it is safe: FleeDirection then gives the object's
// own current direction (like Direction once there), FleeDirectionAt gives -1. stretch: 1 = straight away from the
// threat, even into a corner; 1.5 to 2 = willing to slip past the threat to reach better escape routes.

float Extension::FleeDirection(int fixedA, int fixedThreat, int safeDistance, float stretch, int directions)
{
	FlowLog::Mark(FlowLog::C_FleeDirection, fixedA, fixedThreat, (float)safeDistance, stretch);
	FP_TRY
	float ax, ay, ar, tx, ty, tr;
	int currentDir = -1;
	if (!Resolve(fixedA, ax, ay, ar, &currentDir) || !Resolve(fixedThreat, tx, ty, tr))
		return -1.f;
	return SteerDirection(fixedA, ax, ay, ar, currentDir, sys.QueryFlee(ax, ay, tx, ty, ar, (float)safeDistance, stretch, fixedThreat), directions);
	FP_CATCH("FleeDirection", -1.f)
}

// ---- Objects told to flee ("Make object flee from object") -----------------------------------------------------------
// The object runs from all the threat instances it was told to flee from at once, so it never runs from one into
// another. It stops fleeing once it is the safe distance away from all of them by path, or has reached the best spot
// it can (the farthest it can get, a corner it cannot leave, or as close as the others let it get), so it never
// stands pushing into a wall or its neighbours. When a threat is gone (destroyed), it keeps fleeing from where it
// last was, until it is that far from there too (or "Stop fleeing" is used).

bool Extension::StillFleeing(int fixedValue, float x, float y, float radius, FlowPath::Sample* answer)
{
	const auto it = fleeing.find(fixedValue);
	if (it == fleeing.end())
		return false;
	FleeState& f = it->second;
#ifdef _WIN32
	// Where its threats are now; one that is gone stays where it was last seen
	for (FlowPath::Target& t : f.threats)
		if (RunObject* const obj = Runtime.RunObjPtrFromFixed(t.id))
			if (HeaderObject* const ho = obj->get_rHo())
			{
				t.x = (float)ho->get_X();
				t.y = (float)ho->get_Y();
			}
#endif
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

// The direction for an object that was told to flee; once it is safe (or was never told to flee), its own current
// direction, like Direction once arrived. Use the "is fleeing" condition to choose between this and chasing.
float Extension::FleeingDirection(int fixedA, int directions)
{
	FlowLog::Mark(FlowLog::C_FleeingDirection, fixedA, 0, (float)directions);
	FP_TRY
	float ax, ay, ar;
	int currentDir = -1;
	if (!Resolve(fixedA, ax, ay, ar, &currentDir))
		return -1.f;
	FlowPath::Sample s;
	StillFleeing(fixedA, ax, ay, ar, &s);
	return SteerDirection(fixedA, ax, ay, ar, currentDir, s, directions);
	FP_CATCH("FleeingDirection", -1.f)
}

float Extension::FleeDirectionAt(float x, float y, float threatX, float threatY, float radius, int safeDistance, float stretch, int directions)
{
	FlowLog::Mark(FlowLog::C_FleeDirectionAt, (int)x, (int)y, threatX, threatY);
	FP_TRY
	return FlowPath::FormatDirection(sys.QueryFlee(x, y, threatX, threatY, radius, (float)safeDistance, stretch), directions);
	FP_CATCH("FleeDirectionAt", -1.f)
}

// ---- Map information (handy for checking that the map looks the way you expect) ----------------------------------

int Extension::IsObstacle(float x, float y)
{
	FlowLog::Mark(FlowLog::C_IsObstacle, (int)x, (int)y);
	FP_TRY
	sys.map.Refresh();
	return sys.map.IsObstacle(sys.map.CellX(x), sys.map.CellY(y)) ? 1 : 0;
	FP_CATCH("IsObstacle", 0)
}

// The name of the terrain at a position ("" where there is none, or outside the map).
const TCHAR* Extension::TerrainAt(float x, float y)
{
	FlowLog::Mark(FlowLog::C_TerrainAt, (int)x, (int)y);
	std::string name;
	FP_TRY
	sys.map.Refresh();
	const int cx = sys.map.CellX(x), cy = sys.map.CellY(y);
	if (sys.map.InBounds(cx, cy))
		name = sys.map.TerrainName(sys.map.TerrainTypeFor(sys.map.Index(cx, cy)));
	FP_CATCH("TerrainAt", Runtime.CopyString(_T("")))
	return Runtime.CopyString(DarkEdif::UTF8ToTString(name).c_str());
}

// The terrain's cost multiplier at a position (1 where there is none, or outside the map).
float Extension::TerrainCostAt(float x, float y)
{
	FlowLog::Mark(FlowLog::C_TerrainCostAt, (int)x, (int)y);
	FP_TRY
	sys.map.Refresh();
	const int cx = sys.map.CellX(x), cy = sys.map.CellY(y);
	return sys.map.InBounds(cx, cy) ? sys.map.TerrainCostFor(sys.map.Index(cx, cy)) : 1.f;
	FP_CATCH("TerrainCostAt", 1.f)
}

int Extension::MapWidth() { return sys.map.width; }
int Extension::MapHeight() { return sys.map.height; }
int Extension::CellSize() { return (int)sys.map.cellSize; }

// How many cells hold an obstacle (a backdrop or an object).
int Extension::ObstacleCells()
{
	FP_TRY
	sys.map.Refresh();
	return (int)std::count_if(sys.map.obstacle.begin(), sys.map.obstacle.end(), [](std::uint8_t o) { return o != 0; });
	FP_CATCH("ObstacleCells", 0)
}

int Extension::RememberedDestinations() { return (int)sys.fields.size(); }

// ---- Text ---------------------------------------------------------------------------------------------------------

// The last error the extension logged (empty if there was none).
const TCHAR* Extension::LastError()
{
	return Runtime.CopyString(DarkEdif::UTF8ToTString(FlowLog::Logger::Get().LastError()).c_str());
}

// The current state in a few lines, then the most recent log messages (oldest first). For a String object.
const TCHAR* Extension::Diagnostics()
{
	FlowLog::Mark(FlowLog::C_Text);
	std::string text;
	FP_TRY
	const BackdropRead& b = lastBackdropRead;
	char backdrops[160];
	if (b.count == 0)
		std::snprintf(backdrops, sizeof backdrops, "not read yet");
	else
		std::snprintf(backdrops, sizeof backdrops, "read %d times; last time %d of %d cells held an obstacle (%s)",
			b.count, b.obstacles, b.cells, b.layer < 0 ? "all layers" : ("layer " + std::to_string(b.layer + 1)).c_str());
	char chase[40], cells[60];
	if (sys.maxChaseDistance > 0.f) std::snprintf(chase, sizeof chase, "%.0f px", sys.maxChaseDistance);
	else std::snprintf(chase, sizeof chase, "no limit");
	if (sys.cellsPerFrame > 0) std::snprintf(cells, sizeof cells, "at most %zu cells per frame", sys.cellsPerFrame);
	else std::snprintf(cells, sizeof cells, "no limit on cells per frame");
	const std::string& logPath = FlowLog::Logger::Get().Path();
	char line[1600];
	std::snprintf(line, sizeof line,
		"Map: %d x %d cells of %.0f px, %d cells hold obstacles, %d objects added as obstacles, %d terrain areas\r\n"
		"Backdrops: %s\r\n"
		"Pathfinders: size %d%%, %d object types with personal space, %d remembered destinations, %d objects fleeing\r\n"
		"Performance: destination precision %d, moving targets followed every %d frames, chase distance %s, %s, crowd spreading %.0f\r\n"
		"Debug drawing: map %s, %d object types shown%s, drawing with: %s\r\n"
		"Log file: %s\r\n----\r\n",
		sys.map.width, sys.map.height, sys.map.cellSize, ObstacleCells(), (int)objectObstacles.size(), (int)sys.map.terrain.size(),
		backdrops,
		sizePercent, (int)avoidGroups.size(), (int)sys.fields.size(), (int)fleeing.size(),
		sys.precision, sys.followEvery, chase, cells, sys.crowdCost,
		debugShowMap ? "on" : "off", (int)debugObjects.size(), debugShowAll ? " (and all object outlines)" : "", debugMethodName,
		logPath.empty() ? "none (kept in memory only)" : logPath.c_str());
	text = line + FlowLog::Logger::Get().Text(40);
	FP_CATCH("Diagnostics", Runtime.CopyString(_T("")))
	return Runtime.CopyString(DarkEdif::UTF8ToTString(text).c_str());
}

// Where the log file is (empty: no file is written).
const TCHAR* Extension::LogPath()
{
	return Runtime.CopyString(DarkEdif::UTF8ToTString(FlowLog::Logger::Get().Path()).c_str());
}
