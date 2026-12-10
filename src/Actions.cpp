#include "Common.hpp"

// Every action leaves a breadcrumb (what is running, for crash reports) and is wrapped in FP_TRY / FP_CATCH_VOID, so
// a C++ exception is written to the log instead of taking Fusion down. See Logger.hpp.
//
// Actions that take an object run once for the whole action, not once per instance: Fusion would otherwise repeat
// them for every picked instance. They walk the picked instances themselves (PickedInstances in Extension.hpp), or only record
// the object type when that is all they need.

// Layers as the user counts them in Fusion (1 = first layer, -1 = all) -> Fusion's own number (0 = first, -1 = all).
static int FusionLayer(int userLayer, const char* action)
{
	if (userLayer == 0)
		FlowLog::Warn("LayerZero", "%s: layer 0 does not exist (the first layer is 1), all layers are used", action);
	return userLayer <= 0 ? -1 : userLayer - 1;
}

///
/// MAP
///

// Makes a new, empty map (shared by the two Rebuild actions and the start of the frame). Sizes Fusion cannot use
// are corrected, with a warning.
void Extension::NewMap(int width, int height, int cellSize, int originX, int originY, const char* action)
{
	if (cellSize < 2)
		FlowLog::Warn("MapCellSize", "%s: a cell size of %d px is too small, 2 px is used", action, cellSize);
	cellSize = (std::max)(cellSize, 2);
	if (width < 1 || height < 1)
		FlowLog::Warn("MapSize", "%s: a map of %d x %d cells is too small, it is made at least 1 x 1", action, width, height);
	sys.ResizeMap(width, height, (float)cellSize, (float)originX, (float)originY);
	if (sys.map.width != (std::max)(width, 1) || sys.map.height != (std::max)(height, 1))
		FlowLog::Warn("MapTooLarge", "%s: a map of %d x %d cells is too large; it is cut to %d x %d (use bigger cells)",
			action, width, height, sys.map.width, sys.map.height);
	objectObstacles.clear();
	lastBackdropRead = BackdropRead();
}

// The size of the frame in cells of this size.
void Extension::FrameSizeInCells(int cellSize, int& width, int& height) const
{
#ifdef _WIN32
	width = (int)(((long long)rhPtr->rhLevelSx + cellSize - 1) / cellSize);
	height = (int)(((long long)rhPtr->rhLevelSy + cellSize - 1) / cellSize);
#else
	(void)cellSize;
	width = height = 64;
#endif
}

void Extension::RebuildMap(int width, int height, int cellSize, int originX, int originY)
{
	FlowLog::Mark(FlowLog::C_RebuildMap, width, height, (float)cellSize);
	FP_TRY
	NewMap(width, height, cellSize, originX, originY, "Rebuild map");
	FP_CATCH_VOID("RebuildMap")
}

void Extension::RebuildMapToFitFrame(int cellSize)
{
	FlowLog::Mark(FlowLog::C_RebuildMapFit, cellSize);
	FP_TRY
	int w, h;
	FrameSizeInCells((std::max)(cellSize, 2), w, h);
	NewMap(w, h, cellSize, 0, 0, "Rebuild map to cover the whole frame");
	FP_CATCH_VOID("RebuildMapToFitFrame")
}

void Extension::RemoveAllObstacles()
{
	FlowLog::Mark(FlowLog::C_RemoveAllObstacles);
	FP_TRY
	sys.map.ClearObstacles();
	objectObstacles.clear();
	sys.map.Refresh();
	FP_CATCH_VOID("RemoveAllObstacles")
}

///
/// OBJECTS AS OBSTACLES
///

// Shared by Add / Remove. Each object remembers which cells it covers (by Fixed value), so adding it again moves it
// and removing it is exact. Objects destroyed while they are obstacles are removed automatically (see Handle).
void Extension::ApplyObjectObstacles(bool add)
{
#ifdef _WIN32
	Runtime.CancelRepeatingObjectAction();
	const short oil = Runtime.GetOIListIndexFromObjectParam(0); // -1 if the object type has no instances
	if (oil == -1)
	{
		FlowLog::Warn("ObjectObstaclesNone", "%s obstacles: the object has no instances at the moment, nothing to do", add ? "Add" : "Remove");
		return;
	}
	for (auto pObj : PickedInstances(rhPtr, oil))
	{
		HeaderObject* const ho = pObj ? pObj->get_rHo() : nullptr;
		if (!ho)
			continue;
		const int fixedValue = ho->GetFixedValue();
		ForgetObjectObstacle(fixedValue); // wherever it was before
		if (!add)
			continue;

		float left, top, right, bottom;
		if (!ObjectRect(rhPtr, ho, left, top, right, bottom))
		{
			FlowLog::Warn("ObjectRectEmpty", "Add obstacles: object %d has an empty size, it is skipped", fixedValue);
			continue;
		}
		const FlowPath::CellRect cells = sys.map.RectToCells(left, top, right, bottom);
		if (!cells.Valid())
		{
			FlowLog::Warn("ObjectOutsideMap", "Add obstacles: object %d at (%.0f, %.0f) is outside the map, it is skipped", fixedValue, left, top);
			continue;
		}
		sys.map.AddObjectCells(cells, +1);
		objectObstacles[fixedValue] = cells;
	}
	sys.map.Refresh();
#else
	(void)add;
#endif
}

void Extension::ForgetObjectObstacle(int fixedValue)
{
	const auto it = objectObstacles.find(fixedValue);
	if (it == objectObstacles.end())
		return;
	sys.map.AddObjectCells(it->second, -1);
	objectObstacles.erase(it);
}

void Extension::AddObjectsAsObstacles(RunObject*)
{
	FlowLog::Mark(FlowLog::C_AddObjects);
	FP_TRY
	ApplyObjectObstacles(true);
	FP_CATCH_VOID("AddObjectsAsObstacles")
}

void Extension::RemoveObjectsAsObstacles(RunObject*)
{
	FlowLog::Mark(FlowLog::C_RemoveObjects);
	FP_TRY
	ApplyObjectObstacles(false);
	FP_CATCH_VOID("RemoveObjectsAsObstacles")
}

///
/// BACKDROPS AS OBSTACLES
///

// Reads Fusion's own obstacles (obstacle backdrops, quick backdrops and the like) in these cells. With clearFirst the
// backdrop obstacles already there are forgotten first, so erased walls disappear and new ones appear (a refresh);
// without it obstacles are only ever added. Objects added as obstacles are not affected either way.
void Extension::ReadBackdrops(int fusionLayer, const FlowPath::CellRect& area, bool clearFirst)
{
#ifdef _WIN32
	const FlowPath::CellRect r = sys.map.Clip(area);
	if (!r.Valid())
		return;
	constexpr int CM_TEST_OBSTACLE_PLAN = 0; // Fusion's collision plane for "obstacle" (platform is 1)
	HeaderObject* const ho = rdPtr->get_rHo();
	FlowPath::Map& m = sys.map;
	const int cell = (std::max)(1, (int)m.cellSize);
	// Precision 0 (safe): a cell is an obstacle if any part of it touches one. That never misses a wall, but narrows
	// gaps by up to a cell on each side. Precision 1 (close): only the middle half of the cell is tested, so gaps keep
	// closer to their real width.
	const int inset = backdropPrecision >= 1 ? cell / 4 : 0;
	const int size = (std::max)(1, cell - 2 * inset);

	if (clearFirst)
		m.ClearBackdrops(r);
	int found = 0;
	for (int cy = r.cy0; cy <= r.cy1; ++cy)
		for (int cx = r.cx0; cx <= r.cx1; ++cx)
		{
			const int px = (int)(m.originX + cx * m.cellSize) + inset;
			const int py = (int)(m.originY + cy * m.cellSize) + inset;
			// Seen in Fusion: the test gives NONZERO when the rectangle is free and 0 when it touches an obstacle
			// (the opposite of what its name suggests), so 0 means an obstacle.
			if (callColMaskTestRect(ho, px, py, size, size, fusionLayer, CM_TEST_OBSTACLE_PLAN) == 0)
			{
				m.MarkBackdrop(cx, cy);
				++found;
			}
		}
	m.Refresh();
	// Shown by Diagnostics$. Not logged every time: a refresh in an event that runs every frame would fill the log.
	lastBackdropRead.cells = (int)r.Count();
	lastBackdropRead.obstacles = found;
	lastBackdropRead.layer = fusionLayer;
	++lastBackdropRead.count;
#else
	(void)fusionLayer; (void)area; (void)clearFirst;
#endif
}

void Extension::AddBackdropObstacles(int layer)
{
	FlowLog::Mark(FlowLog::C_AddBackdrops, layer);
	FP_TRY
	ReadBackdrops(FusionLayer(layer, "Add backdrops as obstacles"), sys.map.AllCells(), false);
	FP_CATCH_VOID("AddBackdropObstacles")
}

// The first version of the action above: removed, kept out of the menus and doing nothing, so events made with it
// still load (use "Add backdrops as obstacles").
void Extension::AddBackdropObstaclesOldAction(int layer)
{
	FlowLog::Mark(FlowLog::C_AddBackdropsOld, layer);
	FlowLog::Warn("RemovedAction", "Add Fusion obstacles on layer: this action has been removed, use Obstacles > Add backdrops as obstacles");
}

// For walls erased or added while the game runs: only this area is read again.
void Extension::RefreshBackdropsInArea(int x, int y, int width, int height, int layer)
{
	FlowLog::Mark(FlowLog::C_RefreshArea, x, y, (float)width, (float)height);
	FP_TRY
	if (width <= 0 || height <= 0)
	{
		FlowLog::Warn("RefreshEmpty", "Refresh backdrops in an area: the area is %d x %d px, nothing to refresh", width, height);
		return;
	}
	const FlowPath::CellRect cells = sys.map.RectToCells((float)x, (float)y, (float)x + (float)width, (float)y + (float)height);
	if (!cells.Valid())
	{
		FlowLog::Warn("RefreshOutside", "Refresh backdrops in an area: (%d, %d) %d x %d px is outside the map", x, y, width, height);
		return;
	}
	ReadBackdrops(FusionLayer(layer, "Refresh backdrops in an area"), cells, true);
	FP_CATCH_VOID("RefreshBackdropsInArea")
}

void Extension::RefreshBackdrops(int layer)
{
	FlowLog::Mark(FlowLog::C_RefreshAll, layer);
	FP_TRY
	ReadBackdrops(FusionLayer(layer, "Refresh all backdrops"), sys.map.AllCells(), true);
	FP_CATCH_VOID("RefreshBackdrops")
}

// Forgets every backdrop obstacle; objects added as obstacles stay.
void Extension::RemoveBackdropObstacles()
{
	FlowLog::Mark(FlowLog::C_RemoveBackdrops);
	FP_TRY
	sys.map.ClearBackdrops(sys.map.AllCells());
	sys.map.Refresh();
	FP_CATCH_VOID("RemoveBackdropObstacles")
}

void Extension::SetBackdropPrecision(int precision)
{
	FlowLog::Mark(FlowLog::C_SetPrecision, precision);
	FP_TRY
	backdropPrecision = precision >= 1 ? 1 : 0;
	FP_CATCH_VOID("SetBackdropPrecision")
}

///
/// TERRAIN
///
/// Terrain makes ground quicker or slower to cross: a cost multiplier (1 = normal, 2 = twice as slow, 0.5 = twice as
/// fast; kept between 0.1 and 100) and a name, to ask about with the terrain conditions and TerrainAt$. Paths go round
/// slow terrain and take fast terrain when that is quicker; distances stay the real length in pixels. Where terrain
/// overlaps, the area added last wins. Terrain is part of the shared path fields, so it suits things that do not move
/// much: every change means working the paths out again.

// Shared by Add / Remove. Adding an object again moves and changes its terrain (it is remembered by Fixed value).
void Extension::ApplyObjectTerrain(bool add, const std::string& name, float multiplier)
{
#ifdef _WIN32
	Runtime.CancelRepeatingObjectAction();
	const short oil = Runtime.GetOIListIndexFromObjectParam(0);
	if (oil == -1)
	{
		FlowLog::Warn("ObjectTerrainNone", "%s terrain: the object has no instances at the moment, nothing to do", add ? "Add objects as" : "Remove objects from");
		return;
	}
	const int type = add ? sys.map.TerrainType(name) : 0;
	for (auto pObj : PickedInstances(rhPtr, oil))
	{
		HeaderObject* const ho = pObj ? pObj->get_rHo() : nullptr;
		if (!ho)
			continue;
		const int fixedValue = ho->GetFixedValue();
		if (!add)
		{
			sys.map.RemoveTerrain(fixedValue);
			continue;
		}
		float left, top, right, bottom;
		if (!ObjectRect(rhPtr, ho, left, top, right, bottom))
		{
			FlowLog::Warn("ObjectRectEmpty", "Add objects as terrain: object %d has an empty size, it is skipped", fixedValue);
			continue;
		}
		FlowPath::TerrainArea area;
		area.x0 = left; area.y0 = top; area.x1 = right; area.y1 = bottom;
		area.multiplier = multiplier; area.type = type;
		sys.map.SetTerrain(fixedValue, area);
	}
#else
	(void)add; (void)name; (void)multiplier;
#endif
}

static void WarnTerrainMultiplier(const char* action, float multiplier)
{
	if (!(multiplier >= FlowPath::Map::MinTerrain && multiplier <= FlowPath::Map::MaxTerrain))
		FlowLog::Warn("TerrainMultiplier", "%s: a multiplier of %g is outside 0.1 to 100 (1 = normal, 2 = twice as slow, 0.5 = twice as fast); the nearest allowed value is used",
			action, (double)multiplier);
}

void Extension::AddObjectsAsTerrain(RunObject*, const TCHAR* name, float multiplier)
{
	FlowLog::Mark(FlowLog::C_AddTerrain, 0, 0, multiplier);
	FP_TRY
	WarnTerrainMultiplier("Add objects as terrain", multiplier);
	ApplyObjectTerrain(true, name ? DarkEdif::TStringToUTF8(name) : std::string(), multiplier);
	FP_CATCH_VOID("AddObjectsAsTerrain")
}

void Extension::AddAreaAsTerrain(int x, int y, int width, int height, const TCHAR* name, float multiplier)
{
	FlowLog::Mark(FlowLog::C_AddTerrainArea, x, y, (float)width, (float)height);
	FP_TRY
	if (width <= 0 || height <= 0)
	{
		FlowLog::Warn("TerrainAreaEmpty", "Add area as terrain: the area is %d x %d px, nothing to add", width, height);
		return;
	}
	WarnTerrainMultiplier("Add area as terrain", multiplier);
	FlowPath::TerrainArea area;
	area.x0 = (float)x; area.y0 = (float)y; area.x1 = (float)x + (float)width; area.y1 = (float)y + (float)height;
	area.multiplier = multiplier;
	area.type = sys.map.TerrainType(name ? DarkEdif::TStringToUTF8(name) : std::string());
	sys.map.AddTerrainArea(area);
	FP_CATCH_VOID("AddAreaAsTerrain")
}

void Extension::RemoveObjectsFromTerrain(RunObject*)
{
	FlowLog::Mark(FlowLog::C_RemoveTerrain);
	FP_TRY
	ApplyObjectTerrain(false, std::string(), 1.f);
	FP_CATCH_VOID("RemoveObjectsFromTerrain")
}

// Removes every terrain area, objects' and areas given by position alike.
void Extension::RemoveAllTerrain()
{
	FlowLog::Mark(FlowLog::C_RemoveAllTerrain);
	FP_TRY
	sys.map.ClearTerrain();
	FP_CATCH_VOID("RemoveAllTerrain")
}

// The areas-to-avoid actions terrain replaced: kept out of the menus so events made with them still load. The two
// that add do nothing; the two that remove remove terrain.
void Extension::AddObjectsToAvoid(RunObject*, int padding)
{
	FlowLog::Mark(FlowLog::C_AddAvoid, padding);
	FlowLog::Warn("RemovedAction", "Add objects as areas to avoid: this action has been removed, use Terrain > Add objects as terrain (with a multiplier above 1)");
}

void Extension::AddPositionToAvoid(int x, int y, int radius)
{
	FlowLog::Mark(FlowLog::C_AddAvoidPos, x, y, (float)radius);
	FlowLog::Warn("RemovedAction", "Add position as an area to avoid: this action has been removed, use Terrain > Add area as terrain (with a multiplier above 1)");
}

void Extension::RemoveObjectsToAvoid(RunObject* obj)
{
	FlowLog::Mark(FlowLog::C_RemoveAvoid);
	RemoveObjectsFromTerrain(obj);
}

void Extension::RemoveAllAreasToAvoid()
{
	FlowLog::Mark(FlowLog::C_RemoveAllAvoid);
	RemoveAllTerrain();
}

///
/// PERSONAL SPACE
///
/// Objects of a chosen type keep their distance from each other. Each has a personal space: a circle of the given
/// radius around its hotspot (0 = the largest circle that fits inside the object), so bodies may overlap a little.
/// The push away from neighbours is added when Direction() is asked for one of them, and the object asking is left
/// out. Handle() collects the instances every frame.
///
/// These actions only record the object type, so being called once per instance is harmless. On purpose they do
/// not call CancelRepeatingObjectAction(): they usually run in "Start of Frame" while Fusion is still setting up, and
/// cancelling is a fatal error when the runtime is not in the expected state.

void Extension::GivePersonalSpace(RunObject*, int minRadius, int maxRadius)
{
	FlowLog::Mark(FlowLog::C_GiveSpace, maxRadius);
	FP_TRY
#ifdef _WIN32
	const short oil = Runtime.GetOIListIndexFromObjectParam(0);
	if (oil == -1)
	{
		FlowLog::Warn("GiveSpaceNone", "Give personal space: no object list for the chosen object (no instances yet?), ignored");
		return;
	}
	const float radiusPx = (float)(std::max)(maxRadius, 0), minPx = (float)(std::max)(minRadius, 0);
	if (minPx > 0.f && radiusPx > 0.f && minPx > radiusPx)
		FlowLog::Warn("GiveSpaceMinMax", "Give personal space: minimum %d px is larger than maximum %d px, the maximum is used for both", minRadius, maxRadius);
	const auto it = std::find_if(avoidGroups.begin(), avoidGroups.end(), [oil](const AvoidGroup& g) { return g.oil == oil; });
	if (it != avoidGroups.end())
	{
		it->radius = radiusPx; it->minRadius = minPx;
	}
	else
		avoidGroups.push_back({ oil, radiusPx, minPx });
#else
	(void)minRadius; (void)maxRadius;
#endif
	FP_CATCH_VOID("GivePersonalSpace")
}

void Extension::RemovePersonalSpace(RunObject*)
{
	FlowLog::Mark(FlowLog::C_RemoveSpace);
	FP_TRY
#ifdef _WIN32
	const short oil = Runtime.GetOIListIndexFromObjectParam(0);
	avoidGroups.erase(std::remove_if(avoidGroups.begin(), avoidGroups.end(), [oil](const AvoidGroup& g) { return g.oil == oil; }), avoidGroups.end());
	RefreshAgents();
#endif
	FP_CATCH_VOID("RemovePersonalSpace")
}

void Extension::RemoveAllPersonalSpace()
{
	FlowLog::Mark(FlowLog::C_RemoveAllSpace);
	FP_TRY
	avoidGroups.clear();
	RefreshAgents();
	FP_CATCH_VOID("RemoveAllPersonalSpace")
}

///
/// PERFORMANCE AND SIZE
///

void Extension::LimitCellsPerFrame(int cells)
{
	FlowLog::Mark(FlowLog::C_LimitCells, cells);
	FP_TRY
	sys.cellsPerFrame = (std::size_t)(std::max)(cells, 0);
	FP_CATCH_VOID("LimitCellsPerFrame")
}

// Destination precision (1 = exact): destination cells are grouped into blocks of this many cells, so a moving target
// needs a new path less often. Objects still go to the target's exact position when they get close.
void Extension::SetDestinationPrecision(int cells)
{
	FlowLog::Mark(FlowLog::C_SetDestinationPrecision, cells);
	FP_TRY
	if (cells < 1 || cells > 64)
		FlowLog::Warn("DestinationPrecision", "Destination precision: %d is outside 1..64, it is limited to that range", cells);
	sys.precision = (std::min)((std::max)(cells, 1), 64);
	FP_CATCH_VOID("SetDestinationPrecision")
}

// Update moving targets every N frames (1 = every frame): a target object that moves to another cell is followed
// there at most every N frames; until then objects head for where it was.
void Extension::SetMovingTargetUpdate(int frames)
{
	FlowLog::Mark(FlowLog::C_SetFollowEvery, frames);
	FP_TRY
	if (frames < 1 || frames > 600)
		FlowLog::Warn("MovingTargetUpdate", "Update moving targets every N frames: %d is outside 1..600, it is limited to that range", frames);
	sys.followEvery = (std::min)((std::max)(frames, 1), 600);
	FP_CATCH_VOID("SetMovingTargetUpdate")
}

// Maximum chase distance (pixels by path, 0 = no limit): objects farther than this from their target get no path,
// and paths are only worked out that far, which saves work on large maps.
void Extension::SetMaxChaseDistance(int pixels)
{
	FlowLog::Mark(FlowLog::C_SetChaseDistance, pixels);
	FP_TRY
	if (pixels < 0)
		FlowLog::Warn("ChaseDistance", "Maximum chase distance: %d is negative, 0 (no limit) is used", pixels);
	sys.maxChaseDistance = (float)(std::max)(pixels, 0);
	FP_CATCH_VOID("SetMaxChaseDistance")
}

// Crowd spreading (0 = off, 1 to 10): how much objects arriving at a crowd round their target go round it to the
// free side (see System::crowdCost). Off saves the extra path calculation per target with a crowd.
void Extension::SetCrowdSpreading(int strength)
{
	FlowLog::Mark(FlowLog::C_SetCrowdSpread, strength);
	FP_TRY
	if (strength < 0 || strength > 10)
		FlowLog::Warn("CrowdSpreading", "Crowd spreading: %d is outside 0..10, it is limited to that range", strength);
	sys.crowdCost = (float)(std::min)((std::max)(strength, 0), 10);
	FP_CATCH_VOID("SetCrowdSpreading")
}

// Makes the picked instances flee from the picked instances of the threat object (all of them if the event picked
// none, see FleeingDirection in Expressions.cpp). Doing it again while they flee updates the settings and adds threats
// they did not know yet. They stop by themselves once safe.
void Extension::MakeObjectsFlee(RunObject*, RunObject*, int safeDistance, float stretch)
{
	FlowLog::Mark(FlowLog::C_MakeFlee, safeDistance, 0, stretch);
	FP_TRY
#ifdef _WIN32
	Runtime.CancelRepeatingObjectAction();
	const short oil = Runtime.GetOIListIndexFromObjectParam(0);
	const short threatList = Runtime.GetOIListIndexFromObjectParam(1);
	std::vector<FlowPath::Target> threats;
	if (threatList != -1)
		for (auto pObj : PickedInstances(rhPtr, threatList))
			if (HeaderObject* const ho = pObj ? pObj->get_rHo() : nullptr)
			{
				FlowPath::Target t;
				t.id = ho->GetFixedValue(); t.x = (float)ho->get_X(); t.y = (float)ho->get_Y();
				threats.push_back(t);
			}
	if (oil == -1 || threats.empty())
	{
		FlowLog::Warn("FleeNone", "Make object flee: the %s has no instances at the moment, ignored", oil == -1 ? "object that should flee" : "threat");
		return;
	}
	if (safeDistance < 0)
		FlowLog::Warn("FleeSafeDistance", "Make object flee: safe distance %d is negative, 0 (as far away as possible) is used", safeDistance);
	for (auto pObj : PickedInstances(rhPtr, oil))
	{
		HeaderObject* const ho = pObj ? pObj->get_rHo() : nullptr;
		if (!ho)
			continue;
		const int fixed = ho->GetFixedValue();
		// Already fleeing (this action is usually done every frame the threat is seen): the settings change and new
		// threats are added, but it keeps track of whether it still gets anywhere
		FleeState& state = fleeing[fixed];
		bool added = false;
		for (const FlowPath::Target& t : threats)
		{
			if (t.id == fixed)
				continue; // (not from itself, when both are the same object)
			const auto known = std::find_if(state.threats.begin(), state.threats.end(), [&t](const FlowPath::Target& k) { return k.id == t.id; });
			if (known == state.threats.end()) { state.threats.push_back(t); added = true; }
		}
		if (state.threats.empty())
		{
			fleeing.erase(fixed);
			continue;
		}
		if (added || state.group == 0)
		{
			// Objects that flee from the same threats share one calculation: the group names the set
			std::vector<int> ids;
			for (const FlowPath::Target& t : state.threats) ids.push_back(t.id);
			std::sort(ids.begin(), ids.end());
			std::uint32_t h = 2166136261u;
			for (const int id : ids) { h ^= (std::uint32_t)id; h *= 16777619u; }
			state.group = (int)(0x40000000u | (h & 0x3FFFFFFFu));
		}
		state.safeDistance = (float)(std::max)(safeDistance, 0);
		state.stretch = stretch;
		fleeReached.erase(fixed);
	}
#else
	(void)safeDistance; (void)stretch;
#endif
	FP_CATCH_VOID("MakeObjectsFlee")
}

void Extension::StopObjectsFleeing(RunObject*)
{
	FlowLog::Mark(FlowLog::C_StopFlee);
	FP_TRY
#ifdef _WIN32
	Runtime.CancelRepeatingObjectAction();
	const short oil = Runtime.GetOIListIndexFromObjectParam(0);
	if (oil == -1)
		return;
	for (auto pObj : PickedInstances(rhPtr, oil))
	{
		HeaderObject* const ho = pObj ? pObj->get_rHo() : nullptr;
		if (ho)
		{
			fleeing.erase(ho->GetFixedValue());
			fleeReached.erase(ho->GetFixedValue());
		}
	}
#endif
	FP_CATCH_VOID("StopObjectsFleeing")
}

// Scales the pathfinding size of objects (their own size = 100). Lower it if gaps your objects visibly fit through
// count as closed; raise it to keep them further from walls.
void Extension::SetPathfinderSizePercent(int percent)
{
	FlowLog::Mark(FlowLog::C_SetSizePercent, percent);
	FP_TRY
	if (percent < 10 || percent > 400)
		FlowLog::Warn("SizePercent", "Set size of all pathfinder objects: %d%% is outside 10..400%%, it is limited to that range", percent);
	sizePercent = (std::min)((std::max)(percent, 10), 400);
	FP_CATCH_VOID("SetPathfinderSizePercent")
}

///
/// DEBUG: LOG AND DIAGNOSTICS
///

// Also writes the log to a file (until now it was only kept in memory, for Diagnostics$). Crash reports are then
// written to the same file.
void Extension::SetLogFile(const TCHAR* path)
{
	FlowLog::Mark(FlowLog::C_SetLogPath);
	FP_TRY
	const std::string utf8 = path ? DarkEdif::TStringToUTF8(path) : std::string();
	if (utf8.empty())
	{
		FlowLog::Warn("LogPathEmpty", "Also write the log to a file: the file name is empty, nothing changed");
		return;
	}
	FlowLog::Logger::Get().SetPath(utf8);
	FlowLog::Logger::Get().BeginSession("log file changed");
	WatchForCrashes();
	FP_CATCH_VOID("SetLogFile")
}

// Empties the log kept in memory (and the last error), so Diagnostics$ starts afresh.
void Extension::ClearDiagnostics()
{
	FlowLog::Mark(FlowLog::C_ClearDiagnostics);
	FP_TRY
	FlowLog::Logger::Get().ClearText();
	FP_CATCH_VOID("ClearDiagnostics")
}

///
/// REMOVED ACTIONS
///
/// The two "save an image" debug actions wrote PNG files; the on-screen debug drawing replaces them. They are kept
/// out of the menus, and do nothing, so that events made with them still load.

void Extension::DebugSaveMapImage(const TCHAR*)
{
	FlowLog::Warn("RemovedAction", "Save an image of the map: this action has been removed, use Debug > Show map on screen");
}

void Extension::DebugSaveOutlineImage(RunObject*, const TCHAR*)
{
	FlowLog::Warn("RemovedAction", "Save an image of an outline: this action has been removed, use Debug > Show object outline on screen");
}

///
/// DEBUG: DRAWING ON SCREEN (the drawing itself is at the end of Extension.cpp)
///

void Extension::DebugShowMap(int on)
{
	FlowLog::Mark(FlowLog::C_DebugShowMap, on);
	FP_TRY
	debugShowMap = on != 0;
	FP_CATCH_VOID("DebugShowMap")
}

void Extension::DebugShowAllObjects(int on)
{
	FlowLog::Mark(FlowLog::C_DebugShowAll, on);
	FP_TRY
	debugShowAll = on != 0;
	if (!debugShowAll)
		debugSeenTypes.clear();
	FP_CATCH_VOID("DebugShowAllObjects")
}

// Shows or hides the outline of an object type: records the type only, so repeats per instance are harmless.
void Extension::DebugShowObject(RunObject*, int on)
{
	FlowLog::Mark(FlowLog::C_DebugShowObject, on);
	FP_TRY
#ifdef _WIN32
	const short oil = Runtime.GetOIListIndexFromObjectParam(0);
	if (oil == -1)
	{
		FlowLog::Warn("DebugShowNone", "Show the outline on screen: no object list for the chosen object, ignored");
		return;
	}
	const auto it = std::find(debugObjects.begin(), debugObjects.end(), oil);
	if (on && it == debugObjects.end())
		debugObjects.push_back(oil);
	else if (!on && it != debugObjects.end())
		debugObjects.erase(it);
#else
	(void)on;
#endif
	FP_CATCH_VOID("DebugShowObject")
}
