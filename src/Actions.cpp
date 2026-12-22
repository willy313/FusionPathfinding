#include "Common.hpp"

// The actions, in the order of the action menu (which is also the order of their IDs). The helpers they share come
// first.
//
// Every action is wrapped in FP_TRY / FP_CATCH_VOID, so a C++ exception becomes a warning instead of taking the game
// down (see Logger.hpp).
//
// Actions that take an object run once for the whole action, not once per instance: Fusion would otherwise repeat
// them for every picked instance. They walk the picked instances themselves (PickedInstances in Extension.hpp), or
// only record the object type when that is all they need.

///
/// HELPERS
///

// Layers as the user counts them in Fusion (1 = first layer, -1 = all) -> Fusion's own number (0 = first, -1 = all).
static int FusionLayer(int userLayer, const char* action)
{
	if (userLayer == 0)
		FlowLog::Warn("LayerZero", "%s: layer 0 does not exist (the first layer is 1), all layers are used", action);
	return userLayer <= 0 ? -1 : userLayer - 1;
}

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
	WarnMapSize(width, height, cellSize, action);
	objectObstacles.clear();
	maskObstacles.clear();
	backdropLayers.clear();
	laterRefreshes.clear();
}

// After the map got a new size: says so if the cell size had to be raised, or if only a few paths fit in memory.
// (width x height cells of cellSize px is what was asked for.)
void Extension::WarnMapSize(int width, int height, int cellSize, const char* action)
{
	// A map of more than about a million cells gets bigger cells instead, covering the same area (see PathMap.hpp)
	if (sys.map.cellSize != sys.map.requestedCellSize)
		FlowLog::Warn("CellSizeRaised", "%s: a map of %d x %d cells of %d px is too big; the cell size is raised to %d px (%d x %d cells), "
			"so it still covers the same area. CellSize() gives the size used", action, width, height, cellSize,
			(int)sys.map.cellSize, sys.map.width, sys.map.height);
	// Each remembered path holds 8 bytes per cell, and the cell costs for its object size 4 more; they all share 64 MB:
	// say so when only a few fit, as paths are then dropped and worked out again more often
	const double pathMB = (double)sys.map.CellCount() * 12.0 / (1024.0 * 1024.0);
	const double fit = (double)sys.memoryBudget / (1024.0 * 1024.0) / pathMB;
	if (fit < 8.0)
		FlowLog::Warn("MapMemory", "%s: the map has %d x %d cells, so each remembered path takes about %.1f MB and only about %.0f fit in the "
			"pathfinder's %.0f MB. With more destinations than that, paths are worked out again more often. Bigger cells use far "
			"less: twice the cell size is a quarter of the memory", action, sys.map.width, sys.map.height, pathMB, fit,
			(double)sys.memoryBudget / (1024.0 * 1024.0));
	WarnCellsPerFrame(action);
}

// "Limit path calculations" lower than the map needs: a path would take more than half a second, so more is used.
void Extension::WarnCellsPerFrame(const char* action)
{
	if (sys.cellsPerFrame != 0 && sys.CellsPerFrame() > sys.cellsPerFrame)
		FlowLog::Warn("CellsPerFrameLow", "%s: a limit of %d cells per frame is too low for this map of %d cells (a path would take %.0f "
			"frames); %d are used, so a path is ready within %d frames", action, (int)sys.cellsPerFrame, (int)sys.map.CellCount(),
			std::ceil((double)sys.map.CellCount() / (double)sys.cellsPerFrame), (int)sys.CellsPerFrame(), (int)FlowPath::System::MaxBuildFrames);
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

		// An object that gives its own collision mask (other extensions, such as tile maps): only its solid pixels
		FlowPath::MaskView mask;
		float maskLeft, maskTop;
		if (ReadObjectMask(ho, mask, maskLeft, maskTop))
		{
			FlowPath::UpdateMaskObstacle(sys.map, maskObstacles[fixedValue], mask, maskLeft, maskTop);
			continue;
		}
		// Any other object: its rectangle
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
		objectObstacles[fixedValue] = { cells, left, top, right, bottom };
	}
	sys.map.Refresh();
#else
	(void)add;
#endif
}

void Extension::ForgetObjectObstacle(int fixedValue)
{
	const auto it = objectObstacles.find(fixedValue);
	if (it != objectObstacles.end())
	{
		sys.map.AddObjectCells(it->second.cells, -1);
		objectObstacles.erase(it);
	}
	const auto m = maskObstacles.find(fixedValue);
	if (m != maskObstacles.end())
	{
		FlowPath::ForgetMaskObstacle(sys.map, m->second);
		maskObstacles.erase(m);
	}
}

#ifdef _WIN32
// This extension's own HandleRunObject, as DarkEdif exports it to Fusion (Lib/Shared/Edif.General.cpp)
REFLAG FusionAPI HandleRunObject(RUNDATA* rdPtr);

// Fusion keeps a table of the functions of every extension in the application, one entry per extension; an
// extension object's type (hoType) is KPX_BASE + its extension's place in that table. The entry of an object's
// extension, for a guess of the entry size (null if the object is not an extension).
static const kpj* ExtensionEntry(RunHeader* rh, HeaderObject* ho, int entrySize)
{
	if (entrySize <= 0 || !ho || ho->hoType < KPX_BASE || !rh->rh4.rh4KpxJumps)
		return nullptr;
	return (const kpj*)((const char*)rh->rh4.rh4KpxJumps + (std::size_t)(ho->hoType - KPX_BASE) * (std::size_t)entrySize);
}

// Whether the entry is this extension's own (if the guess was wrong, reading it may fail: that counts as no)
static bool EntryIsOurs(const kpj* entry)
{
	__try { return entry && (const void*)entry->HandleRunObject == (const void*)&HandleRunObject; }
	__except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}

// Asks an extension for its collision mask (flags 0: the mask for obstacles). Null if it has none, or the call fails.
static sMask* AskCollisionMask(const kpj* entry, HeaderObject* ho)
{
	__try { return entry->GetRunObjectCollisionMask ? entry->GetRunObjectCollisionMask(ho, 0) : nullptr; }
	__except (EXCEPTION_EXECUTE_HANDLER) { return nullptr; }
}

// The collision mask an object gives, if it is an extension that gives one, and the frame position of the mask's
// top-left pixel. The size of an entry in Fusion's table of extension functions is checked once, by finding this
// extension's own entry; if it cannot be found, no masks are read and objects are added by their rectangle.
bool Extension::ReadObjectMask(HeaderObject* ho, FlowPath::MaskView& mask, float& left, float& top)
{
	if (!ho || ho->hoType < KPX_BASE || ho == rdPtr->get_rHo())
		return false;
	if (maskTableStride < 0)
	{
		maskTableStride = 0;
		HeaderObject* const self = rdPtr->get_rHo();
		for (const int size : { (int)sizeof(kpj), (int)KPJ_SIZE })
			if (EntryIsOurs(ExtensionEntry(rhPtr, self, size)))
			{
				maskTableStride = size;
				break;
			}
		if (maskTableStride == 0)
			FlowLog::Warn("MaskTable", "Add obstacles: this version of Fusion does not let the pathfinder read other extensions' collision "
				"masks, so they are added by their rectangle");
	}
	const kpj* const entry = ExtensionEntry(rhPtr, ho, maskTableStride);
	sMask* const m = entry ? AskCollisionMask(entry, ho) : nullptr;
	if (!m || m->mkWidth <= 0 || m->mkHeight <= 0)
		return false;
	mask.bits = (const std::uint8_t*)(m + 1); // (the pixels follow the header)
	mask.width = m->mkWidth;
	mask.height = m->mkHeight;
	mask.rowBytes = (int)m->mkWidthBytes;
	if (!mask.Valid())
		return false;
	// The mask is the object's image: its hotspot is the object's position. A mask the size of the image uses the
	// image's hotspot, any other (a turned or resized image) its own.
	const bool imageSize = mask.width == ho->get_ImgWidth() && mask.height == ho->get_ImgHeight();
	left = (float)(ho->get_X() - (imageSize ? ho->get_ImgXSpot() : m->mkXSpot));
	top = (float)(ho->get_Y() - (imageSize ? ho->get_ImgYSpot() : m->mkYSpot));
	return true;
}
#endif

// Reads the masks of all objects added as obstacles by their mask again, and changes the cells where they changed.
// Run every maskUpdateEvery frames (Handle). An object that gives no mask at the moment keeps its last one.
bool Extension::UpdateMaskObstacles()
{
	bool changed = false;
#ifdef _WIN32
	for (auto& kv : maskObstacles)
	{
		auto obj = Runtime.RunObjPtrFromFixed(kv.first);
		HeaderObject* const ho = obj ? obj->get_rHo() : nullptr;
		FlowPath::MaskView mask;
		float left, top;
		if (ho && ReadObjectMask(ho, mask, left, top))
			changed |= FlowPath::UpdateMaskObstacle(sys.map, kv.second, mask, left, top);
	}
#endif
	return changed;
}

// Reads Fusion's own obstacles (obstacle backdrops, quick backdrops and the like) in these cells. With clearFirst the
// backdrop obstacles already there are forgotten first, so erased walls disappear and new ones appear (a refresh);
// without it obstacles are only ever added. Objects added as obstacles are not affected either way.
void Extension::ReadBackdrops(int fusionLayer, const FlowPath::CellRect& area, bool clearFirst)
{
#ifdef _WIN32
	if (std::find(backdropLayers.begin(), backdropLayers.end(), fusionLayer) == backdropLayers.end())
		backdropLayers.push_back(fusionLayer);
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
	for (int cy = r.cy0; cy <= r.cy1; ++cy)
		for (int cx = r.cx0; cx <= r.cx1; ++cx)
		{
			const int px = (int)(m.originX + cx * m.cellSize) + inset;
			const int py = (int)(m.originY + cy * m.cellSize) + inset;
			// Seen in Fusion: the test gives NONZERO when the rectangle is free and 0 when it touches an obstacle
			// (the opposite of what its name suggests), so 0 means an obstacle.
			if (callColMaskTestRect(ho, px, py, size, size, fusionLayer, CM_TEST_OBSTACLE_PLAN) == 0)
				m.MarkBackdrop(cx, cy);
		}
	m.Refresh();
#else
	(void)fusionLayer; (void)area; (void)clearFirst;
#endif
}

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

///
/// OBSTACLES
///

void Extension::AddObjectsAsObstacles(RunObject*)
{
	FP_TRY
	ApplyObjectObstacles(true);
	FP_CATCH_VOID("AddObjectsAsObstacles")
}

void Extension::AddBackdropObstacles(int layer)
{
	FP_TRY
	ReadBackdrops(FusionLayer(layer, "Add backdrops as obstacles"), sys.map.AllCells(), false);
	FP_CATCH_VOID("AddBackdropObstacles")
}

void Extension::RemoveObjectsAsObstacles(RunObject*)
{
	FP_TRY
	ApplyObjectObstacles(false);
	FP_CATCH_VOID("RemoveObjectsAsObstacles")
}

// Forgets every backdrop obstacle; objects added as obstacles stay.
void Extension::RemoveBackdropObstacles()
{
	FP_TRY
	sys.map.ClearBackdrops(sys.map.AllCells());
	backdropLayers.clear();
	sys.map.Refresh();
	FP_CATCH_VOID("RemoveBackdropObstacles")
}

void Extension::RemoveAllObstacles()
{
	FP_TRY
	sys.map.ClearObstacles();
	objectObstacles.clear();
	maskObstacles.clear();
	backdropLayers.clear();
	sys.map.Refresh();
	FP_CATCH_VOID("RemoveAllObstacles")
}

void Extension::RefreshBackdrops(int layer)
{
	FP_TRY
	const int fusionLayer = FusionLayer(layer, "Refresh all backdrops");
	ReadBackdrops(fusionLayer, sys.map.AllCells(), true);
	RefreshAgain(fusionLayer, true, 0.f, 0.f, 0.f, 0.f);
	FP_CATCH_VOID("RefreshBackdrops")
}

// For walls erased or added while the game runs: only this area is read again.
void Extension::RefreshBackdropsInArea(int x, int y, int width, int height, int layer)
{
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
	const int fusionLayer = FusionLayer(layer, "Refresh backdrops in an area");
	ReadBackdrops(fusionLayer, cells, true);
	RefreshAgain(fusionLayer, false, (float)x, (float)y, (float)x + (float)width, (float)y + (float)height);
	FP_CATCH_VOID("RefreshBackdropsInArea")
}

// Reads the backdrops again on each of the next two frames (Handle): an image pasted into the background in the same
// event only becomes an obstacle in Fusion after the events have run, whichever comes first in the event. Reading an
// area that has not changed again costs only the reading: the paths are worked out again only if something changed.
void Extension::RefreshAgain(int fusionLayer, bool all, float x0, float y0, float x1, float y1)
{
	for (LaterRefresh& r : laterRefreshes)
		if (r.fusionLayer == fusionLayer && r.all == all && (all || (r.x0 == x0 && r.y0 == y0 && r.x1 == x1 && r.y1 == y1)))
		{
			r.framesLeft = 2; // (already waiting: wait from now)
			return;
		}
	// Very many areas at once (a refresh for every tile of a level): read the whole of that layer instead
	if (!all && laterRefreshes.size() >= 256)
	{
		laterRefreshes.erase(std::remove_if(laterRefreshes.begin(), laterRefreshes.end(),
			[fusionLayer](const LaterRefresh& r) { return r.fusionLayer == fusionLayer; }), laterRefreshes.end());
		laterRefreshes.push_back({ fusionLayer, true, 0.f, 0.f, 0.f, 0.f, 2 });
		return;
	}
	laterRefreshes.push_back({ fusionLayer, all, x0, y0, x1, y1, 2 });
}

void Extension::SetBackdropPrecision(int precision)
{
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

void Extension::AddObjectsAsTerrain(RunObject*, const TCHAR* name, float multiplier)
{
	FP_TRY
	WarnTerrainMultiplier("Add objects as terrain", multiplier);
	ApplyObjectTerrain(true, name ? DarkEdif::TStringToUTF8(name) : std::string(), multiplier);
	FP_CATCH_VOID("AddObjectsAsTerrain")
}

void Extension::AddAreaAsTerrain(int x, int y, int width, int height, const TCHAR* name, float multiplier)
{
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
	// A rectangle at a new position is a new area (only the same rectangle again changes the old one), so one added
	// somewhere else every frame piles up, and every change to terrain means working the paths out again.
	if (sys.map.PositionAreaCount() >= FlowPath::Map::MaxPositionAreas)
		FlowLog::Warn("TerrainAreaMany", "Add area as terrain: there are %d terrain areas, the most there can be; each new one now replaces the "
			"oldest. A rectangle at a new position adds a new area; for terrain that moves, use \"Add objects as terrain\" (each object "
			"stays one area), or \"Remove all terrain\" before adding the areas again", (int)FlowPath::Map::MaxPositionAreas);
	FP_CATCH_VOID("AddAreaAsTerrain")
}

void Extension::RemoveObjectsFromTerrain(RunObject*)
{
	FP_TRY
	ApplyObjectTerrain(false, std::string(), 1.f);
	FP_CATCH_VOID("RemoveObjectsFromTerrain")
}

// Removes every terrain area, objects' and areas given by position alike.
void Extension::RemoveAllTerrain()
{
	FP_TRY
	sys.map.ClearTerrain();
	FP_CATCH_VOID("RemoveAllTerrain")
}

///
/// PATHFINDER
///

// Scales the pathfinding size of objects (their own size = 100). Lower it if gaps your objects visibly fit through
// count as closed; raise it to keep them further from walls.
void Extension::SetPathfinderSizePercent(int percent)
{
	FP_TRY
	if (percent < 10 || percent > 400)
		FlowLog::Warn("SizePercent", "Set size of all pathfinder objects: %d%% is outside 10..400%%, it is limited to that range", percent);
	sizePercent = (std::min)((std::max)(percent, 10), 400);
	FP_CATCH_VOID("SetPathfinderSizePercent")
}

// Personal space: the instances of a chosen object keep their distance from each other. Each has a circle of the
// given radius around its hotspot (0 = the largest circle that fits inside the object), so bodies may overlap a
// little. The push away from neighbours is added when Direction() is asked for one of them, and the object asking
// is left out. Handle() collects the instances every frame.
//
// These actions only record the object type, so being called once per instance is harmless. On purpose they do
// not call CancelRepeatingObjectAction(): they usually run in "Start of Frame" while Fusion is still setting up, and
// cancelling is a fatal error when the runtime is not in the expected state.
void Extension::GivePersonalSpace(RunObject*, int minRadius, int maxRadius)
{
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
	FP_TRY
	avoidGroups.clear();
	RefreshAgents();
	FP_CATCH_VOID("RemoveAllPersonalSpace")
}

// Makes the picked instances flee from the picked instances of the threat object (all of them if the event picked
// none, see FleeingDirection in Expressions.cpp). Doing it again while they flee updates the settings and adds threats
// they did not know yet. They stop by themselves once safe.
void Extension::MakeObjectsFlee(RunObject*, RunObject*, int safeDistance, float stretch)
{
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
		// At most MaxThreats are remembered (new bullets every frame would otherwise pile up): the ones that are gone
		// are forgotten first, then the oldest.
		constexpr std::size_t MaxThreats = 32;
		for (auto t = state.threats.begin(); state.threats.size() > MaxThreats && t != state.threats.end();)
			t = Runtime.RunObjPtrFromFixed(t->id) ? std::next(t) : state.threats.erase(t);
		if (state.threats.size() > MaxThreats)
			state.threats.erase(state.threats.begin(), state.threats.end() - MaxThreats);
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

///
/// MAP
///

// The cell size, for the same area: the map is made again with cells of this size, and everything on it is kept:
// objects added as obstacles (where they were added), backdrops (read again from the layers they were read from, as
// they are now) and terrain. The remembered paths are worked out again when asked for.
void Extension::SetPathfindingResolution(int cellSize)
{
	FP_TRY
	const char* const action = "Set pathfinding resolution";
	if (cellSize < 2)
		FlowLog::Warn("MapCellSize", "%s: a cell size of %d px is too small, 2 px is used", action, cellSize);
	cellSize = (std::max)(cellSize, 2);
	if ((float)cellSize == sys.map.requestedCellSize)
		return; // the same as now: nothing to do (and the paths are kept)
	const double areaW = (double)sys.map.width * sys.map.cellSize, areaH = (double)sys.map.height * sys.map.cellSize;
	sys.SetCellSize((float)cellSize);
	WarnMapSize((int)(std::min)(std::ceil(areaW / cellSize), 2.0e9), (int)(std::min)(std::ceil(areaH / cellSize), 2.0e9), cellSize, action);
	for (auto& kv : objectObstacles)
	{
		ObjectObstacle& o = kv.second;
		o.cells = sys.map.RectToCells(o.left, o.top, o.right, o.bottom);
		if (o.cells.Valid())
			sys.map.AddObjectCells(o.cells, +1);
	}
	for (auto& kv : maskObstacles)
		FlowPath::ReapplyMaskObstacle(sys.map, kv.second);
	const std::vector<int> layers = backdropLayers;
	for (const int layer : layers)
		ReadBackdrops(layer, sys.map.AllCells(), false);
	sys.map.Refresh();
	FP_CATCH_VOID("SetPathfindingResolution")
}

void Extension::RebuildMap(int width, int height, int cellSize, int originX, int originY)
{
	FP_TRY
	NewMap(width, height, cellSize, originX, originY, "Rebuild map");
	FP_CATCH_VOID("RebuildMap")
}

void Extension::RebuildMapToFitFrame(int cellSize)
{
	FP_TRY
	int w, h;
	FrameSizeInCells((std::max)(cellSize, 2), w, h);
	NewMap(w, h, cellSize, 0, 0, "Rebuild map to cover the whole frame");
	FP_CATCH_VOID("RebuildMapToFitFrame")
}

///
/// PERFORMANCE
///

// Limit path calculations (cells per frame, 0 = no limit): a path is worked out over several frames, this many
// cells per frame for all paths together (at least enough for a path within half a second; see CellsPerFrame).
void Extension::LimitCellsPerFrame(int cells)
{
	FP_TRY
	sys.cellsPerFrame = (std::size_t)(std::max)(cells, 0);
	WarnCellsPerFrame("Limit path calculations per frame");
	FP_CATCH_VOID("LimitCellsPerFrame")
}

// Destination precision (1 = exact): destination cells are grouped into blocks of this many cells, so a moving target
// needs a new path less often. Objects still go to the target's exact position when they get close.
void Extension::SetDestinationPrecision(int cells)
{
	FP_TRY
	if (cells < 1 || cells > 64)
		FlowLog::Warn("DestinationPrecision", "Follow targets every N cells: %d is outside 1..64, it is limited to that range", cells);
	sys.precision = (std::min)((std::max)(cells, 1), 64);
	FP_CATCH_VOID("SetDestinationPrecision")
}

// Update moving targets every N frames (1 = every frame): a target object that moves to another cell is followed
// there at most every N frames; until then objects head for where it was.
void Extension::SetMovingTargetUpdate(int frames)
{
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
	FP_TRY
	if (strength < 0 || strength > 10)
		FlowLog::Warn("CrowdSpreading", "Crowd spreading: %d is outside 0..10, it is limited to that range", strength);
	sys.crowdCost = (float)(std::min)((std::max)(strength, 0), 10);
	FP_CATCH_VOID("SetCrowdSpreading")
}

// Update obstacles from other extensions every N frames (1 = every frame): how often the collision masks of objects
// added as obstacles by their mask are checked for changes (see UpdateMaskObstacles).
void Extension::SetMaskObstacleUpdate(int frames)
{
	FP_TRY
	if (frames < 1 || frames > 600)
		FlowLog::Warn("MaskObstacleUpdate", "Update obstacles from other extensions every N frames: %d is outside 1..600, it is limited to that range", frames);
	maskUpdateEvery = (std::min)((std::max)(frames, 1), 600);
	maskFramesLeft = (std::min)(maskFramesLeft, maskUpdateEvery);
	FP_CATCH_VOID("SetMaskObstacleUpdate")
}

///
/// PATHFINDER DEBUG (the drawing itself is at the end of Extension.cpp)
///

void Extension::DebugShowMap(int on)
{
	FP_TRY
	debugShowMap = on != 0;
	FP_CATCH_VOID("DebugShowMap")
}

// Shows or hides the outline of an object type: records the type only, so repeats per instance are harmless.
void Extension::DebugShowObject(RunObject*, int on)
{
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

void Extension::DebugShowAllObjects(int on)
{
	FP_TRY
	debugShowAll = on != 0;
	if (!debugShowAll)
		debugSeenTypes.clear();
	FP_CATCH_VOID("DebugShowAllObjects")
}
