#include "Common.hpp"
#include <iomanip>
using namespace std::chrono_literals;

///
/// EXTENSION CONSTRUCTOR/DESTRUCTOR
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
	// The log is kept in memory (Diagnostics$). Crash handlers are only installed once a log file is set, and only
	// then is anything written to disk.
	FlowLog::Logger::Get().BeginSession("Directional pathfinder started");
	FlowLog::Mark(FlowLog::C_Construct);
	WatchForCrashes(); // if a log file was set in an earlier frame

	LinkAction(0, RebuildMap);
	LinkAction(1, RebuildMapToFitFrame);
	LinkAction(2, RemoveAllObstacles);
	LinkAction(3, AddBackdropObstacles);
	LinkAction(4, AddBackdropObstaclesOldAction);
	LinkAction(5, AddObjectsAsObstacles);
	LinkAction(6, RemoveObjectsAsObstacles);
	LinkAction(7, LimitCellsPerFrame);
	LinkAction(8, AddObjectsToAvoid);
	LinkAction(9, AddPositionToAvoid);
	LinkAction(10, RemoveObjectsToAvoid);
	LinkAction(11, RemoveAllAreasToAvoid);
	LinkAction(12, GivePersonalSpace);
	LinkAction(13, RemoveAllPersonalSpace);
	LinkAction(14, DebugSaveMapImage);
	LinkAction(15, DebugSaveOutlineImage);
	LinkAction(16, RefreshBackdropsInArea);
	LinkAction(17, RefreshBackdrops);
	LinkAction(18, SetBackdropPrecision);
	LinkAction(19, SetPathfinderSizePercent);
	LinkAction(20, SetLogFile);
	LinkAction(21, RemoveBackdropObstacles);
	LinkAction(22, RemovePersonalSpace);
	LinkAction(23, DebugShowMap);
	LinkAction(24, DebugShowObject);
	LinkAction(25, ClearDiagnostics);
	LinkAction(26, SetDestinationPrecision);
	LinkAction(27, SetMovingTargetUpdate);
	LinkAction(28, SetMaxChaseDistance);
	LinkAction(29, MakeObjectsFlee);
	LinkAction(30, StopObjectsFleeing);
	LinkAction(31, SetCrowdSpreading);
	LinkAction(32, DebugShowAllObjects);
	LinkAction(33, AddObjectsAsTerrain);
	LinkAction(34, AddAreaAsTerrain);
	LinkAction(35, RemoveObjectsFromTerrain);
	LinkAction(36, RemoveAllTerrain);

	LinkCondition(0, PositionIsObstacle);
	LinkCondition(1, PathBetweenObjectsIsClear);
	LinkCondition(2, PathBetweenPositionsIsClear);
	LinkCondition(3, ObjectReachedDestination);
	LinkCondition(4, AnyObjectReachedDestination);
	LinkCondition(5, AnyPathBetweenObjectsIsClear);
	LinkCondition(6, ObjectHasClearPath);
	LinkCondition(7, ObjectHasReached);
	LinkCondition(8, LineOfSightBetweenPositions);
	LinkCondition(9, ObjectCanSeeObject);
	LinkCondition(10, ObjectIsFleeing);
	LinkCondition(11, ObjectReachedFleeDestination);
	LinkCondition(12, ObjectIsOverTerrain);
	LinkCondition(13, ObjectIsOverAnyTerrain);

	LinkExpression(0, Direction);
	LinkExpression(1, DirectionAt);
	LinkExpression(2, PathDistance);
	LinkExpression(3, PathDistanceAt);
	LinkExpression(4, HasPath);
	LinkExpression(5, HasPathAt);
	LinkExpression(6, IsObstacle);
	LinkExpression(7, MapWidth);
	LinkExpression(8, MapHeight);
	LinkExpression(9, CellSize);
	LinkExpression(10, ObstacleCells);
	LinkExpression(11, RememberedDestinations);
	LinkExpression(12, LastError);
	LinkExpression(13, LogPath);
	LinkExpression(14, HasReached);
	LinkExpression(15, Diagnostics);
	LinkExpression(16, DirectionToNearest);
	LinkExpression(17, DistanceToNearest);
	LinkExpression(18, NearestTarget);
	LinkExpression(19, FleeDirection);
	LinkExpression(20, FleeDirectionAt);
	LinkExpression(21, FleeingDirection);
	LinkExpression(22, TerrainAt);
	LinkExpression(23, TerrainCostAt);

	// Properties set in the Fusion editor
	const int cell = (std::max)(2, (int)edPtr->Props.GetPropertyNum("Pathfinding resolution: cell size (pixels)"sv));
	int width = (int)edPtr->Props.GetPropertyNum("Map width (cells, 0 = whole frame)"sv);
	int height = (int)edPtr->Props.GetPropertyNum("Map height (cells, 0 = whole frame)"sv);
	sys.cellsPerFrame = (std::size_t)(std::max)(0, (int)edPtr->Props.GetPropertyNum("Limit path calculations (cells per frame, 0 = no limit)"sv));
	sys.precision = (std::min)((std::max)((int)edPtr->Props.GetPropertyNum("Destination precision (cells, 1 = exact)"sv), 1), 64);
	sys.followEvery = (std::min)((std::max)((int)edPtr->Props.GetPropertyNum("Update moving targets every N frames"sv), 1), 600);
	sys.maxChaseDistance = (std::max)(0.f, edPtr->Props.GetPropertyNum("Maximum chase distance (pixels, 0 = no limit)"sv));
	sys.crowdCost = (std::min)((std::max)(edPtr->Props.GetPropertyNum("Crowd spreading (0 = off, 1 to 10)"sv), 0.f), 10.f);
	readBackdropsOnStart = edPtr->Props.IsPropChecked("Add backdrops as obstacles on start"sv);
	debugShowMap = edPtr->Props.IsPropChecked("Debug: show the map on screen"sv);
	debugShowAll = edPtr->Props.IsPropChecked("Debug: show all object outlines on screen"sv);

	int frameWidth, frameHeight;
	FrameSizeInCells(cell, frameWidth, frameHeight);
	NewMap(width > 0 ? width : frameWidth, height > 0 ? height : frameHeight, cell, 0, 0, "Properties");
	FlowLog::Info("map %d x %d cells of %d px; limit %zu cells per frame; destination precision %d; moving targets every %d frames; chase distance %.0f px; add backdrops on start: %s",
		sys.map.width, sys.map.height, cell, sys.cellsPerFrame, sys.precision, sys.followEvery, sys.maxChaseDistance, readBackdropsOnStart ? "yes" : "no");
}

Extension::~Extension()
{
	FlowLog::Mark(FlowLog::C_Destruct);
	DebugFreeBrushes();
	FlowLog::Info("extension destroyed");
	if (watchingCrashes)
		FlowLog::Logger::Get().RemoveCrashHandlers();
}

void Extension::WatchForCrashes()
{
	if (watchingCrashes || FlowLog::Logger::Get().Path().empty())
		return;
	FlowLog::Logger::Get().InstallCrashHandlers();
	watchingCrashes = true;
}

// Objects destroyed while they were obstacles or terrain would otherwise stay on the map for good.
void Extension::ForgetDestroyedObjects()
{
#ifdef _WIN32
	for (auto it = objectObstacles.begin(); it != objectObstacles.end();)
	{
		if (Runtime.RunObjPtrFromFixed(it->first))
		{
			++it;
			continue;
		}
		sys.map.AddObjectCells(it->second, -1);
		it = objectObstacles.erase(it);
	}
	std::vector<int> gone;
	for (const auto& area : sys.map.terrain)
		if (area.first >= 0 && !Runtime.RunObjPtrFromFixed(area.first)) // negative keys are areas given by position
			gone.push_back(area.first);
	for (const int key : gone)
		sys.map.RemoveTerrain(key);
	for (auto it = fleeing.begin(); it != fleeing.end();)
		it = Runtime.RunObjPtrFromFixed(it->first) ? std::next(it) : fleeing.erase(it);
	for (auto it = fleeReached.begin(); it != fleeReached.end();)
		it = Runtime.RunObjPtrFromFixed(it->first) ? std::next(it) : fleeReached.erase(it);
#endif
}

// Runs every frame
REFLAG Extension::Handle()
{
	FlowLog::Mark(FlowLog::C_Handle);
	FP_TRY
	if (readBackdropsOnStart)
	{
		readBackdropsOnStart = false;
		ReadBackdrops(-1, sys.map.AllCells(), false);
	}
	ForgetDestroyedObjects();
	// Objects with personal space: note where everybody is this frame
	if (!avoidGroups.empty())
		RefreshAgents();
	// Forgets path fields nobody asks for any more, and continues calculations within the per-frame limit
	sys.Update();

	// What a crash report should say about the current state
	FlowLog::Snapshot snap;
	snap.mapW = sys.map.width; snap.mapH = sys.map.height; snap.cell = sys.map.cellSize;
	snap.fields = (int)sys.fields.size(); snap.agents = (int)sys.crowd.agents.size(); snap.groups = (int)avoidGroups.size();
	snap.obstacleObjects = (int)objectObstacles.size(); snap.terrain = (int)sys.map.terrain.size();
	FlowLog::Logger::Get().SetSnapshot(snap);

	// On-screen debug drawing: cover the window so Fusion asks the object to draw, and redraw every frame.
	// When it is turned off, one last redraw clears the screen.
	if (DebugDrawingOn() || debugWasShown)
	{
		debugWasShown = DebugDrawingOn();
		// If Fusion never asks the object to draw, say why that usually is (once): LastError$ shows it too.
		if (debugWasShown && ++debugFramesWithoutDisplay == 60)
			FlowLog::Error("DebugNoDisplay", "Debug drawing is on, but Fusion has not asked the object to draw for 60 frames. "
				"If the object was in this frame before this version, delete it and insert it again; also check it is visible (not hidden by an event or at start).");
		DebugCoverWindow();
		rdPtr->get_roc()->set_changed(true);
		return REFLAG::DISPLAY;
	}
	return REFLAG::NONE;
	FP_CATCH("Handle", REFLAG::NONE)
}

#if PAUSABLE_EXTENSION
// Called when Fusion runtime is pausing - not just the F3 pause dialog
void Extension::FusionRuntimePaused()
{

}

// Called when Fusion runtime is resuming after a pause
void Extension::FusionRuntimeContinued()
{

}
#endif // PAUSABLE_EXTENSION

#if TEXT_OEFLAG_EXTENSION
/* Triggered when the runtime changes the font name or size via built-in actions
 * @param colorEdit If true, font color was edited. If false, the font typeface was.
 * @param rect		If not null, contains a hint as to what size the object should be.
 *					This is based on differences between original font size and current one.
 *					You can ignore this hint, but it indicates you may want to call
 *					rdPtr->get_roc()->SetSize(). */
void Extension::OnFontChanged(bool colorEdit, DarkEdif::Rect * rect)
{
	// Prevent warnings about unused variables
	(void)colorEdit;
	(void)rect;

	// We could call Runtime.Redraw() to redraw ext immediately,
	// but we'll be patient and wait for next event tick
	rdPtr->get_roc()->set_changed(true);
	Runtime.Rehandle();
}

#endif

#if DARKEDIF_DISPLAY_TYPE == DARKEDIF_DISPLAY_MANUAL

void Extension::Display()
{
	// Called by Fusion when it draws this object: the on-screen debug drawing (end of this file)
	FlowLog::Mark(FlowLog::C_Display);
	FP_TRY
	debugFramesWithoutDisplay = 0;
	if (DebugDrawingOn())
		DebugDraw();
	FP_CATCH_VOID("Display")
}


void Extension::GetZoneInfos()
{
	// You can safely do nothing here. Some extensions do:
	// rdPtr->get_rHo()->set_ImgWidth()/set_ImgHeight()
	// but it is done automatically in CF2.5, so shouldn't be necessary.
}

DarkEdif::Surface * Extension::GetDisplaySurface()
{
	// Old style MMF2 fade-in/fade-out transistions requires this function,
	// Auto-rendering of Sprite effects (alpha coeff etc) will be applied by returning a surface here.
	// If you have multiple surfaces, you should can return null here and draw them yourself.
	// If you return null here, Display() will be called instead.
	return nullptr;
}
DarkEdif::CollisionMask * Extension::GetCollisionMask(std::uint32_t flags)
{
	// If your ext supports fine collision, you should return the collision mask corresponding to
	// which pixels have collision and which don't. DarkEdif::Surface can generate collision masks,
	// but it can be computationally expensive.
	// If your ext uses only box collision, DE will detect that and never call this function.
	(void)flags;

	return nullptr;
}

#endif // DARKEDIF_DISPLAY_MANUAL

// These are called if there's no function linked to an ID

void Extension::UnlinkedAction(int ID)
{
	DarkEdif::MsgBox::Error(_T("Extension::UnlinkedAction() called"), _T("Running a fallback for action ID %d. Make sure you ran LinkAction()."), ID);
}

long Extension::UnlinkedCondition(int ID)
{
	DarkEdif::MsgBox::Error(_T("Extension::UnlinkedCondition() called"), _T("Running a fallback for condition ID %d. Make sure you ran LinkCondition()."), ID);
	return 0;
}

long Extension::UnlinkedExpression(int ID)
{
	DarkEdif::MsgBox::Error(_T("Extension::UnlinkedExpression() called"), _T("Running a fallback for expression ID %d. Make sure you ran LinkExpression()."), ID);
	// Unlinked A/C/E is fatal error, but try not to return null string and definitely crash it
	if ((std::size_t)ID < Edif::SDK->ExpressionInfos.size() && Edif::SDK->ExpressionInfos[ID]->Flags.ef == ExpReturnType::String)
		return (long)Runtime.CopyString(_T(""));
	return 0;
}

///
/// ON-SCREEN DEBUG DRAWING
///
// Fusion only asks an object to draw itself when it is on screen, so while debug drawing is on the (invisible)
// object is stretched over the visible window every frame. When Fusion then calls Display(), everything is drawn
// straight onto the game window as filled rectangles: a 1x1 image of each colour, stretched over each rectangle.
// Objects drawn in front of this object (a higher layer, or in front on the same layer) can cover the drawing.

#ifdef _WIN32
static_assert(DARKEDIF_DISPLAY_TYPE == DARKEDIF_DISPLAY_MANUAL, "Debug drawing needs the manual display type (OEFLAGS SPRITES + MANUAL_DISPLAY_EXT)");

void Extension::DebugCoverWindow()
{
	HeaderObject* const ho = rdPtr->get_rHo();
	const bool on = DebugDrawingOn();
	const int w = on ? (std::max)(1, rhPtr->rh3.rh3WindowSx) : 1;
	const int h = on ? (std::max)(1, rhPtr->rh3.rh3WindowSy) : 1;
	ho->SetSize(w, h);
	ho->SetPosition(rhPtr->get_WindowX() + ho->get_ImgXSpot(), rhPtr->get_WindowY() + ho->get_ImgYSpot());
}

// Fusion functions looked up by ordinal in mmfs2.dll, so a runtime without them still loads the extension
// (the way DarkEdif's own Surface code finds BlitEx).
using DebugBlitExFn = BOOL(__thiscall*)(cSurface* self, cSurface& dest, float dX, float dY, float scaleX, float scaleY,
	int sX, int sY, int sW, int sH, LPPOINT center, float angle, BlitMode mode, BlitOp op, LPARAM effectParam, ULONG flags);
using DebugFxFillFn = BOOL(__thiscall*)(cSurface* self, int x, int y, int w, int h, COLORREF c, BlitMode mode, COLORREF rgbaCoef);
template<class Fn> static Fn DebugFusionFunction(int ordinal)
{
	const HMODULE mmfs2 = GetModuleHandle(_T("mmfs2.dll"));
	return mmfs2 ? reinterpret_cast<Fn>(GetProcAddress(mmfs2, MAKEINTRESOURCEA(ordinal))) : nullptr;
}
static DebugBlitExFn DebugBlitEx() { static const DebugBlitExFn fn = DebugFusionFunction<DebugBlitExFn>(849); return fn; }
static DebugFxFillFn DebugFxFill() { static const DebugFxFillFn fn = DebugFusionFunction<DebugFxFillFn>(1118); return fn; }

// Ways to draw a rectangle onto the game window. The first frame tries them in this order and keeps the first that works.
enum DebugMethod { DM_None = 0, DM_FxFill = 1, DM_Brush = 2, DM_SolidFill = 3, DM_Failed = -1 };
static const char* DebugMethodName(int m)
{
	switch (m) {
	case DM_FxFill: return "filled rectangles (fxFill, see-through)";
	case DM_Brush: return "stretched 1x1 images";
	case DM_SolidFill: return "solid filled rectangles (no see-through)";
	default: return "none";
	}
}

// 1x1 images of this colour: coloured in memory (a texture cannot be coloured directly in Direct3D 11), then, for
// Direct3D, copied into a texture. Made once per colour and reused; failures are remembered too.
static std::pair<cSurface*, cSurface*> DebugBrush(std::unordered_map<std::uint32_t, std::pair<void*, void*>>& brushes, cSurface* frame, const FlowPath::Rgba& c)
{
	const std::uint32_t key = (std::uint32_t)c.r | ((std::uint32_t)c.g << 8) | ((std::uint32_t)c.b << 16);
	const auto found = brushes.find(key);
	if (found != brushes.end())
		return { (cSurface*)found->second.first, (cSurface*)found->second.second };

	const SurfaceDriver driver = (SurfaceDriver)frame->GetDriver();
	cSurface* mem = nullptr;
	cSurface* proto = nullptr;
	if (GetSurfacePrototype(&proto, 24, (int)SurfaceType::Memory, (int)SurfaceDriver::DIB) && proto)
	{
		mem = NewSurface();
		mem->Create(1, 1, proto);
		if (!mem->IsValid() || !mem->Fill(c.r, c.g, c.b))
		{
			FlowLog::Error("DebugBrushMem", "Debug drawing: could not make a coloured image in memory");
			DeleteSurface(mem);
			mem = nullptr;
		}
	}
	cSurface* tex = nullptr;
	if (mem && driver >= SurfaceDriver::Direct3D9)
	{
		proto = nullptr;
		if (GetSurfacePrototype(&proto, 32, (int)SurfaceType::HWA_ManagedTexture, (int)driver) && proto)
		{
			tex = NewSurface();
			tex->Create(1, 1, proto);
			if (!tex->IsValid() || !mem->Blit(*tex))
			{
				FlowLog::Error("DebugBrushTex", "Debug drawing: could not copy the coloured image into a texture (display driver %d)", (int)driver);
				DeleteSurface(tex);
				tex = nullptr;
			}
		}
	}
	brushes[key] = { tex, mem };
	return { tex, mem };
}

void Extension::DebugFreeBrushes()
{
	for (auto& b : debugBrushes)
	{
		if (b.second.first) DeleteSurface((cSurface*)b.second.first);
		if (b.second.second) DeleteSurface((cSurface*)b.second.second);
	}
	debugBrushes.clear();
}

// Draws one rectangle (window coordinates) with the given method; false if Fusion refused.
static bool DebugFillRect(int method, cSurface* frame, std::unordered_map<std::uint32_t, std::pair<void*, void*>>& brushes,
	int x, int y, int w, int h, const FlowPath::Rgba& c)
{
	const bool opaque = c.a >= 255;
	const COLORREF rgb = RGB(c.r, c.g, c.b);
	switch (method)
	{
	case DM_FxFill:
	{
		const DebugFxFillFn fxFill = DebugFxFill();
		// rgbaCoef: white keeps the colour, the high byte is the opacity
		return fxFill && fxFill(frame, x, y, w, h, rgb, BlitMode::BMODE_OPAQUE, 0x00FFFFFFu | ((COLORREF)c.a << 24)) != FALSE;
	}
	case DM_Brush:
	{
		const auto brush = DebugBrush(brushes, frame, c);
		// BOP_BLEND: dest = (dest * coef + src * (128 - coef)) / 128, so coef 0 is opaque
		const BlitOp op = opaque ? BlitOp::BOP_COPY : BlitOp::BOP_BLEND;
		const LPARAM coef = opaque ? 0 : (LPARAM)(128 - c.a * 128 / 255);
		const DebugBlitExFn blitEx = DebugBlitEx();
		if (blitEx && ((SurfaceDriver)frame->GetDriver() >= SurfaceDriver::Direct3D9))
		{
			POINT center{ 0, 0 }; // with centre (0, 0) the destination point is the top-left corner
			for (cSurface* src : { brush.first, brush.second })
				if (src && blitEx(src, *frame, (float)x, (float)y, (float)w, (float)h, 0, 0, 1, 1, &center, 0.f, BlitMode::BMODE_OPAQUE, op, coef, 0) != FALSE)
					return true;
			return false;
		}
		return brush.second && brush.second->Stretch(*frame, x, y, w, h, BlitMode::BMODE_OPAQUE, op, coef, 0) != FALSE;
	}
	case DM_SolidFill:
		return frame->Fill(x, y, w, h, rgb) != FALSE;
	default:
		return false;
	}
}

void Extension::DebugDraw()
{
	cSurface* const frame = WinGetSurface((int)rhPtr->rhIdEditWin);
	if (!frame)
	{
		FlowLog::Error("DebugNoFrame", "Debug drawing: could not get the game window's image to draw on");
		return;
	}
	const int wx = rhPtr->get_WindowX(), wy = rhPtr->get_WindowY();
	const int ww = rhPtr->rh3.rh3WindowSx, wh = rhPtr->rh3.rh3WindowSy;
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
		for (const AvoidGroup& g : avoidGroups) add(g.oil);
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

	// The first time, find a way of drawing this Fusion runtime and display mode accept: try each on the first
	// rectangle until one works, and report the outcome once.
	std::string tried;
	int drawn = 0, failed = 0;
	for (const FlowPath::DebugFill& f : fills)
	{
		// frame -> window coordinates, cut to the window
		const int x0 = (std::max)(f.x0 - wx, 0), y0 = (std::max)(f.y0 - wy, 0);
		const int x1 = (std::min)(f.x1 - wx, ww), y1 = (std::min)(f.y1 - wy, wh);
		if (x1 <= x0 || y1 <= y0 || f.color.a == 0)
			continue;
		if (debugMethod == DM_None)
		{
			for (const int m : { DM_FxFill, DM_Brush, DM_SolidFill })
			{
				if (DebugFillRect(m, frame, debugBrushes, x0, y0, x1 - x0, y1 - y0, f.color))
				{
					debugMethod = m;
					break;
				}
				tried += std::string(tried.empty() ? "" : ", ") + DebugMethodName(m) + " failed";
			}
			if (debugMethod == DM_None)
				debugMethod = DM_Failed;
			debugMethodName = DebugMethodName(debugMethod);
			FlowLog::Info("debug drawing: window %d x %d, display driver %d, window surface type %d; %s%sdrawing with: %s",
				ww, wh, (int)frame->GetDriver(), (int)frame->GetType(), tried.c_str(), tried.empty() ? "" : "; ", DebugMethodName(debugMethod));
			if (debugMethod == DM_Failed)
				FlowLog::Error("DebugNoMethod", "Debug drawing: none of the ways to draw work in this display mode (driver %d); try Standard or Direct3D 9 to compare", (int)frame->GetDriver());
			++drawn;
			continue;
		}
		if (debugMethod == DM_Failed)
			return;
		if (DebugFillRect(debugMethod, frame, debugBrushes, x0, y0, x1 - x0, y1 - y0, f.color))
			++drawn;
		else
			++failed;
	}
	if (failed)
		FlowLog::Error("DebugDrawFail", "Debug drawing: %d of %d rectangles could not be drawn with %s", failed, drawn + failed, DebugMethodName(debugMethod));
}
#else
void Extension::DebugCoverWindow() {}
void Extension::DebugDraw() {}
void Extension::DebugFreeBrushes() {}
#endif
