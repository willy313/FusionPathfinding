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
	// Crash and error logging first, so even a problem in the rest of the set-up is recorded
	FlowLog::Logger::Get().InstallCrashHandlers();
	FlowLog::Logger::Get().BeginSession("Directional pathfinder started");
	FlowLog::Mark(FlowLog::C_Construct);

	LinkAction(0, CreateGrid);
	LinkAction(1, CreateGridFitFrame);
	LinkAction(2, ClearObstacles);
	LinkAction(3, AddFusionObstacles);
	LinkAction(4, AddFusionObstaclesAtLayer);
	LinkAction(5, AddObjectsAsObstacles);
	LinkAction(6, RemoveObjectsAsObstacles);
	LinkAction(7, SetCellsPerFrame);
	LinkAction(8, AddObjectsToAvoid);
	LinkAction(9, AddPositionToAvoid);
	LinkAction(10, RemoveObjectsToAvoid);
	LinkAction(11, ClearAreasToAvoid);
	LinkAction(12, MakeObjectsAvoidEachOther);
	LinkAction(13, StopObjectsAvoidingEachOther);
	LinkAction(14, DebugSaveGridImage);
	LinkAction(15, DebugSaveBoundaryImage);
	LinkAction(16, RescanFusionObstaclesInArea);
	LinkAction(17, RescanAllFusionObstacles);
	LinkAction(18, SetFusionObstaclePrecision);
	LinkAction(19, SetPathfindingSizePercent);
	LinkAction(20, SetLogFile);
	LinkAction(21, RemoveBackdropObstacles);
	LinkAction(22, RemovePersonalSpace);
	LinkAction(23, DebugShowMap);
	LinkAction(24, DebugShowObject);
	LinkAction(25, ClearDiagnostics);

	LinkCondition(0, PositionIsBlocked);
	LinkCondition(1, PathBetweenObjectsIsClear);
	LinkCondition(2, PathBetweenPositionsIsClear);
	LinkCondition(3, ObjectReachedDestination);
	LinkCondition(4, AnyObjectReachedDestination);
	LinkCondition(5, AnyPathBetweenObjectsIsClear);

	LinkExpression(0, Direction);
	LinkExpression(1, DirectionAt);
	LinkExpression(2, PathDistance);
	LinkExpression(3, PathDistanceAt);
	LinkExpression(4, HasPath);
	LinkExpression(5, HasPathAt);
	LinkExpression(6, IsBlocked);
	LinkExpression(7, GridWidth);
	LinkExpression(8, GridHeight);
	LinkExpression(9, CellSize);
	LinkExpression(10, BlockedCells);
	LinkExpression(11, CachedTargets);
	LinkExpression(12, LastError);
	LinkExpression(13, LogPath);
	LinkExpression(14, HasReached);
	LinkExpression(15, Diagnostics);

	// Properties set in the Fusion editor
	const int cell = (std::max)(2, (int)edPtr->Props.GetPropertyNum("Pathfinding resolution: cell size (pixels)"sv));
	int gw = (int)edPtr->Props.GetPropertyNum("Map width (cells, 0 = whole frame)"sv);
	int gh = (int)edPtr->Props.GetPropertyNum("Map height (cells, 0 = whole frame)"sv);
	sys.cellsPerFrame = (std::size_t)(std::max)(0, (int)edPtr->Props.GetPropertyNum("Limit path calculations (cells per frame, 0 = no limit)"sv));
	pendingStartImport = edPtr->Props.IsPropChecked("Add backdrops as obstacles on start"sv);
	debugShowMap = edPtr->Props.IsPropChecked("Debug: show the map on screen"sv);

#ifdef _WIN32
	// Frame size in pixels, used when width/height are 0 ("fit frame")
	if (gw <= 0) gw = (rhPtr->rhLevelSx + cell - 1) / cell;
	if (gh <= 0) gh = (rhPtr->rhLevelSy + cell - 1) / cell;
#else
	if (gw <= 0) gw = 64;
	if (gh <= 0) gh = 64;
#endif
	sys.ResizeGrid(gw, gh, (float)cell, 0.f, 0.f);
	FlowLog::Info("grid %d x %d cells of %d px; limit %zu cells per frame; import Fusion obstacles on start: %s", gw, gh, cell, sys.cellsPerFrame, pendingStartImport ? "yes" : "no");
}

Extension::~Extension()
{
	FlowLog::Mark(FlowLog::C_Destruct);
	DebugFreeBrushes();
	FlowLog::Info("extension destroyed");
	FlowLog::Logger::Get().RemoveCrashHandlers();
}

// Runs every tick of Fusion's runtime
REFLAG Extension::Handle()
{
	FlowLog::Mark(FlowLog::C_Handle);
	FP_TRY
	if (pendingStartImport)
	{
		pendingStartImport = false;
		ImportFusionObstacles(-1);
	}
	// Objects that keep their distance from each other: note where everybody is this tick
	if (!avoidGroups.empty())
		RefreshAgents();
	// Ages the field cache and continues any unfinished builds within the per-frame budget
	sys.Update();

	// What a crash report should say about the current state
	FlowLog::Snapshot snap;
	snap.gridW = sys.grid.width; snap.gridH = sys.grid.height; snap.cell = sys.grid.cellSize;
	snap.fields = (int)sys.fields.size(); snap.agents = (int)sys.crowd.agents.size(); snap.groups = (int)avoidGroups.size();
	snap.obstacleObjects = (int)objectObstacles.size(); snap.areas = (int)sys.grid.zones.size();
	FlowLog::Logger::Get().SetSnapshot(snap);

	// On-screen debug drawing: cover the window so Fusion asks us to draw, and redraw every frame.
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

// A 1x1 image of this colour, of a kind that can be drawn onto the game window (made once, then reused).
static cSurface* DebugBrush(std::unordered_map<std::uint32_t, void*>& brushes, cSurface* frame, const FlowPath::Rgba& c)
{
	const std::uint32_t key = (std::uint32_t)c.r | ((std::uint32_t)c.g << 8) | ((std::uint32_t)c.b << 16);
	const auto found = brushes.find(key);
	if (found != brushes.end())
		return (cSurface*)found->second;

	// Same choice of image kind as DarkEdif's own surfaces: a texture in Direct3D modes, a plain bitmap in Standard mode.
	SurfaceDriver driver = (SurfaceDriver)frame->GetDriver();
	SurfaceType type = SurfaceType::HWA_ManagedTexture;
	int depth = 24;
	if (driver >= SurfaceDriver::Direct3D9)
		depth = 32;
	else if (driver == SurfaceDriver::DIB)
		type = SurfaceType::Memory;

	cSurface* brush = nullptr;
	cSurface* proto = nullptr;
	if (GetSurfacePrototype(&proto, depth, (int)type, (int)driver) && proto)
	{
		brush = NewSurface();
		brush->Create(1, 1, proto);
		if (brush->IsValid())
		{
			if (!brush->Fill(c.r, c.g, c.b))
				FlowLog::Error("DebugBrushFill", "Debug drawing: could not colour the image to draw with (display driver %d, image type %d)", (int)driver, (int)type);
		}
		else
		{
			DeleteSurface(brush);
			brush = nullptr;
		}
	}
	if (!brush)
		FlowLog::Warn("DebugBrush", "Debug drawing: could not create an image to draw with (display driver %d)", (int)driver);
	brushes[key] = brush; // also remembers a failure, so it is not retried every frame
	return brush;
}

// In Direct3D modes the game window is a hardware surface, and only BlitEx can draw a stretched image onto it
// (Stretch fails there). Looked up by ordinal in mmfs2.dll, the way DarkEdif's own Surface code does.
using DebugBlitExFn = BOOL(__thiscall*)(cSurface* self, cSurface& dest, float dX, float dY, float scaleX, float scaleY,
	int sX, int sY, int sW, int sH, LPPOINT center, float angle, BlitMode mode, BlitOp op, LPARAM effectParam, ULONG flags);
static DebugBlitExFn DebugBlitEx()
{
	static DebugBlitExFn fn = []() -> DebugBlitExFn {
		const HMODULE mmfs2 = GetModuleHandle(_T("mmfs2.dll"));
		return mmfs2 ? reinterpret_cast<DebugBlitExFn>(GetProcAddress(mmfs2, MAKEINTRESOURCEA(849))) : nullptr;
	}();
	return fn;
}

void Extension::DebugFreeBrushes()
{
	for (auto& b : debugBrushes)
		if (b.second)
			DeleteSurface((cSurface*)b.second);
	debugBrushes.clear();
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
	sys.grid.Refresh();

	std::vector<FlowPath::DebugFill> fills;
	fills.reserve(1024);
	const float vx0 = (float)wx, vy0 = (float)wy, vx1 = (float)(wx + ww), vy1 = (float)(wy + wh);
	if (debugShowMap)
		FlowPath::CollectDebugCells(sys.grid, true, 0.f, vx0, vy0, vx1, vy1, fills);

	// Each shown object type: cells too close to walls for its size, then per instance its pathfinding size (cyan),
	// personal space (green), rectangle (dark red) and hotspot (magenta cross).
	for (const short oil : debugObjects)
	{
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
			FlowPath::CollectDebugCells(sys.grid, false, radius, vx0, vy0, vx1, vy1, fills);
		for (HeaderObject* const ho : objects)
		{
			const float x = (float)ho->get_X(), y = (float)ho->get_Y();
			float left, top, right, bottom;
			if (ObjectRect(rhPtr, ho, left, top, right, bottom))
				FlowPath::CollectDebugOutline(left, top, right, bottom, FlowPath::Rgba{ 160, 0, 0, 255 }, fills);
			FlowPath::CollectDebugCircle(x, y, PathRadius(ho, sizePercent), FlowPath::Rgba{ 0, 200, 255, 255 }, fills);
			if (const FlowPath::Agent* agent = sys.crowd.Find(ho->GetFixedValue()))
				FlowPath::CollectDebugCircle(agent->x, agent->y, agent->r, FlowPath::Rgba{ 60, 220, 60, 255 }, fills);
			const FlowPath::Rgba cross{ 255, 0, 255, 255 };
			fills.push_back({ (int)x - 4, (int)y, (int)x + 5, (int)y + 1, cross });
			fills.push_back({ (int)x, (int)y - 4, (int)x + 1, (int)y + 5, cross });
		}
	}

	// Hardware window (Direct3D 9/11): BlitEx. Standard mode: Stretch.
	const SurfaceDriver driver = (SurfaceDriver)frame->GetDriver();
	const bool hardware = driver >= SurfaceDriver::Direct3D9 || (SurfaceType)frame->GetType() >= SurfaceType::HWA_Screen;
	const DebugBlitExFn blitEx = hardware ? DebugBlitEx() : nullptr;
	if (hardware && !blitEx)
		FlowLog::Error("DebugNoBlitEx", "Debug drawing: this Fusion runtime has no BlitEx, cannot draw in Direct3D mode");
	int drawn = 0, failed = 0;
	for (const FlowPath::DebugFill& f : fills)
	{
		// frame -> window coordinates, cut to the window
		const int x0 = (std::max)(f.x0 - wx, 0), y0 = (std::max)(f.y0 - wy, 0);
		const int x1 = (std::min)(f.x1 - wx, ww), y1 = (std::min)(f.y1 - wy, wh);
		if (x1 <= x0 || y1 <= y0 || f.color.a == 0)
			continue;
		cSurface* const brush = DebugBrush(debugBrushes, frame, f.color);
		if (!brush)
			continue;
		// BOP_BLEND: dest = (dest * coef + src * (128 - coef)) / 128, so coef 0 is opaque
		const bool opaque = f.color.a >= 255;
		const BlitOp op = opaque ? BlitOp::BOP_COPY : BlitOp::BOP_BLEND;
		const LPARAM coef = opaque ? 0 : (LPARAM)(128 - f.color.a * 128 / 255);
		bool ok;
		if (blitEx)
		{
			POINT center{ 0, 0 }; // with centre (0, 0) the destination point is the top-left corner
			ok = blitEx(brush, *frame, (float)x0, (float)y0, (float)(x1 - x0), (float)(y1 - y0), 0, 0, 1, 1,
				&center, 0.f, BlitMode::BMODE_OPAQUE, op, coef, 0) != FALSE;
		}
		else
			ok = brush->Stretch(*frame, x0, y0, x1 - x0, y1 - y0, BlitMode::BMODE_OPAQUE, op, coef, 0) != FALSE;
		if (ok)
			++drawn;
		else
			++failed;
	}
	if (!debugReported)
	{
		debugReported = true;
		FlowLog::Info("debug drawing: first frame: window %d x %d at (%d, %d), display driver %d, surface type %d, %s, %zu rectangles, %d drawn, %d failed",
			ww, wh, wx, wy, (int)frame->GetDriver(), (int)frame->GetType(), blitEx ? "BlitEx" : "Stretch", fills.size(), drawn, failed);
	}
	if (failed)
		FlowLog::Error("DebugDrawFail", "Debug drawing: %d of %d rectangles could not be drawn (display driver %d)", failed, drawn + failed, (int)frame->GetDriver());
}
#else
void Extension::DebugCoverWindow() {}
void Extension::DebugDraw() {}
void Extension::DebugFreeBrushes() {}
#endif
