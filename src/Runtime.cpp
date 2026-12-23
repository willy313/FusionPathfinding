#include "Common.hpp"

// The parts of the extension that differ between Fusion runtimes (see FusionRuntime.hpp for what each one does).
// Windows has them all. Other runtimes have simple stand-ins for now, so the rest of the extension builds and runs
// there; each is marked "Other runtimes" with what it should do once written.
//
// (DarkEdif's project compiles a file named Runtime.cpp on every runtime; this one replaces its empty template.)

#ifdef _WIN32

///
/// WINDOWS
///

void FusionRuntime::DebugOutput(const char* warning)
{
	OutputDebugStringA((std::string("Directional pathfinder: ") + warning + "\n").c_str());
}

void FusionRuntime::FrameSize(RunHeader* rh, int& width, int& height)
{
	width = rh->rhLevelSx;
	height = rh->rhLevelSy;
}

void FusionRuntime::WindowRect(RunHeader* rh, int& x, int& y, int& width, int& height)
{
	x = rh->get_WindowX();
	y = rh->get_WindowY();
	width = rh->rh3.rh3WindowSx;
	height = rh->rh3.rh3WindowSy;
}

// hoRect is the rectangle the object is drawn in, in window coordinates (scaled and turned). It is only used when it
// agrees with the image rectangle (the same centre, within the object's size): just after the object is created or
// moved by an event it can be out of date.
bool FusionRuntime::DisplayRect(RunHeader* rh, HeaderObject* ho, float& left, float& top, float& right, float& bottom)
{
	if (ho->hoRect.right <= ho->hoRect.left || ho->hoRect.bottom <= ho->hoRect.top)
		return false;
	const float bl = (float)(ho->hoRect.left + rh->get_WindowX()), bt = (float)(ho->hoRect.top + rh->get_WindowY());
	const float br = (float)(ho->hoRect.right + rh->get_WindowX()), bb = (float)(ho->hoRect.bottom + rh->get_WindowY());
	const float acx = (left + right) * 0.5f, acy = (top + bottom) * 0.5f; // (left..bottom: the image rectangle)
	const float bcx = (bl + br) * 0.5f, bcy = (bt + bb) * 0.5f;
	const float tolX = (std::max)(right - left, br - bl), tolY = (std::max)(bottom - top, bb - bt);
	if (std::fabs(acx - bcx) > tolX * 0.5f || std::fabs(acy - bcy) > tolY * 0.5f)
		return false;
	left = bl; top = bt; right = br; bottom = bb;
	return true;
}

// The condition's event header sits just before its first parameter.
bool FusionRuntime::ConditionIsNegated(const Edif::Runtime& runtime)
{
	const event2* const ev = (const event2*)((const char*)runtime.ParamZero - CND_SIZE);
	return (ev->evtFlags2 & EVFLAG2_NOT) != 0;
}

bool FusionRuntime::BackdropObstacleIn(HeaderObject* self, int x, int y, int width, int height, int fusionLayer)
{
	constexpr int CM_TEST_OBSTACLE_PLAN = 0; // Fusion's collision plane for "obstacle" (platform is 1)
	// Seen in Fusion: the test gives NONZERO when the rectangle is free and 0 when it touches an obstacle (the
	// opposite of what its name suggests).
	return callColMaskTestRect(self, x, y, width, height, fusionLayer, CM_TEST_OBSTACLE_PLAN) == 0;
}

// ---- Other extensions' collision masks ----
// Fusion keeps a table of the functions of every extension in the application, one entry per extension; an
// extension object's type (hoType) is KPX_BASE + its extension's place in that table. The size of an entry is
// checked once, by finding this extension's own entry; if it cannot be found, no masks are read and objects are
// added by their rectangle.

// This extension's own HandleRunObject, as DarkEdif exports it to Fusion (Lib/Shared/Edif.General.cpp)
REFLAG FusionAPI HandleRunObject(RUNDATA* rdPtr);

// The entry of an object's extension, for a guess of the entry size (null if the object is not an extension).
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

// Asks an extension for its collision mask (flags 0: the mask for obstacles). Null if it has none, or if the extension
// crashed while making it (`crashed` is then true): the game goes on without the mask.
static sMask* AskCollisionMask(const kpj* entry, HeaderObject* ho, bool& crashed)
{
	__try { return entry->GetRunObjectCollisionMask ? entry->GetRunObjectCollisionMask(ho, 0) : nullptr; }
	__except (EXCEPTION_EXECUTE_HANDLER) { crashed = true; return nullptr; }
}

bool FusionRuntime::CollisionMask(RunHeader* rh, HeaderObject* self, HeaderObject* ho, FlowPath::MaskView& mask, float& left, float& top)
{
	if (!ho || ho->hoType < KPX_BASE || ho == self)
		return false;
	static int entrySize = -1; // -1 = not looked for yet, 0 = not found (the same for the whole application)
	if (entrySize < 0)
	{
		entrySize = 0;
		for (const int size : { (int)sizeof(kpj), (int)KPJ_SIZE })
			if (EntryIsOurs(ExtensionEntry(rh, self, size)))
			{
				entrySize = size;
				break;
			}
		if (entrySize == 0)
			FlowLog::Warn("MaskTable", "Add obstacles: this version of Fusion does not let the pathfinder read other extensions' collision "
				"masks, so they are added by their rectangle");
	}
	const kpj* const entry = ExtensionEntry(rh, ho, entrySize);
	bool crashed = false;
	sMask* const m = entry ? AskCollisionMask(entry, ho, crashed) : nullptr;
	if (crashed)
		FlowLog::Warn("MaskCrash", "Add obstacles: another extension failed while giving the collision mask of object %d, so the object is "
			"added by its rectangle, or keeps its last mask", ho->GetFixedValue());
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

// ---- On-screen debug drawing ----
// Everything is drawn straight onto the game window as filled rectangles. Fusion's display modes accept different
// ways of doing that, so the first frame tries them in turn and keeps the first that works.

// Fusion functions looked up by ordinal in mmfs2.dll, so a runtime without them still loads the extension
// (the way DarkEdif's own Surface code finds BlitEx).
using BlitExFn = BOOL(__thiscall*)(cSurface* self, cSurface& dest, float dX, float dY, float scaleX, float scaleY,
	int sX, int sY, int sW, int sH, LPPOINT center, float angle, BlitMode mode, BlitOp op, LPARAM effectParam, ULONG flags);
using FxFillFn = BOOL(__thiscall*)(cSurface* self, int x, int y, int w, int h, COLORREF c, BlitMode mode, COLORREF rgbaCoef);
template<class Fn> static Fn FusionFunction(int ordinal)
{
	const HMODULE mmfs2 = GetModuleHandle(_T("mmfs2.dll"));
	return mmfs2 ? reinterpret_cast<Fn>(GetProcAddress(mmfs2, MAKEINTRESOURCEA(ordinal))) : nullptr;
}
static BlitExFn BlitEx() { static const BlitExFn fn = FusionFunction<BlitExFn>(849); return fn; }
static FxFillFn FxFill() { static const FxFillFn fn = FusionFunction<FxFillFn>(1118); return fn; }

// The ways to draw a rectangle, in the order they are tried.
enum DrawMethod { DM_None = 0, DM_FxFill = 1, DM_Brush = 2, DM_SolidFill = 3, DM_Failed = -1 };
static const char* DrawMethodName(int m)
{
	switch (m) {
	case DM_FxFill: return "filled rectangles (fxFill, see-through)";
	case DM_Brush: return "stretched 1x1 images";
	case DM_SolidFill: return "solid filled rectangles (no see-through)";
	default: return "none";
	}
}

using Brushes = std::unordered_map<std::uint32_t, std::pair<void*, void*>>;

// 1x1 images of this colour: coloured in memory (a texture cannot be coloured directly in Direct3D 11), then, for
// Direct3D, copied into a texture. Made once per colour and reused; failures are remembered too.
static std::pair<cSurface*, cSurface*> Brush(Brushes& brushes, cSurface* frame, const FlowPath::Rgba& c)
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
			FlowLog::Warn("DebugBrushMem", "Debug drawing: could not make a coloured image in memory");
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
				FlowLog::Warn("DebugBrushTex", "Debug drawing: could not copy the coloured image into a texture (display driver %d)", (int)driver);
				DeleteSurface(tex);
				tex = nullptr;
			}
		}
	}
	brushes[key] = { tex, mem };
	return { tex, mem };
}

// Draws one rectangle (window coordinates) with the given method; false if Fusion refused.
static bool FillRect(int method, cSurface* frame, Brushes& brushes, int x, int y, int w, int h, const FlowPath::Rgba& c)
{
	const bool opaque = c.a >= 255;
	const COLORREF rgb = RGB(c.r, c.g, c.b);
	switch (method)
	{
	case DM_FxFill:
	{
		const FxFillFn fxFill = FxFill();
		// rgbaCoef: white keeps the colour, the high byte is the opacity
		return fxFill && fxFill(frame, x, y, w, h, rgb, BlitMode::BMODE_OPAQUE, 0x00FFFFFFu | ((COLORREF)c.a << 24)) != FALSE;
	}
	case DM_Brush:
	{
		const auto brush = Brush(brushes, frame, c);
		// BOP_BLEND: dest = (dest * coef + src * (128 - coef)) / 128, so coef 0 is opaque
		const BlitOp op = opaque ? BlitOp::BOP_COPY : BlitOp::BOP_BLEND;
		const LPARAM coef = opaque ? 0 : (LPARAM)(128 - c.a * 128 / 255);
		const BlitExFn blitEx = BlitEx();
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

void FusionRuntime::DebugPainter::Draw(RunHeader* rh, const std::vector<FlowPath::DebugFill>& fills)
{
	cSurface* const frame = WinGetSurface((int)rh->rhIdEditWin);
	if (!frame)
	{
		FlowLog::Warn("DebugNoFrame", "Debug drawing: could not get the game window's image to draw on");
		return;
	}
	int wx, wy, ww, wh;
	WindowRect(rh, wx, wy, ww, wh);
	int drawn = 0, failed = 0;
	for (const FlowPath::DebugFill& f : fills)
	{
		// frame -> window coordinates, cut to the window
		const int x0 = (std::max)(f.x0 - wx, 0), y0 = (std::max)(f.y0 - wy, 0);
		const int x1 = (std::min)(f.x1 - wx, ww), y1 = (std::min)(f.y1 - wy, wh);
		if (x1 <= x0 || y1 <= y0 || f.color.a == 0)
			continue;
		if (method == DM_None)
		{
			// The first time: try each way on this rectangle until one works (a warning if none does)
			for (const int m : { DM_FxFill, DM_Brush, DM_SolidFill })
				if (FillRect(m, frame, brushes, x0, y0, x1 - x0, y1 - y0, f.color))
				{
					method = m;
					break;
				}
			if (method == DM_None)
			{
				method = DM_Failed;
				FlowLog::Warn("DebugNoMethod", "Debug drawing: none of the ways to draw work in this display mode (driver %d); try Standard or Direct3D 9 to compare", (int)frame->GetDriver());
			}
			++drawn;
			continue;
		}
		if (method == DM_Failed)
			return;
		if (FillRect(method, frame, brushes, x0, y0, x1 - x0, y1 - y0, f.color))
			++drawn;
		else
			++failed;
	}
	if (failed)
		FlowLog::Warn("DebugDrawFail", "Debug drawing: %d of %d rectangles could not be drawn with %s", failed, drawn + failed, DrawMethodName(method));
}

void FusionRuntime::DebugPainter::Free()
{
	for (auto& b : brushes)
	{
		if (b.second.first) DeleteSurface((cSurface*)b.second.first);
		if (b.second.second) DeleteSurface((cSurface*)b.second.second);
	}
	brushes.clear();
}

#else

///
/// OTHER RUNTIMES (stand-ins until they are written)
///

// Other runtimes: the debug output, through DarkEdif (Android: logcat).
void FusionRuntime::DebugOutput(const char* warning) { LOGW("Directional pathfinder: %s\n", warning); }

// Other runtimes: the frame's (level's) size. Until then a fixed size, with a warning; "Rebuild map with a custom
// size" sets the real one.
void FusionRuntime::FrameSize(RunHeader* rh, int& width, int& height)
{
	(void)rh;
	width = 1024;
	height = 768;
	FlowLog::Warn("PortFrameSize", "This runtime cannot tell the frame size yet: the map covers 1024 x 768 px; use \"Rebuild map with a custom size\"");
}

// Other runtimes: the window's size. Only the debug drawing needs it.
void FusionRuntime::WindowRect(RunHeader* rh, int& x, int& y, int& width, int& height)
{
	x = rh->get_WindowX();
	y = rh->get_WindowY();
	width = height = 0;
}

// Other runtimes: the drawn rectangle of a scaled or turned object. Until then the image rectangle is used.
bool FusionRuntime::DisplayRect(RunHeader*, HeaderObject*, float&, float&, float&, float&) { return false; }

// Other runtimes: whether the condition is negated. Until then negated picking conditions pick like plain ones.
bool FusionRuntime::ConditionIsNegated(const Edif::Runtime&) { return false; }

// Other runtimes: Fusion's backdrop collision test. Until then backdrops are not read (objects as obstacles work).
bool FusionRuntime::BackdropObstacleIn(HeaderObject*, int, int, int, int, int)
{
	FlowLog::Warn("PortBackdrops", "This runtime cannot read backdrops as obstacles yet: add objects as obstacles instead");
	return false;
}

// Other runtimes: other extensions' collision masks. Until then such objects are added by their rectangle.
bool FusionRuntime::CollisionMask(RunHeader*, HeaderObject*, HeaderObject*, FlowPath::MaskView&, float&, float&) { return false; }

// Other runtimes: the on-screen debug drawing. Until then nothing is drawn.
void FusionRuntime::DebugPainter::Draw(RunHeader*, const std::vector<FlowPath::DebugFill>&)
{
	FlowLog::Warn("PortDebugDraw", "This runtime cannot show the debug drawing yet");
}
void FusionRuntime::DebugPainter::Free() { brushes.clear(); }

#endif
