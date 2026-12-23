#pragma once
// The few things the extension reads from (or draws onto) the Fusion runtime that DarkEdif has no function for on
// every runtime. Everything else in the extension uses DarkEdif's own functions (object positions, sizes, picking,
// Fixed values), which work the same on Windows, Android and iOS.
//
// They are implemented in Runtime.cpp: for Windows in full, for other runtimes with simple stand-ins (marked "Other
// runtimes"). Bringing the extension to another runtime means writing these functions for it; the pathfinding core
// (PathMap.hpp, PathField.hpp, FlowField.hpp, Crowd.hpp, Unstick.hpp, MaskObstacle.hpp) is plain C++ and needs no change.

#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

namespace FlowPath { struct MaskView; struct DebugFill; }

namespace FusionRuntime
{
	// Writes a warning to the debug output, for the developer (Windows: seen in Visual Studio or DebugView). Never a file.
	void DebugOutput(const char* warning);

	// The frame's size in pixels (the whole level, not just the window).
	void FrameSize(RunHeader* rh, int& width, int& height);

	// The visible part of the frame: its top-left in frame pixels and its size.
	void WindowRect(RunHeader* rh, int& x, int& y, int& width, int& height);

	// The rectangle the object is drawn in (frame pixels), which takes scaling and turning into account. False if the
	// runtime cannot tell; the object's image rectangle is used then (see ObjectRect in ObjectGeometry.hpp).
	bool DisplayRect(RunHeader* rh, HeaderObject* ho, float& left, float& top, float& right, float& bottom);

	// Whether the condition being checked is negated (shown with a red X in the event editor).
	bool ConditionIsNegated(const Edif::Runtime& runtime);

	// Whether the rectangle (frame pixels) touches a backdrop obstacle on the layer (Fusion's number: 0 = first layer,
	// -1 = all layers). `self` is the pathfinder object, which asks.
	bool BackdropObstacleIn(HeaderObject* self, int x, int y, int width, int height, int fusionLayer);

	// The collision mask another extension's object gives, and the frame position of the mask's top-left pixel (both only
	// set if one is Given). `self` is the pathfinder object. The mask belongs to the other extension: read it at once.
	enum class MaskAnswer
	{
		Given,    // here it is
		NotNow,   // the extension can give masks, but has none for this object at the moment (it may later)
		NoMasks,  // not another extension's object, or an extension that never gives masks
		NotFound, // another extension's object, but its extension could not be found to ask it
	};
	MaskAnswer CollisionMask(RunHeader* rh, HeaderObject* self, HeaderObject* ho, FlowPath::MaskView& mask, float& left, float& top);

	// Draws the on-screen debug drawing: filled rectangles in frame pixels, onto the game window. Keeps what it needs
	// between frames (the way of drawing that works, and images made for it) until it is destroyed.
	class DebugPainter
	{
	public:
		DebugPainter() = default;
		DebugPainter(const DebugPainter&) = delete;
		DebugPainter& operator=(const DebugPainter&) = delete;
		~DebugPainter() { Free(); }
		void Draw(RunHeader* rh, const std::vector<FlowPath::DebugFill>& fills);
		void Free(); // forgets the images made for drawing

	private:
		int method = 0; // how rectangles are drawn: 0 = not chosen yet (see Runtime.cpp)
		std::unordered_map<std::uint32_t, std::pair<void*, void*>> brushes; // colour -> images of that colour
	};
}
