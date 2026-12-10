#pragma once
// The on-screen debug drawing: how the extension sees the frame, as lists of coloured rectangles in frame
// coordinates (drawn onto the game window by Extension.cpp).

#include "PathMap.hpp"

namespace FlowPath
{
	struct Rgba { std::uint8_t r = 0, g = 0, b = 0, a = 0; };

	// One filled rectangle, in frame coordinates: [x0, x1) x [y0, y1).
	struct DebugFill { int x0, y0, x1, y1; Rgba color; };

	// Alpha in steps of 32, so neighbouring cells merge and only a few colours are ever needed.
	inline std::uint8_t DebugAlpha(float a) { int v = (int)(a + 16.f) / 32 * 32; return (std::uint8_t)(std::min)(255, (std::max)(32, v)); }
	inline bool SameRgba(const Rgba& a, const Rgba& b) { return a.r == b.r && a.g == b.g && a.b == b.b && a.a == b.a; }

	// The part of the map in view. Neighbouring cells of the same colour in a row become one rectangle, so a screen
	// takes a few hundred.
	// map: obstacles (red), slow terrain (yellow to red-orange), fast terrain (green) and cell lines. radius > 0: what objects of that size see on top of
	// the map: cells they cannot enter (blue) and the zone near walls that costs extra (light blue).
	inline void CollectDebugCells(const Map& m, bool map, float radius,
		float viewX0, float viewY0, float viewX1, float viewY1, std::vector<DebugFill>& out)
	{
		if (m.width <= 0 || m.height <= 0 || std::isnan(viewX0) || std::isnan(viewY0) || std::isnan(viewX1) || std::isnan(viewY1)) return;
		const int cx0 = (std::max)(0, m.CellX(viewX0)), cy0 = (std::max)(0, m.CellY(viewY0));
		const int cx1 = (std::min)(m.width - 1, m.CellX(viewX1)), cy1 = (std::min)(m.height - 1, m.CellY(viewY1));
		if (cx0 > cx1 || cy0 > cy1) return;
		auto px = [&](int cx) { return (int)std::floor(m.originX + cx * m.cellSize); };
		auto py = [&](int cy) { return (int)std::floor(m.originY + cy * m.cellSize); };

		for (int cy = cy0; cy <= cy1; ++cy)
		{
			Rgba run{}; int runStart = -1;
			auto flush = [&](int cxEnd) { if (runStart >= 0 && run.a) out.push_back({ px(runStart), py(cy), px(cxEnd), py(cy + 1), run }); runStart = -1; };
			for (int cx = cx0; cx <= cx1; ++cx)
			{
				const int idx = m.Index(cx, cy);
				Rgba c{};
				if (map)
				{
					if (m.obstacle[idx]) c = Rgba{ 220, 40, 40, 160 };                                      // obstacle
					else if (m.TerrainTypeFor(idx))
					{
						// Slow terrain from yellow (a little slow) to red-orange (10 times as slow or more), lighter than the
						// solid red of obstacles; fast terrain green, stronger the faster (full at 10 times as fast)
						const float t = m.TerrainCostFor(idx), strength = (std::min)(1.f, std::fabs(std::log(t)) / std::log(10.f));
						if (t > 1.f)
						{
							const float k = strength; // 2x: yellow-orange, 3x: orange, 10x: red-orange
							c = Rgba{ 255, (std::uint8_t)(230.f - 150.f * k), (std::uint8_t)(20.f + 10.f * k), DebugAlpha(112.f + 16.f * k) };
						}
						else
							c = Rgba{ 30, 190, 80, DebugAlpha(64.f + 96.f * strength) };
					}
				}
				else if (radius > 0.f && !m.obstacle[idx])
				{
					if (m.BlockedFor(idx, radius)) c = Rgba{ 40, 90, 255, 128 };                        // too close to a wall for this size
					else
					{
						const float wall = m.WallExtraFor(idx, radius);
						if (wall > 0.01f) c = Rgba{ 90, 190, 255, DebugAlpha(128.f * (std::min)(1.f, wall / Map::WallCost)) }; // costs extra near walls
					}
				}
				if (runStart >= 0 && SameRgba(c, run)) continue;
				flush(cx);
				run = c; runStart = cx;
			}
			flush(cx1 + 1);
		}

		if (map && m.cellSize >= 6.f) // cell lines, thin and faint
		{
			const Rgba line{ 90, 90, 90, 64 };
			const int top = py(cy0), bottom = py(cy1 + 1), left = px(cx0), right = px(cx1 + 1);
			for (int cx = cx0; cx <= cx1 + 1; ++cx) out.push_back({ px(cx), top, px(cx) + 1, bottom, line });
			for (int cy = cy0; cy <= cy1 + 1; ++cy) out.push_back({ left, py(cy), right, py(cy) + 1, line });
		}
	}

	// A circle outline as small squares (stretching a 1x1 image is the only drawing primitive needed).
	inline void CollectDebugCircle(float x, float y, float r, const Rgba& color, std::vector<DebugFill>& out)
	{
		if (!(r > 0.f) || r > 100000.f || !(std::fabs(x) < MaxCoordinate) || !(std::fabs(y) < MaxCoordinate)) return;
		const int steps = (std::max)(16, (std::min)(96, (int)(r * 0.75f)));
		for (int i = 0; i < steps; ++i)
		{
			const float a = 6.2831853f * (float)i / (float)steps;
			const int qx = (int)std::lround(x + r * std::cos(a)), qy = (int)std::lround(y + r * std::sin(a));
			out.push_back({ qx - 1, qy - 1, qx + 1, qy + 1, color });
		}
	}
	inline void CollectDebugOutline(float x0, float y0, float x1, float y1, const Rgba& c, std::vector<DebugFill>& out)
	{
		if (!(x1 > x0) || !(y1 > y0)) return;
		const int l = FloorToInt(x0), t = FloorToInt(y0), r = FloorToInt(x1), b = FloorToInt(y1);
		out.push_back({ l, t, r, t + 1, c }); out.push_back({ l, b - 1, r, b, c });
		out.push_back({ l, t, l + 1, b, c }); out.push_back({ r - 1, t, r, b, c });
	}
}
