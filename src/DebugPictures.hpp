#pragma once
// The on-screen debug drawing: how the extension sees the frame, as lists of coloured rectangles in frame
// coordinates (drawn onto the game window by FusionRuntime::DebugPainter in Runtime.cpp).

#include "PathMap.hpp"
#include <cstdio>
#include <string>

namespace FlowPath
{
	struct Rgba { std::uint8_t r = 0, g = 0, b = 0, a = 0; };

	// One filled rectangle, in frame coordinates: [x0, x1) x [y0, y1).
	struct DebugFill { int x0, y0, x1, y1; Rgba color; };

	// Alpha in steps of 32, so neighbouring cells merge and only a few colours are ever needed.
	inline std::uint8_t DebugAlpha(float a) { int v = (int)(a + 16.f) / 32 * 32; return (std::uint8_t)(std::min)(255, (std::max)(32, v)); }
	inline bool SameRgba(const Rgba& a, const Rgba& b) { return a.r == b.r && a.g == b.g && a.b == b.b && a.a == b.a; }

	// Text in a small 5 x 7 pixel font, with a dark shadow so it reads on any background. Letters are drawn upper
	// case; anything the font lacks becomes '?'.
	inline const std::uint8_t* DebugGlyph(char ch)
	{
		static const std::uint8_t letters[26][7] = {
			{14,17,17,31,17,17,17}, {30,17,17,30,17,17,30}, {14,17,16,16,16,17,14}, {30,17,17,17,17,17,30},
			{31,16,16,30,16,16,31}, {31,16,16,30,16,16,16}, {14,17,16,23,17,17,15}, {17,17,17,31,17,17,17},
			{14,4,4,4,4,4,14},      {7,2,2,2,2,18,12},      {17,18,20,24,20,18,17}, {16,16,16,16,16,16,31},
			{17,27,21,21,17,17,17}, {17,17,25,21,19,17,17}, {14,17,17,17,17,17,14}, {30,17,17,30,16,16,16},
			{14,17,17,17,21,18,13}, {30,17,17,30,20,18,17}, {15,16,16,14,1,1,30},   {31,4,4,4,4,4,4},
			{17,17,17,17,17,17,14}, {17,17,17,17,17,10,4},  {17,17,17,21,21,21,10}, {17,17,10,4,10,17,17},
			{17,17,10,4,4,4,4},     {31,1,2,4,8,16,31} };
		static const std::uint8_t digits[10][7] = {
			{14,17,19,21,25,17,14}, {4,12,4,4,4,4,14}, {14,17,1,2,4,8,31}, {31,2,4,2,1,17,14}, {2,6,10,18,31,2,2},
			{31,16,30,1,1,17,14},   {6,8,16,30,17,17,14}, {31,1,2,4,8,8,8}, {14,17,17,14,17,17,14}, {14,17,17,15,1,2,12} };
		static const std::uint8_t space[7] = {}, dot[7] = {0,0,0,0,0,12,12}, dash[7] = {0,0,0,31,0,0,0},
			underscore[7] = {0,0,0,0,0,0,31}, times[7] = {0,0,17,10,4,10,17}, question[7] = {14,17,1,2,4,0,4},
			colon[7] = {0,12,12,0,12,12,0}, slash[7] = {1,1,2,4,8,16,16}, open[7] = {2,4,8,8,8,4,2}, close[7] = {8,4,2,2,2,4,8};
		if (ch >= 'A' && ch <= 'Z') return letters[ch - 'A'];
		if (ch >= 'a' && ch <= 'z') return ch == 'x' ? times : letters[ch - 'a'];
		if (ch >= '0' && ch <= '9') return digits[ch - '0'];
		switch (ch)
		{
		case ' ': return space; case '.': return dot; case '-': return dash; case '_': return underscore;
		case ':': return colon; case '/': return slash; case '(': return open; case ')': return close;
		default: return question;
		}
	}
	constexpr int DebugCharWidth = 6, DebugCharHeight = 7; // (5 pixels and a gap)
	inline int DebugTextWidth(const std::string& text) { return text.empty() ? 0 : (int)text.size() * DebugCharWidth - 1; }
	inline void CollectDebugText(int x, int y, const std::string& text, const Rgba& color, std::vector<DebugFill>& out)
	{
		const Rgba shadow{ 0, 0, 0, 160 };
		for (const Rgba* c : { &shadow, &color })
		{
			const int d = c == &shadow ? 1 : 0;
			for (std::size_t i = 0; i < text.size(); ++i)
			{
				const std::uint8_t* g = DebugGlyph(text[i]);
				const int gx = x + (int)i * DebugCharWidth + d;
				for (int row = 0; row < DebugCharHeight; ++row)
					for (int col = 0; col < 5; )
					{
						if (!(g[row] & (16 >> col))) { ++col; continue; }
						int end = col; while (end < 5 && (g[row] & (16 >> end))) ++end;
						out.push_back({ gx + col, y + row + d, gx + end, y + row + 1 + d, *c });
						col = end;
					}
			}
		}
	}

	// A multiplier as text: 2 -> "2x", 1.5 -> "1.5x", 0.25 -> "0.25x".
	inline std::string MultiplierText(float v)
	{
		char buf[32];
		std::snprintf(buf, sizeof(buf), "%.2f", (double)v);
		std::string t(buf);
		if (t.find('.') != std::string::npos) { while (t.back() == '0') t.pop_back(); if (t.back() == '.') t.pop_back(); }
		return t + "x";
	}

	// The cells in view and up to one cell around them, cut to the map. False if none.
	inline bool DebugCellRange(const Map& m, float viewX0, float viewY0, float viewX1, float viewY1, int& cx0, int& cy0, int& cx1, int& cy1)
	{
		if (m.width <= 0 || m.height <= 0 || std::isnan(viewX0) || std::isnan(viewY0) || std::isnan(viewX1) || std::isnan(viewY1)) return false;
		cx0 = (std::max)(0, m.CellX(viewX0)); cy0 = (std::max)(0, m.CellY(viewY0));
		cx1 = (std::min)(m.width - 1, m.CellX(viewX1)); cy1 = (std::min)(m.height - 1, m.CellY(viewY1));
		return cx0 <= cx1 && cy0 <= cy1;
	}

	// Lines along the edges between a cell (cx, cy) and its neighbour (nx, ny), which may be outside the map,
	// wherever `isEdge(cx, cy, nx, ny)` holds, drawn `thick` pixels wide inside the first cell, `inset` pixels in
	// from the edge. Edges in a row (or column) join into one rectangle.
	template<class Edge>
	inline void CollectDebugEdges(const Map& m, int cx0, int cy0, int cx1, int cy1, int thick, int inset, const Rgba& color,
		Edge isEdge, std::vector<DebugFill>& out)
	{
		auto px = [&](int cx) { return (int)std::floor(m.originX + cx * m.cellSize); };
		auto py = [&](int cy) { return (int)std::floor(m.originY + cy * m.cellSize); };
		auto edge = [&](int cx, int cy, int dx, int dy) { return isEdge(cx, cy, cx + dx, cy + dy); };
		for (int cy = cy0; cy <= cy1; ++cy) // top and bottom edges
			for (const int dy : { -1, 1 })
				for (int cx = cx0; cx <= cx1; )
				{
					if (!edge(cx, cy, 0, dy)) { ++cx; continue; }
					int end = cx; while (end <= cx1 && edge(end, cy, 0, dy)) ++end;
					const int y = dy < 0 ? py(cy) + inset : py(cy + 1) - thick - inset;
					out.push_back({ px(cx), y, px(end), y + thick, color });
					cx = end;
				}
		for (int cx = cx0; cx <= cx1; ++cx) // left and right edges
			for (const int dx : { -1, 1 })
				for (int cy = cy0; cy <= cy1; )
				{
					if (!edge(cx, cy, dx, 0)) { ++cy; continue; }
					int end = cy; while (end <= cy1 && edge(cx, end, dx, 0)) ++end;
					const int x = dx < 0 ? px(cx) + inset : px(cx + 1) - thick - inset;
					out.push_back({ x, py(cy), x + thick, py(end), color });
					cy = end;
				}
	}

	constexpr Rgba DebugTerrainColor{ 40, 230, 110, 255 };

	// The colour of the n-th object type shown with its outline: its reach lines and pathfinding-size circles. Kept
	// clear of the red of obstacles, the green of terrain and personal space, and the magenta of hotspots.
	inline Rgba DebugTypeColor(std::size_t n)
	{
		static const Rgba colors[] = { { 0, 200, 255, 255 }, { 255, 210, 0, 255 }, { 160, 90, 255, 255 }, { 255, 255, 255, 255 },
			{ 255, 130, 0, 255 }, { 40, 80, 255, 255 }, { 255, 130, 190, 255 }, { 150, 110, 60, 255 } };
		return colors[n % (sizeof(colors) / sizeof(colors[0]))];
	}

	// The map in view: obstacles (filled red), terrain (a green outline round each area, with its name and
	// multiplier) and the cell lines.
	inline void CollectDebugCells(const Map& m, float viewX0, float viewY0, float viewX1, float viewY1, std::vector<DebugFill>& out)
	{
		int cx0, cy0, cx1, cy1;
		if (!DebugCellRange(m, viewX0, viewY0, viewX1, viewY1, cx0, cy0, cx1, cy1)) return;
		auto px = [&](int cx) { return (int)std::floor(m.originX + cx * m.cellSize); };
		auto py = [&](int cy) { return (int)std::floor(m.originY + cy * m.cellSize); };

		const Rgba wall{ 220, 40, 40, 160 };
		for (int cy = cy0; cy <= cy1; ++cy) // obstacles, a row of them as one rectangle
			for (int cx = cx0; cx <= cx1; )
			{
				if (!m.obstacle[m.Index(cx, cy)]) { ++cx; continue; }
				int end = cx; while (end <= cx1 && m.obstacle[m.Index(end, cy)]) ++end;
				out.push_back({ px(cx), py(cy), px(end), py(cy + 1), wall });
				cx = end;
			}

		if (m.cellSize >= 6.f) // cell lines, thin and faint
		{
			const Rgba line{ 90, 90, 90, 64 };
			const int top = py(cy0), bottom = py(cy1 + 1), left = px(cx0), right = px(cx1 + 1);
			for (int cx = cx0; cx <= cx1 + 1; ++cx) out.push_back({ px(cx), top, px(cx) + 1, bottom, line });
			for (int cy = cy0; cy <= cy1 + 1; ++cy) out.push_back({ left, py(cy), right, py(cy) + 1, line });
		}

		if (m.terrainType.empty()) return;
		// outline: where a terrain cell meets a cell of other terrain (or none), on the terrain side
		const int thick = m.cellSize >= 6.f ? 2 : 1;
		CollectDebugEdges(m, cx0, cy0, cx1, cy1, thick, 0, DebugTerrainColor, [&](int cx, int cy, int nx, int ny)
		{
			const int a = m.Index(cx, cy);
			if (m.TerrainTypeFor(a) == 0) return false;
			if (!m.InBounds(nx, ny)) return true; // (closed at the edge of the map too)
			const int b = m.Index(nx, ny);
			if (m.TerrainTypeFor(a) == m.TerrainTypeFor(b) && m.TerrainCostFor(a) == m.TerrainCostFor(b)) return false;
			// between two areas the line is drawn once, in the one to the left or above
			return m.TerrainTypeFor(b) == 0 || nx > cx || ny > cy;
		}, out);

		// labels: name and multiplier in the top-left corner of each area, where that area is what the cell shows
		const int fullX0 = (int)std::floor(viewX0), fullY0 = (int)std::floor(viewY0), fullX1 = (int)std::ceil(viewX1), fullY1 = (int)std::ceil(viewY1);
		std::vector<std::pair<int, int>> labelled;
		for (const auto& kv : m.terrain)
		{
			const TerrainArea& z = kv.second.first;
			int ax0, ay0, ax1, ay1;
			if (!m.TerrainCells(z, ax0, ay0, ax1, ay1)) continue;
			const int at = m.Index(ax0, ay0);
			if (m.TerrainTypeFor(at) != z.type || m.TerrainCostFor(at) != z.multiplier) continue; // covered by a later area
			if (std::find(labelled.begin(), labelled.end(), std::make_pair(ax0, ay0)) != labelled.end()) continue;
			const int x = px(ax0) + thick + 2, y = py(ay0) + thick + 2;
			const int roomX = px(ax1 + 1) - thick - 2 - x, roomY = py(ay1 + 1) - thick - 2 - y;
			if (x >= fullX1 || y >= fullY1 || x + roomX <= fullX0 || y + roomY <= fullY0 || roomY < DebugCharHeight) continue;
			const std::string multiplier = MultiplierText(z.multiplier), name = m.TerrainName(z.type);
			std::string text = name.empty() ? multiplier : name + " " + multiplier;
			if (DebugTextWidth(text) > roomX) text = multiplier;
			if (DebugTextWidth(text) > roomX) continue;
			labelled.emplace_back(ax0, ay0);
			CollectDebugText(x, y, text, DebugTerrainColor, out);
		}
	}

	// Where the hotspot of an object of this size can go: a line along the edge of that space, on the inside, so a
	// gap with no line through it is too narrow for the object. `lane` (0, 1, 2, ...) moves the line further in, so
	// the lines of several object types that stop at the same cells lie side by side instead of on top of each other.
	inline void CollectDebugReach(const Map& m, float radius, const Rgba& color, int lane,
		float viewX0, float viewY0, float viewX1, float viewY1, std::vector<DebugFill>& out)
	{
		int cx0, cy0, cx1, cy1;
		if (!(radius >= 0.f) || !DebugCellRange(m, viewX0, viewY0, viewX1, viewY1, cx0, cy0, cx1, cy1)) return;
		const int thick = m.cellSize >= 6.f ? 2 : 1, lanes = (std::max)(1, (int)(m.cellSize * 0.5f) / thick);
		CollectDebugEdges(m, cx0, cy0, cx1, cy1, thick, (std::max)(0, lane) % lanes * thick, color,
			[&](int cx, int cy, int nx, int ny) { return m.InBounds(nx, ny) && !m.BlockedFor(m.Index(cx, cy), radius) && m.BlockedFor(m.Index(nx, ny), radius); }, out);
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
