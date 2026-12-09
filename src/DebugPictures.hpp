#pragma once
// Pictures of how the extension sees the frame, for checking a game's set-up:
//  - PNG images of the map, for the "save an image" debug actions;
//  - lists of coloured rectangles for the on-screen debug drawing (drawn by Extension.cpp).

#include "PathMap.hpp"

namespace FlowPath
{
	// ---- Debug images -------------------------------------------------------------------------------------------
	// Pictures of the map, saved as transparent PNG files that line up 1:1 with the frame (when the map starts at 0,0),
	// so they can be shown over the game with Fusion's own Active Picture.
	struct Rgba { std::uint8_t r = 0, g = 0, b = 0, a = 0; };
	struct DebugCircle { float x, y, r; Rgba color; };
	struct DebugRect { float x0, y0, x1, y1; Rgba color; };
	struct DebugImage { int width = 0, height = 0; std::vector<std::uint8_t> rgba; };

	inline std::uint32_t Crc32(const std::uint8_t* data, size_t n, std::uint32_t crc = 0)
	{
		static std::uint32_t table[256];
		static bool ready = false;
		if (!ready)
		{
			for (std::uint32_t i = 0; i < 256; ++i)
			{
				std::uint32_t c = i;
				for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : (c >> 1);
				table[i] = c;
			}
			ready = true;
		}
		crc = ~crc;
		for (size_t i = 0; i < n; ++i) crc = table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
		return ~crc;
	}
	inline std::uint32_t Adler32(const std::uint8_t* data, size_t n)
	{
		std::uint32_t a = 1, b = 0;
		for (size_t i = 0; i < n; ++i) { a = (a + data[i]) % 65521u; b = (b + a) % 65521u; }
		return (b << 16) | a;
	}

	// Minimal PNG writer (RGBA, 8 bit, uncompressed deflate blocks): no libraries needed.
	inline std::vector<std::uint8_t> EncodePng(int w, int h, const std::vector<std::uint8_t>& rgba)
	{
		std::vector<std::uint8_t> out;
		if (w <= 0 || h <= 0 || rgba.size() < (size_t)w * h * 4) return out;
		auto be32 = [](std::vector<std::uint8_t>& v, std::uint32_t x) { v.push_back(x >> 24); v.push_back(x >> 16); v.push_back(x >> 8); v.push_back(x); };
		auto chunk = [&](const char* type, const std::vector<std::uint8_t>& data) {
			be32(out, (std::uint32_t)data.size());
			std::vector<std::uint8_t> body(type, type + 4);
			body.insert(body.end(), data.begin(), data.end());
			out.insert(out.end(), body.begin(), body.end());
			be32(out, Crc32(body.data(), body.size()));
		};
		const std::uint8_t sig[8] = { 0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A };
		out.insert(out.end(), sig, sig + 8);

		std::vector<std::uint8_t> ihdr;
		be32(ihdr, (std::uint32_t)w); be32(ihdr, (std::uint32_t)h);
		ihdr.push_back(8); ihdr.push_back(6); ihdr.push_back(0); ihdr.push_back(0); ihdr.push_back(0); // 8 bit RGBA
		chunk("IHDR", ihdr);

		std::vector<std::uint8_t> raw; // scanlines, each with filter byte 0
		raw.reserve((size_t)h * (1 + (size_t)w * 4));
		for (int y = 0; y < h; ++y)
		{
			raw.push_back(0);
			raw.insert(raw.end(), rgba.begin() + (size_t)y * w * 4, rgba.begin() + (size_t)(y + 1) * w * 4);
		}
		std::vector<std::uint8_t> z; z.push_back(0x78); z.push_back(0x01);
		for (size_t pos = 0; pos < raw.size();)
		{
			const size_t len = (std::min)((size_t)65535, raw.size() - pos);
			z.push_back(pos + len == raw.size() ? 1 : 0);
			z.push_back(len & 0xFF); z.push_back(len >> 8); z.push_back(~len & 0xFF); z.push_back((~len >> 8) & 0xFF);
			z.insert(z.end(), raw.begin() + pos, raw.begin() + pos + len);
			pos += len;
		}
		be32(z, Adler32(raw.data(), raw.size()));
		chunk("IDAT", z);
		chunk("IEND", std::vector<std::uint8_t>());
		return out;
	}

	// radius > 0 also shows what a mover of that radius sees: cells it cannot enter and the zone that costs extra.
	inline DebugImage RenderDebugImage(const Map& m, float radius, bool cellLines,
		const std::vector<DebugRect>& rects, const std::vector<DebugCircle>& circles)
	{
		DebugImage img;
		const float totalW = m.width * m.cellSize, totalH = m.height * m.cellSize;
		float scale = 1.f; // shrink very large frames so the image stays a reasonable size
		while ((totalW / scale) * (totalH / scale) > 4.0e6f) scale += 1.f;
		img.width = (std::max)(1, (int)std::ceil(totalW / scale));
		img.height = (std::max)(1, (int)std::ceil(totalH / scale));
		img.rgba.assign((size_t)img.width * img.height * 4, 0);

		auto blend = [&](int x, int y, const Rgba& c) {
			if (x < 0 || y < 0 || x >= img.width || y >= img.height) return;
			std::uint8_t* p = &img.rgba[((size_t)y * img.width + x) * 4];
			const float sa = c.a / 255.f, da = p[3] / 255.f, oa = sa + da * (1.f - sa);
			if (oa <= 0.f) return;
			p[0] = (std::uint8_t)((c.r * sa + p[0] * da * (1.f - sa)) / oa + 0.5f);
			p[1] = (std::uint8_t)((c.g * sa + p[1] * da * (1.f - sa)) / oa + 0.5f);
			p[2] = (std::uint8_t)((c.b * sa + p[2] * da * (1.f - sa)) / oa + 0.5f);
			p[3] = (std::uint8_t)(oa * 255.f + 0.5f);
		};
		auto fill = [&](int x0, int y0, int x1, int y1, const Rgba& c) {
			for (int y = y0; y < y1; ++y) for (int x = x0; x < x1; ++x) blend(x, y, c);
		};

		for (int cy = 0; cy < m.height; ++cy)
			for (int cx = 0; cx < m.width; ++cx)
			{
				const int x0 = (int)std::floor(cx * m.cellSize / scale), y0 = (int)std::floor(cy * m.cellSize / scale);
				const int x1 = (std::max)(x0 + 1, (int)std::floor((cx + 1) * m.cellSize / scale));
				const int y1 = (std::max)(y0 + 1, (int)std::floor((cy + 1) * m.cellSize / scale));
				const int idx = m.Index(cx, cy);
				if (m.obstacle[idx]) fill(x0, y0, x1, y1, Rgba{ 220, 40, 40, 170 });                       // obstacle
				else if (radius > 0.f && m.BlockedFor(idx, radius)) fill(x0, y0, x1, y1, Rgba{ 255, 140, 0, 150 }); // too close to a wall for this radius
				else
				{
					const float wall = m.WallExtraFor(idx, radius);
					if (wall > 0.01f) fill(x0, y0, x1, y1, Rgba{ 255, 215, 0, (std::uint8_t)(std::min)(130.f, 130.f * wall / Map::WallCost) }); // costs extra near walls
				}
				const float area = m.AreaExtraFor(idx);
				if (area > 0.01f) fill(x0, y0, x1, y1, Rgba{ 40, 90, 255, (std::uint8_t)(std::min)(170.f, 170.f * area / Map::AvoidCost) }); // area to avoid
			}

		if (cellLines && m.cellSize / scale >= 6.f)
		{
			const Rgba line{ 90, 90, 90, 100 };
			for (int cx = 0; cx <= m.width; ++cx) { const int x = (int)std::floor(cx * m.cellSize / scale); fill(x, 0, x + 1, img.height, line); }
			for (int cy = 0; cy <= m.height; ++cy) { const int y = (int)std::floor(cy * m.cellSize / scale); fill(0, y, img.width, y + 1, line); }
		}
		for (const DebugRect& r : rects)
		{
			const int x0 = (int)((r.x0 - m.originX) / scale), x1 = (int)((r.x1 - m.originX) / scale);
			const int y0 = (int)((r.y0 - m.originY) / scale), y1 = (int)((r.y1 - m.originY) / scale);
			fill(x0, y0, x1 + 1, y0 + 1, r.color); fill(x0, y1, x1 + 1, y1 + 1, r.color);
			fill(x0, y0, x0 + 1, y1 + 1, r.color); fill(x1, y0, x1 + 1, y1 + 1, r.color);
		}
		for (const DebugCircle& c : circles)
		{
			const float cx = (c.x - m.originX) / scale, cy = (c.y - m.originY) / scale, rr = c.r / scale;
			const int steps = (std::max)(48, (int)(rr * 8.f));
			for (int i = 0; i < steps; ++i)
			{
				const float a = 6.2831853f * (float)i / (float)steps;
				const int px = (int)std::lround(cx + rr * std::cos(a)), py = (int)std::lround(cy + rr * std::sin(a));
				fill(px, py, px + 2, py + 2, c.color);
			}
			const Rgba cross{ 255, 0, 255, 255 }; // hotspot
			fill((int)cx - 4, (int)cy, (int)cx + 5, (int)cy + 1, cross); fill((int)cx, (int)cy - 4, (int)cx + 1, (int)cy + 5, cross);
		}
		return img;
	}

	// ---- Debug drawing on screen --------------------------------------------------------------------------------
	// The same picture as the debug images, as filled rectangles in frame coordinates, for the part of the frame in
	// view. Neighbouring cells of the same colour in a row become one rectangle, so a screen takes a few hundred.
	struct DebugFill { int x0, y0, x1, y1; Rgba color; };

	// Alpha in steps of 32, so neighbouring cells merge and only a few colours are ever needed.
	inline std::uint8_t DebugAlpha(float a) { int v = (int)(a + 16.f) / 32 * 32; return (std::uint8_t)(std::min)(255, (std::max)(32, v)); }
	inline bool SameRgba(const Rgba& a, const Rgba& b) { return a.r == b.r && a.g == b.g && a.b == b.b && a.a == b.a; }

	// map: obstacles (red), areas to avoid (blue) and cell lines. radius > 0: what objects of that size see on top of
	// the map: cells they cannot enter (orange) and the zone near walls that costs extra (yellow).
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
					else
					{
						const float area = m.AreaExtraFor(idx);
						if (area > 0.01f) c = Rgba{ 40, 90, 255, DebugAlpha(160.f * (std::min)(1.f, area / Map::AvoidCost)) }; // area to avoid
					}
				}
				else if (radius > 0.f && !m.obstacle[idx])
				{
					if (m.BlockedFor(idx, radius)) c = Rgba{ 255, 140, 0, 128 };                        // too close to a wall for this size
					else
					{
						const float wall = m.WallExtraFor(idx, radius);
						if (wall > 0.01f) c = Rgba{ 255, 215, 0, DebugAlpha(128.f * (std::min)(1.f, wall / Map::WallCost)) }; // costs extra near walls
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
