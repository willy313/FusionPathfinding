#pragma once
// The map: the frame cut into square cells, and which cells hold obstacles or areas to avoid.
// Plain C++ without Fusion, so it can be tested on its own (see test/).
//
// Obstacles come from two sources that are combined:
//  - backdrops: read from Fusion's own obstacles (one flag per cell);
//  - objects added as obstacles: counted per cell, so removing one object only frees cells nothing else covers.
// From the obstacles the map keeps, once per change, the distance from each cell to the nearest obstacle, which
// tells for any object size whether it fits in a cell and whether it is uncomfortably close to a wall.
//
// Areas to avoid are soft obstacles: cells inside (or near) them cost extra to cross, so paths go around them when
// that is cheap and through them when it is the only way.
//
// Every real change bumps `version`; paths calculated for an older version are recalculated when next asked for.
// Changes that leave the map as it was (an object added again on the same spot, a refresh that finds the same
// backdrops) do not count, so they cost nothing.

#include <vector>
#include <memory>
#include <unordered_map>
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <algorithm>
#include <limits>

namespace FlowPath
{
	static constexpr float Inf = std::numeric_limits<float>::infinity();
	static constexpr float Sqrt2 = 1.41421356237f;
	// Positions are kept within +/- this many pixels, so they always convert to whole cell numbers safely.
	static constexpr float MaxCoordinate = 1.0e9f;

	struct Vec2 { float x = 0.f, y = 0.f; };

	// A number that is safe to use as a position: not-a-number becomes `fallback`, the rest is kept within
	// +/- MaxCoordinate.
	inline float SafeCoordinate(float v, float fallback = 0.f)
	{
		if (std::isnan(v)) return fallback;
		return (std::min)((std::max)(v, -MaxCoordinate), MaxCoordinate);
	}
	// Floor of a float as an int, for any float (not-a-number and huge values included).
	inline int FloorToInt(float v)
	{
		if (!(v > -MaxCoordinate)) return (int)-MaxCoordinate; // also not-a-number
		if (v > MaxCoordinate) return (int)MaxCoordinate;
		return (int)std::floor(v);
	}

	// An inclusive range of cells.
	struct CellRect
	{
		int cx0 = 0, cy0 = 0, cx1 = -1, cy1 = -1;
		bool Valid() const { return cx1 >= cx0 && cy1 >= cy0; }
		long long Count() const { return Valid() ? (long long)(cx1 - cx0 + 1) * (cy1 - cy0 + 1) : 0; }
	};

	// An area to avoid: paths prefer to stay `padding` pixels away from this rectangle (a point has x0 == x1, y0 == y1).
	struct AvoidArea
	{
		float x0 = 0.f, y0 = 0.f, x1 = 0.f, y1 = 0.f, padding = 0.f;
		bool operator==(const AvoidArea& o) const { return x0 == o.x0 && y0 == o.y0 && x1 == o.x1 && y1 == o.y1 && padding == o.padding; }
	};

	class Map
	{
	public:
		// Size limits: each side at most MaxSide cells, at most MaxCells cells in all (64 MB of path data per destination
		// at the most would already be far too slow).
		static constexpr int MaxSide = 65535;
		static constexpr long long MaxCells = 16LL << 20;
		static constexpr float WallCost = 6.f;  // extra cost multiplier at the edge of a mover's body near walls
		static constexpr float AvoidCost = 8.f; // extra cost multiplier in the middle of an area to avoid

		int width = 0, height = 0;
		float cellSize = 16.f;
		float originX = 0.f, originY = 0.f;     // frame position of the map's top-left corner
		std::vector<std::uint16_t> objectCount; // how many objects added as obstacles cover each cell
		std::vector<std::uint8_t> backdrop;     // cells holding a backdrop obstacle
		std::vector<std::uint8_t> obstacle;     // cells holding any obstacle (a backdrop or an object)
		std::vector<float> wallDistance;        // pixels from a cell's centre to the nearest obstacle (0 inside one, Inf if there are none)
		std::unordered_map<int, AvoidArea> areas; // areas to avoid, by key (an object's Fixed value, or a negative key for positions)
		std::vector<float> areaCost;            // extra cost per cell from the areas to avoid (empty when there are none)
		std::uint32_t version = 0;              // bumped whenever obstacles or areas to avoid really change

		// Resizes the map and removes everything on it. Sizes are kept within the limits above (see Resized()).
		void Resize(int w, int h, float cell, float ox, float oy)
		{
			cellSize = (std::isfinite(cell) && cell >= 1.f) ? (std::min)(cell, 1.0e6f) : 16.f;
			width = (std::min)((std::max)(w, 1), MaxSide);
			height = (std::min)((std::max)(h, 1), MaxSide);
			if ((long long)width * height > MaxCells) height = (int)(MaxCells / width);
			originX = SafeCoordinate(ox);
			originY = SafeCoordinate(oy);
			const std::size_t n = CellCount();
			objectCount.assign(n, 0);
			backdrop.assign(n, 0);
			obstacle.assign(n, 0);
			wallDistance.assign(n, Inf);
			areas.clear();
			areaCost.clear();
			obstaclesChanged = areasChanged = false;
			costCache.clear();
			++version;
		}

		std::size_t CellCount() const { return (std::size_t)width * (std::size_t)height; }
		bool InBounds(int cx, int cy) const { return cx >= 0 && cy >= 0 && cx < width && cy < height; }
		int Index(int cx, int cy) const { return cy * width + cx; }
		int CellX(float x) const { return FloorToInt((x - originX) / cellSize); }
		int CellY(float y) const { return FloorToInt((y - originY) / cellSize); }
		float CenterX(int cx) const { return originX + (cx + 0.5f) * cellSize; }
		float CenterY(int cy) const { return originY + (cy + 0.5f) * cellSize; }
		CellRect AllCells() const { CellRect r; r.cx0 = 0; r.cy0 = 0; r.cx1 = width - 1; r.cy1 = height - 1; return r; }
		// Cells outside the map count as obstacles.
		bool IsObstacle(int cx, int cy) const { return !InBounds(cx, cy) || obstacle[Index(cx, cy)] != 0; }

		// ---- What a mover of a given radius (pixels from its hotspot to its farthest edge) sees ----
		// Its body does not fit: the cell is an obstacle, or closer than the radius to one.
		bool BlockedFor(int idx, float radius) const { return obstacle[idx] != 0 || (radius > 0.f && wallDistance[idx] < radius); }
		bool IsBlockedFor(int cx, int cy, float radius) const { return !InBounds(cx, cy) || BlockedFor(Index(cx, cy), radius); }
		// Extra cost for being close to a wall: from WallCost at the edge of the body down to 0 at twice the radius.
		float WallExtraFor(int idx, float radius) const
		{
			if (radius <= 0.f) return 0.f;
			const float e = wallDistance[idx];
			if (e >= 2.f * radius || e < radius) return 0.f;
			const float t = 1.f - (e - radius) / radius;
			return WallCost * t * t;
		}
		// Extra cost from the areas to avoid.
		float AreaExtraFor(int idx) const { return areaCost.empty() ? 0.f : areaCost[idx]; }
		// Cost of crossing a cell (1 = normal) for a mover of this radius: near walls plus areas to avoid.
		float CostFor(int idx, float radius) const { return 1.f + WallExtraFor(idx, radius) + AreaExtraFor(idx); }

		// The cost of every cell for a mover of this radius (Inf = it cannot go there). Shared by all paths for that
		// size; made on first use after each change.
		std::shared_ptr<const std::vector<float>> CostMap(float radius) const
		{
			if (costCacheVersion != version) { costCache.clear(); costCacheVersion = version; }
			const long key = std::lround(radius * 8.f);
			const auto it = costCache.find(key);
			if (it != costCache.end()) return it->second;
			const std::size_t n = CellCount();
			auto costs = std::make_shared<std::vector<float>>(n);
			for (std::size_t i = 0; i < n; ++i) (*costs)[i] = BlockedFor((int)i, radius) ? Inf : CostFor((int)i, radius);
			costCache[key] = costs;
			return costs;
		}

		// The cells a frame rectangle [x0,x1) x [y0,y1) overlaps, cut to the map (invalid if none, or not a number).
		CellRect RectToCells(float x0, float y0, float x1, float y1) const
		{
			CellRect r;
			if (std::isnan(x0) || std::isnan(y0) || std::isnan(x1) || std::isnan(y1) || x1 <= x0 || y1 <= y0) return r;
			r.cx0 = (std::max)(CellX(x0), 0); r.cy0 = (std::max)(CellY(y0), 0);
			// a hair less, so a rectangle ending exactly on a cell edge doesn't spill into the next cell
			r.cx1 = (std::min)(CellX(x1 - 0.001f), width - 1); r.cy1 = (std::min)(CellY(y1 - 0.001f), height - 1);
			return r;
		}
		CellRect Clip(CellRect r) const
		{
			r.cx0 = (std::max)(r.cx0, 0); r.cy0 = (std::max)(r.cy0, 0);
			r.cx1 = (std::min)(r.cx1, width - 1); r.cy1 = (std::min)(r.cy1, height - 1);
			return r;
		}

		// ---- Changing obstacles (call Refresh() afterwards, or let the next question do it) ----
		// Adds (delta = +1) or removes (delta = -1) one object covering these cells.
		void AddObjectCells(CellRect r, int delta)
		{
			r = Clip(r);
			if (!r.Valid()) return;
			for (int cy = r.cy0; cy <= r.cy1; ++cy)
				for (int cx = r.cx0; cx <= r.cx1; ++cx)
				{
					std::uint16_t& c = objectCount[Index(cx, cy)];
					if (delta > 0) { if (c < 65535) ++c; }
					else if (c > 0) --c;
				}
			obstaclesChanged = true;
		}
		void MarkBackdrop(int cx, int cy)
		{
			if (!InBounds(cx, cy)) return;
			std::uint8_t& c = backdrop[Index(cx, cy)];
			if (!c) { c = 1; obstaclesChanged = true; }
		}
		// Forgets the backdrop obstacles in these cells (objects added as obstacles stay), ready to read them again.
		void ClearBackdrops(CellRect r)
		{
			r = Clip(r);
			if (!r.Valid()) return;
			for (int cy = r.cy0; cy <= r.cy1; ++cy)
				for (int cx = r.cx0; cx <= r.cx1; ++cx)
				{
					std::uint8_t& c = backdrop[Index(cx, cy)];
					if (c) { c = 0; obstaclesChanged = true; }
				}
		}
		void ClearObstacles()
		{
			std::fill(objectCount.begin(), objectCount.end(), (std::uint16_t)0);
			std::fill(backdrop.begin(), backdrop.end(), (std::uint8_t)0);
			obstaclesChanged = true;
		}

		// ---- Areas to avoid. Setting the same key again moves the area ----
		void SetArea(int key, const AvoidArea& a)
		{
			const auto it = areas.find(key);
			if (it != areas.end() && it->second == a) return; // unchanged
			areas[key] = a;
			areasChanged = true;
		}
		void RemoveArea(int key) { if (areas.erase(key)) areasChanged = true; }
		int AddPointArea(float x, float y, float padding)
		{
			const int key = nextPointKey--;
			AvoidArea a; a.x0 = a.x1 = x; a.y0 = a.y1 = y; a.padding = padding;
			SetArea(key, a);
			return key;
		}
		void ClearAreas() { if (!areas.empty()) { areas.clear(); areasChanged = true; } }

		// Works out whatever changed. Cheap when nothing did.
		void Refresh()
		{
			if (!obstaclesChanged && !areasChanged) return;
			bool changed = false;
			if (obstaclesChanged) { obstaclesChanged = false; changed |= RebuildObstacles(); }
			if (areasChanged) { areasChanged = false; changed |= RebuildAreaCost(); }
			if (changed) ++version;
		}

	private:
		mutable std::unordered_map<long, std::shared_ptr<const std::vector<float>>> costCache; // radius * 8 -> cost map
		mutable std::uint32_t costCacheVersion = 0;
		bool obstaclesChanged = false, areasChanged = false;
		int nextPointKey = -1000;

		// Combines both kinds of obstacles and, if that changed anything, the distance to the nearest obstacle.
		bool RebuildObstacles()
		{
			const std::size_t n = CellCount();
			bool changed = false, any = false;
			for (std::size_t i = 0; i < n; ++i)
			{
				const std::uint8_t o = (backdrop[i] || objectCount[i] > 0) ? 1 : 0;
				changed |= o != obstacle[i];
				obstacle[i] = o;
				any |= o != 0;
			}
			if (!changed) return false;

			// Two-pass chamfer distance transform (in cells, centre to centre).
			std::vector<float> d(n, Inf);
			if (any)
			{
				for (std::size_t i = 0; i < n; ++i) if (obstacle[i]) d[i] = 0.f;
				auto relax = [&](int x, int y, int nx, int ny, float w) {
					if (!InBounds(nx, ny)) return;
					const float v = d[Index(nx, ny)] + w;
					float& c = d[Index(x, y)];
					if (v < c) c = v;
				};
				for (int y = 0; y < height; ++y)
					for (int x = 0; x < width; ++x)
					{
						relax(x, y, x - 1, y, 1.f); relax(x, y, x, y - 1, 1.f);
						relax(x, y, x - 1, y - 1, Sqrt2); relax(x, y, x + 1, y - 1, Sqrt2);
					}
				for (int y = height - 1; y >= 0; --y)
					for (int x = width - 1; x >= 0; --x)
					{
						relax(x, y, x + 1, y, 1.f); relax(x, y, x, y + 1, 1.f);
						relax(x, y, x + 1, y + 1, Sqrt2); relax(x, y, x - 1, y + 1, Sqrt2);
					}
			}
			// cells -> pixels, measured from the edge of the obstacle cell rather than its centre
			for (std::size_t i = 0; i < n; ++i)
				wallDistance[i] = (d[i] == Inf) ? Inf : (d[i] == 0.f ? 0.f : (std::max)(0.f, d[i] - 0.5f) * cellSize);
			return true;
		}

		// Extra cost around each area to avoid: full strength inside, fading to nothing `padding` pixels away.
		// Returns whether the costs changed.
		bool RebuildAreaCost()
		{
			if (areas.empty())
			{
				const bool changed = !areaCost.empty();
				areaCost.clear();
				return changed;
			}
			std::vector<float> cost(CellCount(), 0.f);
			for (const auto& kv : areas)
			{
				const AvoidArea& z = kv.second;
				const float p = (std::max)(z.padding, 0.5f * cellSize); // at least the cell the area sits in
				const CellRect r = RectToCells(z.x0 - p, z.y0 - p, z.x1 + p, z.y1 + p);
				if (!r.Valid()) continue;
				for (int cy = r.cy0; cy <= r.cy1; ++cy)
					for (int cx = r.cx0; cx <= r.cx1; ++cx)
					{
						const float px = CenterX(cx), py = CenterY(cy);
						const float dx = (std::max)((std::max)(z.x0 - px, px - z.x1), 0.f);
						const float dy = (std::max)((std::max)(z.y0 - py, py - z.y1), 0.f);
						const float dd = std::sqrt(dx * dx + dy * dy);
						if (dd >= p) continue;
						float& c = cost[Index(cx, cy)];
						c = (std::min)(c + AvoidCost * (1.f - dd / p), 2.f * AvoidCost);
					}
			}
			if (cost == areaCost) return false;
			areaCost.swap(cost);
			return true;
		}
	};

	// The usable cell nearest to (cx, cy), searching square rings outwards up to `maxRing` cells away. Only the cells
	// on each ring are looked at, so even a search of the whole map costs no more than one look at each cell.
	// Cells are tried in the same order on every call, so the answer never flickers between equally near cells.
	template<class Usable>
	inline bool NearestCell(const Map& m, int& cx, int& cy, int maxRing, Usable usable)
	{
		const int bx = (std::min)((std::max)(cx, 0), m.width - 1), by = (std::min)((std::max)(cy, 0), m.height - 1);
		for (int r = 0; r <= maxRing; ++r)
		{
			if (bx - r < 0 && by - r < 0 && bx + r >= m.width && by + r >= m.height) break; // the ring is outside the map
			const int y0 = (std::max)(by - r, 0), y1 = (std::min)(by + r, m.height - 1);
			for (int y = y0; y <= y1; ++y)
			{
				const bool edgeRow = y == by - r || y == by + r;
				if (edgeRow)
				{
					const int x0 = (std::max)(bx - r, 0), x1 = (std::min)(bx + r, m.width - 1);
					for (int x = x0; x <= x1; ++x)
						if (usable(m.Index(x, y))) { cx = x; cy = y; return true; }
				}
				else
				{
					if (bx - r >= 0 && usable(m.Index(bx - r, y))) { cx = bx - r; cy = y; return true; }
					if (r > 0 && bx + r < m.width && usable(m.Index(bx + r, y))) { cx = bx + r; cy = y; return true; }
				}
			}
		}
		return false;
	}

	// Whether a straight line from (x0, y0) to (x1, y1) (frame pixels) crosses no blocked cell. `blocked` says, for a
	// cell index, whether it blocks the line. The cells are walked one by one along the line, so the cost is the
	// line's length in cells. A line that starts or ends outside the map is not clear. Where the line passes exactly
	// through the corner of four cells, it is blocked only if the two cells it slips between are both blocked (the
	// same rule as for paths: no squeezing between diagonally touching obstacles).
	template<class Blocked>
	inline bool LineIsClear(const Map& m, float x0, float y0, float x1, float y1, Blocked blocked)
	{
		if (!std::isfinite(x0) || !std::isfinite(y0) || !std::isfinite(x1) || !std::isfinite(y1)) return false;
		// positions in cell units
		const float gx0 = (x0 - m.originX) / m.cellSize, gy0 = (y0 - m.originY) / m.cellSize;
		const float gx1 = (x1 - m.originX) / m.cellSize, gy1 = (y1 - m.originY) / m.cellSize;
		int cx = FloorToInt(gx0), cy = FloorToInt(gy0);
		const int ex = FloorToInt(gx1), ey = FloorToInt(gy1);
		if (!m.InBounds(cx, cy) || !m.InBounds(ex, ey) || blocked(m.Index(cx, cy))) return false;

		const float dx = gx1 - gx0, dy = gy1 - gy0;
		const int sx = dx > 0.f ? 1 : -1, sy = dy > 0.f ? 1 : -1;
		// How far along the line (0..1) one cell is crossed, and where the next cell edge is crossed, on each axis
		const float stepX = dx != 0.f ? std::fabs(1.f / dx) : Inf, stepY = dy != 0.f ? std::fabs(1.f / dy) : Inf;
		float nextX = dx > 0.f ? (cx + 1 - gx0) * stepX : (dx < 0.f ? (gx0 - cx) * stepX : Inf);
		float nextY = dy > 0.f ? (cy + 1 - gy0) * stepY : (dy < 0.f ? (gy0 - cy) * stepY : Inf);
		for (int left = std::abs(ex - cx) + std::abs(ey - cy); left > 0 && (cx != ex || cy != ey);)
		{
			if (cx != ex && cy != ey && std::fabs(nextX - nextY) < 1e-5f)
			{
				// through a corner: diagonally into the next cell
				if (blocked(m.Index(cx + sx, cy)) && blocked(m.Index(cx, cy + sy))) return false;
				cx += sx; cy += sy; nextX += stepX; nextY += stepY; left -= 2;
			}
			else if (cy == ey || (cx != ex && nextX < nextY)) { cx += sx; nextX += stepX; --left; }
			else { cy += sy; nextY += stepY; --left; }
			if (!m.InBounds(cx, cy) || blocked(m.Index(cx, cy))) return false;
		}
		return true;
	}

	// Whether nothing on the map stands between two positions: no obstacle cell on the straight line.
	inline bool LineOfSight(const Map& m, float x0, float y0, float x1, float y1)
	{
		return LineIsClear(m, x0, y0, x1, y1, [&m](int i) { return m.obstacle[i] != 0; });
	}
}
