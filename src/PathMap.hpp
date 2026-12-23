#pragma once
// The map: the frame cut into square cells, which cells hold obstacles, and what terrain each cell is.
// Plain C++ without Fusion, so it can be tested on its own (see test/).
//
// Obstacles come from two sources that are combined:
//  - backdrops: read from Fusion's own obstacles (one flag per cell);
//  - objects added as obstacles: counted per cell, so removing one object only frees cells nothing else covers.
// From the obstacles the map keeps, once per change, the distance from each cell to the nearest obstacle, which
// tells for any object size whether it fits in a cell and whether it is uncomfortably close to a wall.
//
// Terrain makes cells cheaper or dearer to cross: a cost multiplier (1 = normal, 2 = twice as slow, 0.5 = twice as
// fast) and a name. Paths go round slow terrain when that is quicker and cross it when it is the only way, and take
// fast terrain when the detour pays. Where terrain areas overlap, the one added last wins.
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
#include <string>
#include <cctype>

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
	// Floor of a float as an int, for any float (not-a-number and huge values included). Every question uses it many
	// times, and std::floor is a slow call in the 32-bit programs Fusion makes.
	inline int FloorToInt(float v)
	{
		if (!(v > -MaxCoordinate)) return (int)-MaxCoordinate; // also not-a-number
		if (v > MaxCoordinate) return (int)MaxCoordinate;
		const int towardsZero = (int)v;
		return (float)towardsZero > v ? towardsZero - 1 : towardsZero;
	}

	// The length of (dx, dy). The same as std::hypot, which is a slow call in the 32-bit programs Fusion makes.
	inline float Length(float dx, float dy) { return (float)std::sqrt((double)dx * dx + (double)dy * dy); }

	// An inclusive range of cells.
	struct CellRect
	{
		int cx0 = 0, cy0 = 0, cx1 = -1, cy1 = -1;
		bool Valid() const { return cx1 >= cx0 && cy1 >= cy0; }
		long long Count() const { return Valid() ? (long long)(cx1 - cx0 + 1) * (cy1 - cy0 + 1) : 0; }
	};

	// A terrain area: the cells whose centres are inside the frame rectangle [x0,x1) x [y0,y1) (at least the cell its
	// middle is in) cost `multiplier` times as much to cross, and are terrain number `type` (see Map::TerrainType).
	struct TerrainArea
	{
		float x0 = 0.f, y0 = 0.f, x1 = 0.f, y1 = 0.f;
		float multiplier = 1.f;
		int type = 0;
		bool SameAs(const TerrainArea& o) const { return x0 == o.x0 && y0 == o.y0 && x1 == o.x1 && y1 == o.y1 && multiplier == o.multiplier && type == o.type; }
	};

	class Map
	{
	public:
		// Size limits: each side at most MaxSide cells, at most MaxCells cells in all. A map that would be bigger gets
		// bigger cells instead (see Resize), so it still covers the whole area. MaxCells keeps the memory in bounds: one
		// path holds 8 to 12 bytes per cell and its cell costs 4, a calculation about 20 more while it runs, and a
		// fleeing object needs two paths at once, so at this size a few paths still fit in the pathfinder's 64 MB
		// (System::memoryBudget).
		static constexpr int MaxSide = 65535;
		static constexpr long long MaxCells = 1LL << 20; // 1024 x 1024 cells
		static constexpr float MaxOrigin = 1.0e6f; // how far the map's corner may be from the frame's (pixels)
		static constexpr float WallCost = 6.f;  // extra cost multiplier at the edge of a mover's body near walls
		static constexpr float MinTerrain = 0.1f, MaxTerrain = 100.f; // the terrain multipliers allowed

		int width = 0, height = 0;
		float cellSize = 16.f;
		float requestedCellSize = 16.f;         // the cell size asked for (cellSize is bigger if the map would not fit)
		float originX = 0.f, originY = 0.f;     // frame position of the map's top-left corner
		std::vector<std::uint16_t> objectCount; // how many objects added as obstacles cover each cell
		std::vector<std::uint8_t> backdrop;     // cells holding a backdrop obstacle
		std::vector<std::uint8_t> obstacle;     // cells holding any obstacle (a backdrop or an object)
		std::vector<float> wallDistance;        // pixels from a cell's centre to the nearest obstacle (0 inside one, Inf if there are none)
		// Terrain areas, by key (an object's Fixed value, or the key of an area given by position; see IsPositionArea),
		// with the order they were added in (the last one added wins where they overlap)
		using TerrainKey = std::int64_t;
		std::unordered_map<TerrainKey, std::pair<TerrainArea, std::uint64_t>> terrain;
		std::vector<float> terrainCost;         // cost multiplier per cell (empty when there is no terrain)
		std::vector<std::uint16_t> terrainType; // terrain number per cell (0 = none; empty when there is no terrain)
		std::uint32_t version = 0;              // bumped whenever obstacles or terrain really change

		// Makes this a new, empty map of w x h cells of `cell` pixels. If that is more than MaxCells (or MaxSide) cells, the cells
		// are made bigger (the smallest whole number of pixels that fits) and fewer, so the map covers the same area:
		// cellSize then differs from `cell` (requestedCellSize keeps what was asked for).
		void Resize(int w, int h, float cell, float ox, float oy)
		{
			cellSize = (std::isfinite(cell) && cell >= 1.f) ? (std::min)(cell, 1.0e6f) : 16.f;
			requestedCellSize = cellSize;
			width = (std::min)((std::max)(w, 1), MaxSide);
			height = (std::min)((std::max)(h, 1), MaxSide);
			const double areaW = (double)(std::max)(w, 1) * cellSize, areaH = (double)(std::max)(h, 1) * cellSize;
			const auto fits = [&](double c) {
				const double cw = std::ceil(areaW / c - 1e-9), ch = std::ceil(areaH / c - 1e-9);
				return cw <= MaxSide && ch <= MaxSide && cw * ch <= (double)MaxCells;
			};
			if (!fits(cellSize))
			{
				double c = std::ceil((std::max)({ std::sqrt(areaW * areaH / (double)MaxCells), areaW / MaxSide, areaH / MaxSide, (double)cellSize }));
				while (!fits(c)) c += 1.0; // (a step or two at most)
				cellSize = (float)(std::min)(c, 1.0e6);
				width = (int)(std::min)(std::ceil(areaW / c - 1e-9), (double)MaxSide);
				height = (int)(std::min)(std::ceil(areaH / c - 1e-9), (double)MaxSide);
				width = (std::max)(width, 1); height = (std::max)(height, 1);
			}
			// The map's corner, within a million pixels of the frame's: floats are exact to a pixel only that far
			// (at a billion they are 64 px apart, and positions would land in the wrong cells)
			originX = (std::min)((std::max)(SafeCoordinate(ox), -MaxOrigin), MaxOrigin);
			originY = (std::min)((std::max)(SafeCoordinate(oy), -MaxOrigin), MaxOrigin);
			const std::size_t n = CellCount();
			const auto clearCells = [this](std::size_t count) {
				objectCount.assign(count, 0);
				backdrop.assign(count, 0);
				obstacle.assign(count, 0);
				wallDistance.assign(count, Inf);
			};
			try { clearCells(n); }
			catch (...)
			{
				// Out of memory: leave a map of one cell, which is safe to use, before passing the error on
				width = height = 1;
				clearCells(1);
				terrain.clear(); terrainCost.clear(); terrainType.clear();
				costCache.clear();
				obstaclesChanged = terrainChanged = false;
				obstacleCount = 0;
				++version;
				throw;
			}
			terrain.clear();
			terrainCost.clear();
			terrainType.clear();
			obstaclesChanged = terrainChanged = false;
			obstacleCount = 0;
			costCache.clear();
			++version;
		}

		// The same area at another cell size (the map's corner stays put; the far edges move out to the next whole
		// cell). Terrain is kept, as it is given in pixels; obstacles are not, the caller adds them again.
		void SetCellSize(float cell)
		{
			const double areaW = (double)width * cellSize, areaH = (double)height * cellSize;
			const float asked = (std::isfinite(cell) && cell >= 1.f) ? (std::min)(cell, 1.0e6f) : 16.f;
			// (cells too small for even MaxSide of them across are raised by Resize anyway; this keeps the counts in range)
			const double c = (std::max)({ (double)asked, std::ceil(areaW / MaxSide), std::ceil(areaH / MaxSide) });
			const auto keep = terrain;
			Resize((int)std::ceil(areaW / c - 1e-9), (int)std::ceil(areaH / c - 1e-9), (float)c, originX, originY);
			requestedCellSize = asked;
			terrain = keep;
			terrainChanged = !terrain.empty();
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
		// How many cells hold an obstacle (up to date after Refresh()).
		int ObstacleCount() const { return obstacleCount; }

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
		// The cells a terrain area covers, [cx0, cx1] x [cy0, cy1] inside the map: those whose centres are inside its
		// rectangle, or else the cell its middle is in. False if none (outside the map, empty or not a number).
		bool TerrainCells(const TerrainArea& z, int& cx0, int& cy0, int& cx1, int& cy1) const
		{
			if (!(z.x1 >= z.x0) || !(z.y1 >= z.y0) || width <= 0 || height <= 0) return false;
			// cell cx's centre is at originX + (cx + 0.5) * cellSize
			const float fx0 = (z.x0 - originX) / cellSize - 0.5f, fx1 = (z.x1 - originX) / cellSize - 0.5f;
			const float fy0 = (z.y0 - originY) / cellSize - 0.5f, fy1 = (z.y1 - originY) / cellSize - 0.5f;
			const float lo = -1.f, hiX = (float)width, hiY = (float)height; // (keeps huge numbers in range before the cast)
			cx0 = (std::max)(0, (int)std::ceil((std::min)((std::max)(fx0, lo), hiX)));
			cy0 = (std::max)(0, (int)std::ceil((std::min)((std::max)(fy0, lo), hiY)));
			cx1 = (std::min)(width - 1, (int)std::ceil((std::min)((std::max)(fx1, lo), hiX)) - 1);
			cy1 = (std::min)(height - 1, (int)std::ceil((std::min)((std::max)(fy1, lo), hiY)) - 1);
			if (cx0 <= cx1 && cy0 <= cy1) return true;
			// smaller than a cell, or between cell centres: the cell its middle is in
			cx0 = cx1 = CellX(0.5f * (z.x0 + z.x1)); cy0 = cy1 = CellY(0.5f * (z.y0 + z.y1));
			return InBounds(cx0, cy0);
		}
		// The terrain's cost multiplier (1 = no terrain) and number (0 = none) of a cell.
		float TerrainCostFor(int idx) const { return terrainCost.empty() ? 1.f : terrainCost[idx]; }
		int TerrainTypeFor(int idx) const { return terrainType.empty() ? 0 : terrainType[idx]; }
		// Cost of crossing a cell (1 = normal) for a mover of this radius: near walls, times the terrain's multiplier.
		float CostFor(int idx, float radius) const { return (1.f + WallExtraFor(idx, radius)) * TerrainCostFor(idx); }

		// Whether the cost table for this radius is already made (for the current map)
		bool HasCostMap(float radius) const { return costCacheVersion == version && costCache.count(std::lround(radius * 8.f)) != 0; }
		// Calls f with each table of cell costs kept for later use (see System::PathMemory in FlowField.hpp).
		template<class F> void ForEachCostTable(F f) const { for (const auto& kv : costCache) f(kv.second.get()); }
		// The cost of every cell for a mover of this radius (Inf = it cannot go there). Shared by all paths for that
		// size; made on first use after each change. A few are kept for sizes no path uses at the moment (up to 8, and
		// no more than about 16 MB of them); the rest are let go, so objects that change size all the time do not pile
		// them up (each is 4 bytes per cell).
		std::shared_ptr<const std::vector<float>> CostMap(float radius) const
		{
			if (costCacheVersion != version) { costCache.clear(); costCacheVersion = version; }
			const long key = std::lround(radius * 8.f);
			const auto it = costCache.find(key);
			if (it != costCache.end()) return it->second;
			const std::size_t keep = (std::max)((std::size_t)1, (std::min)((std::size_t)8, (std::size_t)(16u << 20) / (CellCount() * 4 + 1)));
			if (costCache.size() >= keep)
				for (auto c = costCache.begin(); c != costCache.end();)
					c = c->second.use_count() == 1 ? costCache.erase(c) : std::next(c); // (only the cache holds it)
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
		// The same for single cells (indices, see Index), such as the cells of an object's collision mask.
		void AddObjectCellList(const std::vector<int>& cells, int delta)
		{
			const int n = (int)CellCount();
			for (const int i : cells)
			{
				if (i < 0 || i >= n) continue;
				std::uint16_t& c = objectCount[(std::size_t)i];
				if (delta > 0) { if (c < 65535) ++c; }
				else if (c > 0) --c;
			}
			if (!cells.empty()) obstaclesChanged = true;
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

		// ---- Terrain ----
		// The number of a terrain name, made on first use (names are matched ignoring upper and lower case). 0 is "no
		// terrain"; any name, even an empty one, gets a number from 1 up.
		int TerrainType(const std::string& name)
		{
			const int found = FindTerrainType(name);
			if (found) return found;
			if (terrainNames.size() >= 65535) return (int)terrainNames.size(); // (more names than anyone uses: shares the last)
			terrainNames.push_back(name);
			return (int)terrainNames.size();
		}
		// The number of a terrain name, 0 if no terrain has been given that name.
		int FindTerrainType(const std::string& name) const
		{
			for (std::size_t i = 0; i < terrainNames.size(); ++i)
				if (SameName(terrainNames[i], name)) return (int)i + 1;
			return 0;
		}
		// The name of a terrain number ("" for 0, or a number never given out).
		const std::string& TerrainName(int type) const
		{
			static const std::string none;
			return type >= 1 && (std::size_t)type <= terrainNames.size() ? terrainNames[(std::size_t)type - 1] : none;
		}
		// Whether a terrain key is that of an area given by position. An object's key is its Fixed value, which can be any
		// int: Fusion's Fixed values become negative once a frame has created more than 32767 objects. The keys of
		// areas given by position are below all of those.
		static bool IsPositionArea(TerrainKey key) { return key < (TerrainKey)(std::numeric_limits<std::int32_t>::min)(); }
		// Adds terrain, or moves and changes the area with this key (it then counts as added last). The multiplier is
		// kept within MinTerrain..MaxTerrain (not a number: 1).
		void SetTerrain(TerrainKey key, TerrainArea a)
		{
			a.multiplier = std::isfinite(a.multiplier) ? (std::min)((std::max)(a.multiplier, MinTerrain), MaxTerrain) : (std::isnan(a.multiplier) ? 1.f : MaxTerrain);
			const auto it = terrain.find(key);
			if (it != terrain.end() && it->second.first.SameAs(a)) return; // unchanged
			terrain[key] = { a, ++terrainOrder };
			terrainChanged = true;
		}
		// Terrain given by position: adding the same rectangle again changes that area instead of adding another one
		// (so it can be done every frame). Returns its key.
		// At most MaxPositionAreas are kept: past that, a new rectangle takes the place of the one changed longest ago.
		static constexpr std::size_t MaxPositionAreas = 1000;
		TerrainKey AddTerrainArea(const TerrainArea& a)
		{
			std::size_t count = 0;
			TerrainKey oldestKey = 0;
			std::uint64_t oldest = ~0ull;
			for (const auto& kv : terrain)
			{
				if (!IsPositionArea(kv.first)) continue;
				if (kv.second.first.x0 == a.x0 && kv.second.first.y0 == a.y0 && kv.second.first.x1 == a.x1 && kv.second.first.y1 == a.y1)
				{
					SetTerrain(kv.first, a);
					return kv.first;
				}
				++count;
				if (kv.second.second < oldest) { oldest = kv.second.second; oldestKey = kv.first; }
			}
			if (count >= MaxPositionAreas)
			{
				SetTerrain(oldestKey, a);
				return oldestKey;
			}
			const TerrainKey key = nextAreaKey--;
			SetTerrain(key, a);
			return key;
		}
		std::size_t PositionAreaCount() const
		{
			std::size_t n = 0;
			for (const auto& kv : terrain) n += IsPositionArea(kv.first) ? 1 : 0;
			return n;
		}
		void RemoveTerrain(TerrainKey key) { if (terrain.erase(key)) terrainChanged = true; }
		void ClearTerrain() { if (!terrain.empty()) { terrain.clear(); terrainChanged = true; } }

		// Works out whatever changed. Cheap when nothing did.
		void Refresh()
		{
			if (!obstaclesChanged && !terrainChanged) return;
			bool changed = false;
			if (obstaclesChanged) { obstaclesChanged = false; changed |= RebuildObstacles(); }
			if (terrainChanged) { terrainChanged = false; changed |= RebuildTerrain(); }
			if (changed) ++version;
		}

	private:
		mutable std::unordered_map<long, std::shared_ptr<const std::vector<float>>> costCache; // radius * 8 -> cost map
		mutable std::uint32_t costCacheVersion = 0;
		bool obstaclesChanged = false, terrainChanged = false;
		int obstacleCount = 0;
		TerrainKey nextAreaKey = (TerrainKey)(std::numeric_limits<std::int32_t>::min)() - 1; // (see IsPositionArea)
		std::uint64_t terrainOrder = 0;
		std::vector<std::string> terrainNames; // terrain number n is terrainNames[n - 1]

		static bool SameName(const std::string& a, const std::string& b)
		{
			if (a.size() != b.size()) return false;
			for (std::size_t i = 0; i < a.size(); ++i)
			{
				const unsigned char x = (unsigned char)a[i], y = (unsigned char)b[i];
				if (x != y && !(x < 128 && y < 128 && std::tolower(x) == std::tolower(y))) return false;
			}
			return true;
		}

		// Combines both kinds of obstacles and, if that changed anything, the distance to the nearest obstacle.
		bool RebuildObstacles()
		{
			const std::size_t n = CellCount();
			bool changed = false;
			int count = 0;
			for (std::size_t i = 0; i < n; ++i)
			{
				const std::uint8_t o = (backdrop[i] || objectCount[i] > 0) ? 1 : 0;
				changed |= o != obstacle[i];
				obstacle[i] = o;
				count += o;
			}
			obstacleCount = count;
			if (!changed) return false;
			const bool any = count > 0;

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

		// Paints the terrain areas onto the cells, oldest first, so the last one added wins where they overlap.
		// Returns whether any cell changed.
		bool RebuildTerrain()
		{
			if (terrain.empty())
			{
				const bool changed = !terrainCost.empty();
				terrainCost.clear(); terrainType.clear();
				return changed;
			}
			std::vector<const std::pair<TerrainArea, std::uint64_t>*> order;
			order.reserve(terrain.size());
			for (const auto& kv : terrain) order.push_back(&kv.second);
			std::sort(order.begin(), order.end(), [](const auto* a, const auto* b) { return a->second < b->second; });
			std::vector<float> cost(CellCount(), 1.f);
			std::vector<std::uint16_t> type(CellCount(), 0);
			for (const auto* entry : order)
			{
				const TerrainArea& z = entry->first;
				if (!(z.x1 >= z.x0) || !(z.y1 >= z.y0)) continue; // empty, or not a number
				const auto paint = [&](int cx, int cy) { const int i = Index(cx, cy); cost[(std::size_t)i] = z.multiplier; type[(std::size_t)i] = (std::uint16_t)z.type; };
				// cells whose centres are inside: cell cx's centre is at originX + (cx + 0.5) * cellSize
				int cx0, cy0, cx1, cy1;
				if (TerrainCells(z, cx0, cy0, cx1, cy1))
					for (int cy = cy0; cy <= cy1; ++cy)
						for (int cx = cx0; cx <= cx1; ++cx) paint(cx, cy);
			}
			if (cost == terrainCost && type == terrainType) return false;
			terrainCost.swap(cost); terrainType.swap(type);
			return true;
		}
	};

	// Finds the cells of r that hold an obstacle, for an outside test that can say whether a rectangle (frame pixels)
	// touches one: Fusion's backdrops, for example. Each cell is tested as its square of pixels, less `inset` pixels on
	// every side. Big blocks of cells are tested first and only split up where they touch something, so open ground
	// costs a few tests instead of one per cell (and a map that is all walls about a third more). Calls mark(cx, cy)
	// for each cell whose own square touches an obstacle.
	template<class Touches, class Mark>
	inline void FindObstacleCells(const Map& m, CellRect r, int inset, Touches touches, Mark mark)
	{
		r = m.Clip(r);
		if (!r.Valid()) return;
		const int cell = (std::max)(1, (int)m.cellSize);
		inset = (std::min)((std::max)(inset, 0), (cell - 1) / 2);
		const int size = cell - 2 * inset;
		auto px = [&](int cx) { return (int)(m.originX + (float)cx * m.cellSize) + inset; };
		auto py = [&](int cy) { return (int)(m.originY + (float)cy * m.cellSize) + inset; };
		// The block's rectangle covers the squares of all its cells, so a block that touches nothing holds no obstacle
		auto block = [&](auto& self, int cx0, int cy0, int cx1, int cy1) -> void {
			const int x0 = px(cx0), y0 = py(cy0);
			if (!touches(x0, y0, px(cx1) + size - x0, py(cy1) + size - y0)) return;
			if (cx0 == cx1 && cy0 == cy1) { mark(cx0, cy0); return; }
			const int mx = cx0 + (cx1 - cx0) / 2, my = cy0 + (cy1 - cy0) / 2; // split in four (or two, if one cell wide)
			self(self, cx0, cy0, mx, my);
			if (mx < cx1) self(self, mx + 1, cy0, cx1, my);
			if (my < cy1) self(self, cx0, my + 1, mx, cy1);
			if (mx < cx1 && my < cy1) self(self, mx + 1, my + 1, cx1, cy1);
		};
		constexpr int Start = 16; // blocks of 16 x 16 cells to start with
		for (int cy = r.cy0; cy <= r.cy1; cy += Start)
			for (int cx = r.cx0; cx <= r.cx1; cx += Start)
				block(block, cx, cy, (std::min)(cx + Start - 1, r.cx1), (std::min)(cy + Start - 1, r.cy1));
	}

	// A usable cell near (cx, cy), searching square rings outwards up to `maxRing` cells away. Only the cells on each
	// ring are looked at, so even a search of the whole map costs no more than one look at each cell. By default the
	// first usable cell of the nearest ring that has one; with `closest`, the one nearest by straight distance between
	// cell centres (a cell at a ring's corner is farther than one in the middle of the next ring's side). Cells are
	// tried in the same order on every call, so the answer never flickers between equally near cells.
	template<class Usable>
	inline bool NearestCell(const Map& m, int& cx, int& cy, int maxRing, Usable usable, bool closest = false)
	{
		const int bx = (std::min)((std::max)(cx, 0), m.width - 1), by = (std::min)((std::max)(cy, 0), m.height - 1);
		long long best = -1; // squared distance (in cells) of the nearest usable cell found so far
		const auto consider = [&](int x, int y) {
			const long long dx = x - bx, dy = y - by, d = dx * dx + dy * dy;
			if ((best < 0 || (closest && d < best)) && usable(m.Index(x, y))) { best = d; cx = x; cy = y; }
		};
		for (int r = 0; r <= maxRing; ++r)
		{
			if (best >= 0 && (!closest || (long long)r * r >= best)) break; // (every cell of this ring is at least r away)
			if (bx - r < 0 && by - r < 0 && bx + r >= m.width && by + r >= m.height) break; // the ring is outside the map
			const int y0 = (std::max)(by - r, 0), y1 = (std::min)(by + r, m.height - 1);
			for (int y = y0; y <= y1; ++y)
			{
				const bool edgeRow = y == by - r || y == by + r;
				if (edgeRow)
				{
					const int x0 = (std::max)(bx - r, 0), x1 = (std::min)(bx + r, m.width - 1);
					for (int x = x0; x <= x1; ++x) consider(x, y);
				}
				else
				{
					if (bx - r >= 0) consider(bx - r, y);
					if (r > 0 && bx + r < m.width) consider(bx + r, y);
				}
			}
		}
		return best >= 0;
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
