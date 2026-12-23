// Tries to break the pathfinding core with odd input: values that are not numbers, huge or negative sizes,
// maps that are completely blocked, targets outside the map, builds spread over frames while the map changes,
// crowds stacked on one spot. Every case must finish quickly and give a sensible (or empty) answer, never crash.
#include "../src/FlowField.hpp"
#include <cstdio>
#include <chrono>
#include <limits>
using namespace FlowPath;

static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); ++fails; } else printf("ok:   %s\n", msg); } while (0)

static const float NaN = std::numeric_limits<float>::quiet_NaN();

static bool Finite(const Sample& s) { return std::isfinite(s.vec.x) && std::isfinite(s.vec.y) && (std::isfinite(s.distance) || s.distance == Inf); }
static double Ms(std::chrono::steady_clock::time_point t0) { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); }

// Everybody touching the clump round the ones in `core`, however little of the room it fills.
static std::vector<char> Clump(const Crowd& c, const std::vector<char>& core)
{
	return c.ReachedByPackedClump(core, std::vector<float>(c.agents.size(), 0.f), [](float) { return 0.f; });
}

int main()
{
	// ---- Values that are not numbers, or far outside the map ------------------------------------------------
	{
		System s; s.ResizeMap(40, 30, 16.f, 0.f, 0.f);
		const float odd[] = { NaN, Inf, -Inf, 1e30f, -1e30f, 3e9f, -3e9f };
		bool allFinite = true, nanEmpty = true;
		for (float v : odd)
		{
			const Sample a = s.Query(v, 100.f, 300.f, 200.f, 8.f);
			const Sample b = s.Query(100.f, 100.f, v, v, 8.f);
			const Sample c = s.Query(100.f, 100.f, 300.f, 200.f, v);
			allFinite = allFinite && Finite(a) && Finite(b) && Finite(c);
			const float d = FormatDirection(a, 8);
			allFinite = allFinite && std::isfinite(d);
			if (std::isnan(v)) nanEmpty = nanEmpty && !a.reachable && !b.reachable;
		}
		CHECK(allFinite, "positions/sizes that are not numbers or are enormous give finite answers");
		CHECK(nanEmpty, "a position that is not a number gives no path (instead of a made-up one)");
		const CellRect r = s.map.RectToCells(-1e30f, -1e30f, 1e30f, 1e30f);
		CHECK(r.Valid() && r.cx0 == 0 && r.cy0 == 0 && r.cx1 == 39 && r.cy1 == 29, "an enormous rectangle covers the whole map");
		const CellRect n = s.map.RectToCells(NaN, 0.f, 100.f, 100.f);
		CHECK(!n.Valid(), "a rectangle that is not a number covers no cells");
	}

	// ---- Tiny and degenerate maps --------------------------------------------------------------------------------
	{
		System s; s.ResizeMap(1, 1, 16.f, 0.f, 0.f);
		const Sample a = s.Query(8.f, 8.f, 8.f, 8.f, 0.f);
		CHECK(a.reachable && a.atTarget, "a 1 x 1 map works");
		s.ResizeMap(0, -5, 0.f, 0.f, 0.f);
		CHECK(s.map.width == 1 && s.map.height == 1 && s.map.cellSize > 0.f, "a map of zero or negative size is raised to 1 x 1");
		s.ResizeMap(10, 10, NaN, NaN, NaN);
		const Sample b = s.Query(20.f, 20.f, 100.f, 100.f, 4.f);
		CHECK(Finite(b) && s.map.cellSize > 0.f && std::isfinite(s.map.originX), "a cell size or origin that is not a number is replaced");
	}

	// ---- A huge frame with tiny cells: the cells are made bigger, the map still covers the whole frame ----------
	{
		System s;
		s.ResizeMap(20000, 15000, 2.f, 0.f, 0.f); // a 40000 x 30000 px frame in 2 px cells: 300 million cells asked for
		const Map& m = s.map;
		printf("      40000 x 30000 px in 2 px cells: cells raised to %.0f px, %d x %d cells\n", m.cellSize, m.width, m.height);
		CHECK(m.requestedCellSize == 2.f && m.cellSize > 2.f && m.cellSize == std::floor(m.cellSize), "the cell size is raised to a whole number of pixels");
		CHECK(m.CellCount() <= Map::MaxCells, "the raised map stays within the cell limit");
		CHECK(m.width * m.cellSize >= 40000.f && m.height * m.cellSize >= 30000.f, "the raised map still covers the whole frame");
		CHECK((m.width - 1) * m.cellSize < 40000.f && (m.height - 1) * m.cellSize < 30000.f, "and not much more");
		System smaller; smaller.ResizeMap(20000, 15000, m.cellSize - 1.f, 0.f, 0.f);
		CHECK(smaller.map.cellSize > m.cellSize - 1.f, "the raised cell size is the smallest that fits");
		const Sample a = s.Query(100.f, 100.f, 39000.f, 29000.f, 8.f);
		CHECK(a.reachable && Finite(a), "the raised map gives directions across the frame");
		System ok; ok.ResizeMap(1000, 1000, 2.f, 0.f, 0.f);
		CHECK(ok.map.cellSize == 2.f && ok.map.width == 1000, "a map within the limit keeps the cell size asked for");
		System tall; tall.ResizeMap(1, 200000, 1.f, 0.f, 0.f); // too long a side, though few cells
		CHECK(tall.map.height <= Map::MaxSide && tall.map.height * tall.map.cellSize >= 200000.f, "a side too long for the map gets bigger cells too");
	}

	// ---- Another cell size for the same map ("Set pathfinding resolution"): same area, terrain kept ---------------
	{
		System s; s.ResizeMap(50, 40, 16.f, 32.f, -16.f); // 800 x 640 px from (32, -16)
		TerrainArea mud; mud.x0 = 100.f; mud.y0 = 100.f; mud.x1 = 300.f; mud.y1 = 200.f; mud.multiplier = 3.f; mud.type = s.map.TerrainType("mud");
		s.map.SetTerrain(7, mud);
		s.map.AddObjectCells(s.map.RectToCells(400.f, 0.f, 420.f, 500.f), +1);
		s.Query(50.f, 50.f, 700.f, 500.f, 8.f);
		s.SetCellSize(10.f);
		const Map& m = s.map;
		CHECK(m.cellSize == 10.f && m.width == 80 && m.height == 64 && m.originX == 32.f && m.originY == -16.f, "a new cell size keeps the map's area and corner");
		CHECK(s.fields.empty() && m.ObstacleCount() == 0, "the paths are worked out again, and obstacles are left to be added again");
		s.map.Refresh(); // (terrain is laid onto the cells at the next refresh, as after any change)
		const int at = m.Index(m.CellX(200.f), m.CellY(150.f));
		CHECK(m.terrain.size() == 1 && m.TerrainCostFor(at) == 3.f && m.TerrainName(m.TerrainTypeFor(at)) == "mud", "terrain is kept at a new cell size");
		const Sample a = s.Query(50.f, 50.f, 700.f, 500.f, 8.f);
		CHECK(a.reachable && Finite(a), "paths work at the new cell size");
		s.SetCellSize(3.f); s.SetCellSize(NaN); s.SetCellSize(-5.f);
		CHECK(m.cellSize > 0.f && m.width * m.cellSize >= 800.f && m.height * m.cellSize >= 640.f, "odd cell sizes still cover the same area");
		System huge; huge.ResizeMap(1000, 1000, 16.f, 0.f, 0.f);
		huge.SetCellSize(1.f);
		CHECK(huge.map.requestedCellSize == 1.f && huge.map.cellSize > 1.f && huge.map.CellCount() <= Map::MaxCells, "a cell size too small for the map is raised");
	}

	// ---- Terrain areas added at a new position every frame: at most 1000, the oldest is replaced -------------------
	{
		System s; s.ResizeMap(100, 100, 16.f, 0.f, 0.f);
		const auto at = [](float x) { TerrainArea a; a.x0 = x; a.y0 = 0.f; a.x1 = x + 8.f; a.y1 = 8.f; a.multiplier = 2.f; return a; };
		for (int i = 0; i < 5000; ++i) s.map.AddTerrainArea(at((float)(i % 1600)));
		CHECK(s.map.PositionAreaCount() == Map::MaxPositionAreas, "terrain areas added at new positions stop at the limit");
		bool newest = false, oldest = false;
		for (const auto& kv : s.map.terrain) { newest |= kv.second.first.x0 == (float)(4999 % 1600); oldest |= kv.second.first.x0 == (float)(3999 % 1600); }
		CHECK(newest && !oldest, "past the limit, the newest areas are kept and the oldest replaced");
	}

	// ---- A completely blocked map, or a mover too big for anything --------------------------------------------
	{
		System s; s.ResizeMap(400, 300, 4.f, 0.f, 0.f);
		s.map.AddObjectCells(s.map.RectToCells(0, 0, 1600, 1200), +1);
		s.map.Refresh();
		auto t0 = std::chrono::steady_clock::now();
		const Sample a = s.Query(10.f, 10.f, 800.f, 600.f, 4.f);
		const double ms = Ms(t0);
		printf("      fully blocked 400 x 300 map: %.1f ms\n", ms);
		CHECK(!a.reachable && !a.Clear(), "nothing is reachable on a fully blocked map");
		CHECK(ms < 50.0, "searching a fully blocked map for a free cell stays fast");

		System big; big.ResizeMap(400, 300, 4.f, 0.f, 0.f);
		big.map.AddObjectCells(big.map.RectToCells(0, 0, 1600, 4), +1); // a single wall row: everything is close to a wall for a huge mover
		big.map.Refresh();
		t0 = std::chrono::steady_clock::now();
		const Sample b = big.Query(10.f, 600.f, 800.f, 600.f, 5000.f);
		printf("      mover bigger than the map: %.1f ms\n", Ms(t0));
		CHECK(Finite(b) && !b.Clear(), "a mover bigger than the map gets no clear path, and no crash");
		CHECK(Ms(t0) < 50.0, "...and it stays fast");
	}

	// ---- Building over several frames while the map keeps changing --------------------------------------------
	{
		System s; s.ResizeMap(120, 90, 8.f, 0.f, 0.f);
		s.cellsPerFrame = 50;
		bool ok = true;
		for (int frame = 0; frame < 400; ++frame)
		{
			// a wall that appears and disappears, and targets that move every frame
			s.map.AddObjectCells(s.map.RectToCells(400, 0, 416, 600), (frame % 7 < 3) ? +1 : -1);
			const float tx = 100.f + (frame % 50) * 8.f, ty = 300.f + (frame % 13) * 8.f;
			for (int k = 0; k < 5; ++k)
			{
				const Sample q = s.Query(800.f + k * 10.f, 100.f, tx, ty, (float)(k * 6));
				ok = ok && Finite(q);
			}
			s.Update();
		}
		CHECK(ok, "builds spread over frames survive a map that changes every frame");
		CHECK(s.fields.size() <= s.FieldLimit(), "the number of remembered destinations stays within its limit");
		s.cellsPerFrame = 0;
		s.map.ClearObstacles(); s.map.Refresh();
		const Sample q = s.Query(800.f, 100.f, 100.f, 300.f, 0.f);
		CHECK(q.Clear(), "after switching back to no limit, paths are complete again");
	}

	// ---- Changing the map without changing it must not throw away the remembered paths -----------------------
	{
		System s; s.ResizeMap(60, 40, 16.f, 0.f, 0.f);
		s.map.AddObjectCells(s.map.RectToCells(300, 0, 316, 500), +1);
		s.map.Refresh();
		s.Query(50.f, 50.f, 900.f, 300.f, 8.f);
		const std::uint32_t v = s.map.version;
		// an object re-added where it already was, and terrain set to what it already is
		const CellRect r = s.map.RectToCells(300, 0, 316, 500);
		s.map.AddObjectCells(r, -1); s.map.AddObjectCells(r, +1);
		TerrainArea z; z.x0 = 100; z.y0 = 100; z.x1 = 140; z.y1 = 140; z.multiplier = 3.f; z.type = 1;
		s.map.SetTerrain(7, z); s.map.Refresh();
		const std::uint32_t v2 = s.map.version;
		s.map.SetTerrain(7, z); s.map.AddTerrainArea(z); s.map.AddTerrainArea(z); s.map.Refresh();
		const std::uint32_t v3 = s.map.version;
		s.map.AddTerrainArea(z); s.map.Refresh();
		CHECK(s.map.version == v2 && v2 == v + 1, "re-adding the same obstacle or terrain does not count as a change");
		CHECK(s.map.version == v3 && s.map.terrain.size() == 2, "the same area added by position again, every frame, stays one area");
		s.map.ClearBackdrops(s.map.RectToCells(0, 0, 960, 640)); s.map.Refresh();
		CHECK(s.map.version == v2, "forgetting backdrops that were never there does not count as a change");
	}

	// ---- Many destinations: only the ones still asked for are recalculated after a change ---------------------
	{
		System s; s.ResizeMap(200, 150, 8.f, 0.f, 0.f);
		for (int t = 0; t < 40; ++t) s.Query(10.f, 10.f, 50.f + t * 30.f, 600.f, 8.f);
		s.Update();
		int built = 0;
		for (auto& kv : s.fields) built += kv.second.builtMapVersion == s.map.version ? 1 : 0;
		s.map.AddObjectCells(s.map.RectToCells(800, 0, 808, 1200), +1);
		auto t0 = std::chrono::steady_clock::now();
		s.Update();
		const double ms = Ms(t0);
		int rebuilt = 0;
		for (auto& kv : s.fields) rebuilt += kv.second.builtMapVersion == s.map.version ? 1 : 0;
		printf("      %d remembered destinations; after a change, %d rebuilt in the frame update (%.1f ms)\n", built, rebuilt, ms);
		CHECK(rebuilt == 0, "a change to the map does not rebuild every remembered destination at once");
		const Sample q = s.Query(10.f, 10.f, 50.f, 600.f, 8.f);
		CHECK(q.Clear(), "...a destination is rebuilt when it is asked for again");
	}

	// ---- Crowds --------------------------------------------------------------------------------------------------
	{
		Crowd c;
		for (int i = 0; i < 2000; ++i) { Agent a; a.id = i + 1; a.x = 100.f; a.y = 100.f; a.r = 10.f; c.Add(a); } // all on one spot
		Agent bad; bad.id = 99999; bad.x = NaN; c.Add(bad);
		Agent huge; huge.id = 99998; huge.x = 1e30f; huge.y = -1e30f; huge.r = 1e30f; c.Add(huge);
		c.Rebuild();
		auto t0 = std::chrono::steady_clock::now();
		bool ok = true;
		for (int i = 0; i < 50; ++i)
		{
			const Vec2 p = c.Separation(c.agents[i]);
			ok = ok && std::isfinite(p.x) && std::isfinite(p.y);
		}
		std::vector<char> core(c.agents.size(), 0); core[0] = 1;
		const std::vector<char> reached = Clump(c, core);
		printf("      2000 objects on one spot: %.1f ms\n", Ms(t0));
		CHECK(ok, "objects stacked on one spot get finite pushes");
		CHECK(c.Find(99999) == nullptr, "an object at a position that is not a number is left out of the crowd");
		CHECK(reached.size() == c.agents.size() && reached[1999], "the whole stack counts as one clump");
		c.Clear(); c.Rebuild();
		Agent lone; lone.id = 5; c.Add(lone); c.Rebuild();
		CHECK(c.Separation(c.agents[0]).x == 0.f, "a lone object is not pushed");
		CHECK(c.Find(6) == nullptr && c.Find(5) != nullptr, "objects are found by their Fixed value");
	}
	{
		// An object absurdly far outside the map, with destination precision on (close to the destination the
		// distance is then the straight one, and outside the map it counts from the edge it is led back in by), must
		// not make "has reached" slow or memory-hungry: its table of the room near the destination once grew with
		// that distance (up to 40 MB a call)
		System s; s.ResizeMap(60, 60, 16.f, 0.f, 0.f);
		s.precision = 4;
		const float tx = 480.f, ty = 940.f;
		for (int i = 0; i < 12; ++i) { Agent a; a.id = i + 1; a.x = 400.f + 12.f * (i % 4); a.y = 300.f + 12.f * (i / 4); a.r = 8.f; a.pathR = 6.f; s.crowd.Add(a); }
		Agent far; far.id = 100; far.x = 480.f; far.y = 5e8f; far.r = 8.f; far.pathR = 6.f; s.crowd.Add(far);
		s.crowd.Rebuild();
		s.CrowdReached(tx, ty, 999, 30.f); // (builds the path first)
		auto t0 = std::chrono::steady_clock::now();
		std::vector<char> reached;
		for (int i = 0; i < 50; ++i) { s.Update(); reached = s.CrowdReached(tx, ty, 999, 30.f); }
		const double ms = Ms(t0);
		printf("      \"has reached\" with one object far outside the map: %.2f ms per frame\n", ms / 50);
		CHECK(ms / 50 < 2.0 && reached.size() == 13 && !reached[12], "an object far outside the map keeps \"has reached\" fast (and it has not arrived)");
	}

	// ---- Debug drawing data with odd views ------------------------------------------------------------------------
	{
		System s; s.ResizeMap(50, 50, 16.f, 0.f, 0.f);
		s.map.AddObjectCells(s.map.RectToCells(0, 0, 800, 800), +1); s.map.Refresh();
		std::vector<DebugFill> out;
		CollectDebugCells(s.map, -1e30f, -1e30f, 1e30f, 1e30f, out);
		CollectDebugReach(s.map, 20.f, Rgba{ 1, 2, 3, 4 }, 0, -1e30f, -1e30f, 1e30f, 1e30f, out);
		CHECK(!out.empty() && out.size() < 200, "a view far larger than the map draws the map (merged rows)");
		out.clear();
		CollectDebugCells(s.map, NaN, NaN, NaN, NaN, out);
		CollectDebugReach(s.map, NaN, Rgba{ 1, 2, 3, 4 }, 0, 0.f, 0.f, 1.f, 1.f, out);
		CHECK(out.empty(), "a view that is not a number draws nothing");
		CollectDebugCircle(0.f, 0.f, NaN, Rgba{ 1, 2, 3, 4 }, out);
		CollectDebugCircle(NaN, 0.f, 10.f, Rgba{ 1, 2, 3, 4 }, out);
		CHECK(out.empty(), "a circle that is not a number draws nothing");
	}

	printf("\n%s (%d failed)\n", fails ? "SOME CHECKS FAILED" : "ALL CHECKS PASSED", fails);
	return fails ? 1 : 0;
}
