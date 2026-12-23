// Random testing: thousands of frames of random actions and questions, in random order, with random and hostile
// values (not a number, infinite, enormous, negative, outside the map), the way a game might misuse the extension.
// Run under the address and undefined-behaviour sanitizers in CI. Every answer must be finite and in range, no frame
// may take long, and the memory the core keeps must stay bounded however long it runs.
//
//   g++ -std=c++17 -O1 -fsanitize=address,undefined test/test_fuzz.cpp && ./a.out [first seed] [frames] [games]
#include "../src/FlowField.hpp"
#include "../src/MaskObstacle.hpp"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <random>
using namespace FlowPath;

static int fails = 0;
static void Fail(const char* what, unsigned seed, int frame)
{
	if (++fails <= 20) printf("FAIL: %s (seed %u, frame %d)\n", what, seed, frame);
}

struct Rng
{
	std::mt19937 g;
	explicit Rng(unsigned seed) : g(seed) {}
	int Int(int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(g); }
	float Real(float lo, float hi) { return std::uniform_real_distribution<float>(lo, hi)(g); }
	bool Chance(int percent) { return Int(0, 99) < percent; }
	// Mostly an ordinary value in [lo, hi], sometimes one a game should never give
	float Odd(float lo, float hi)
	{
		if (!Chance(8)) return Real(lo, hi);
		static const float odd[] = { std::numeric_limits<float>::quiet_NaN(), Inf, -Inf, 1e30f, -1e30f, 3e9f, -3e9f, 0.f, -1.f, 1e-30f };
		return odd[Int(0, (int)(sizeof odd / sizeof odd[0]) - 1)];
	}
};

static bool SampleOk(const Sample& s)
{
	if (!std::isfinite(s.vec.x) || !std::isfinite(s.vec.y)) return false;
	const float len2 = s.vec.x * s.vec.x + s.vec.y * s.vec.y;
	if (len2 > 1.0001f) return false;                         // a direction is a unit vector, or zero
	if (std::isnan(s.distance) || s.distance < 0.f) return false;
	if (s.reachable && !s.safe && !(s.distance < Inf)) return false; // a path has a length (fleeing: the threat's distance, Inf when it cannot reach)
	return true;
}

static bool DirectionOk(float d, int directions)
{
	if (d == -1.f) return true;
	if (!std::isfinite(d) || d < 0.f) return false;
	return (directions >= 360 || directions <= 1) ? d < 360.f : d < 32.f;
}

static double Ms(std::chrono::steady_clock::time_point t0) { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); }

// One game: a map, objects that move about, and random actions and questions every frame.
static void Run(unsigned seed, int frames, double& slowest)
{
	Rng r(seed);
	System s;
	// Half the games with a memory budget far too small for what they ask, so paths are dropped and worked out
	// again all the time (in the extension the budget is 64 MB, on maps up to 64 times this size)
	if (r.Chance(50)) s.memoryBudget = (std::size_t)r.Int(64, 1024) << 10;
	auto newMap = [&] {
		const int w = r.Chance(5) ? r.Int(-3, 1) : r.Int(1, 90), h = r.Chance(5) ? r.Int(-3, 1) : r.Int(1, 70);
		s.ResizeMap(w, h, r.Odd(4.f, 24.f), r.Odd(-50.f, 50.f), r.Odd(-50.f, 50.f));
	};
	// Objects added by their collision mask (other extensions), as the extension keeps them
	std::vector<MaskObstacle> masks(3);
	std::vector<std::uint8_t> maskBits;
	newMap();
	auto px = [&] { return r.Odd(s.map.originX - 40.f, s.map.originX + s.map.width * s.map.cellSize + 40.f); };
	auto py = [&] { return r.Odd(s.map.originY - 40.f, s.map.originY + s.map.height * s.map.cellSize + 40.f); };
	auto rect = [&] { const float x = px(), y = py(); return s.map.RectToCells(x, y, x + r.Odd(0.f, 200.f), y + r.Odd(0.f, 200.f)); };

	// Objects: Fixed value, position, size. Some come and go.
	struct Obj { int id; float x, y, radius; bool crowd; };
	std::vector<Obj> objs;
	int nextId = r.Chance(50) ? 1 : -2000000000; // (Fixed values become negative in a long game)
	// A game has a few object types, so a few sizes; now and then an odd one
	const float sizes[] = { 6.f, 10.f, 16.f };
	auto size = [&] { return r.Chance(10) ? r.Odd(0.f, 30.f) : sizes[r.Int(0, 2)]; };
	auto spawn = [&] { objs.push_back({ nextId++, px(), py(), size(), r.Chance(50) }); };
	for (int i = 0; i < 12; ++i) spawn();
	std::unordered_map<int, FleeProgress> progress;
	std::unordered_map<int, std::vector<Target>> threatsOf;
	const int directionsChoices[] = { 4, 8, 16, 32, 360, 0, -5, 1000 };

	for (int frame = 0; frame < frames; ++frame)
	{
		const auto t0 = std::chrono::steady_clock::now();

		// Settings, as the extension's actions limit them (crowd spreading from a property can still be odd)
		if (r.Chance(3)) s.cellsPerFrame = r.Chance(50) ? 0 : (std::size_t)r.Int(1, 3000);
		if (r.Chance(3)) s.precision = r.Int(1, 64);
		if (r.Chance(3)) s.followEvery = r.Int(1, 20);
		if (r.Chance(3)) s.maxChaseDistance = r.Chance(50) ? 0.f : (std::max)(0.f, r.Odd(0.f, 800.f));
		if (r.Chance(3)) s.crowdCost = r.Odd(0.f, 10.f);

		// The map changes
		if (r.Chance(1)) { newMap(); for (MaskObstacle& m : masks) m = MaskObstacle(); } // (a new map forgets them)
		if (r.Chance(1))
		{
			// Another cell size: the map is made again and the masks are put back (as "Set pathfinding resolution")
			s.SetCellSize(r.Odd((std::max)(2.f, s.map.cellSize * 0.5f), s.map.cellSize * 2.f)); // (about as many cells as before)
			for (MaskObstacle& m : masks) ReapplyMaskObstacle(s.map, m);
		}
		if (r.Chance(8))
		{
			// A mask changes or moves, or is removed
			MaskObstacle& m = masks[(std::size_t)r.Int(0, 2)];
			if (r.Chance(15)) ForgetMaskObstacle(s.map, m);
			else
			{
				MaskView v;
				v.width = r.Int(0, 90); v.height = r.Int(0, 90); v.rowBytes = ((v.width + 15) / 16) * 2 + (r.Chance(30) ? 2 : 0);
				maskBits.assign((std::size_t)v.rowBytes * (std::size_t)(std::max)(v.height, 0) + 1, 0);
				for (std::uint8_t& b : maskBits) b = r.Chance(40) ? (std::uint8_t)r.Int(0, 255) : 0;
				v.bits = maskBits.data();
				UpdateMaskObstacle(s.map, m, v, px(), py());
			}
			// (the random removals above can take away a mask's cells too, so only where they are is checked)
			for (const MaskObstacle& k : masks)
				for (std::size_t i = 0; i < k.cells.size(); ++i)
					if (k.cells[i] < 0 || k.cells[i] >= (int)s.map.CellCount() || (i > 0 && k.cells[i] <= k.cells[i - 1]))
						Fail("a mask obstacle's cells are off the map or not in order", seed, frame);
		}
		if (r.Chance(3))
		{
			// Reading obstacles in blocks, with an outside test that says yes at random
			const CellRect area = rect();
			const int inset = r.Int(-3, 20);
			FindObstacleCells(s.map, area, inset, [&](int, int, int w, int h) { return w > 0 && h > 0 && r.Chance(60); },
				[&](int cx, int cy) { if (!s.map.InBounds(cx, cy)) Fail("a cell read in blocks is off the map", seed, frame); s.map.MarkBackdrop(cx, cy); });
		}
		if (r.Chance(10)) s.map.AddObjectCells(rect(), r.Chance(70) ? +1 : -1);
		if (r.Chance(5)) for (int i = 0; i < 20; ++i) s.map.MarkBackdrop(r.Int(-5, s.map.width + 5), r.Int(-5, s.map.height + 5));
		if (r.Chance(3)) s.map.ClearBackdrops(rect());
		if (r.Chance(5))
		{
			TerrainArea a;
			a.x0 = px(); a.y0 = py(); a.x1 = a.x0 + r.Odd(-10.f, 300.f); a.y1 = a.y0 + r.Odd(-10.f, 300.f);
			a.multiplier = r.Odd(0.f, 120.f);
			a.type = s.map.TerrainType(r.Chance(50) ? "Mud" : (r.Chance(50) ? "" : "Road"));
			if (r.Chance(50)) s.map.AddTerrainArea(a); else s.map.SetTerrain(objs.empty() ? 1 : objs[(std::size_t)r.Int(0, (int)objs.size() - 1)].id, a);
		}
		if (r.Chance(2) && !s.map.terrain.empty()) s.map.RemoveTerrain(std::next(s.map.terrain.begin(), r.Int(0, (int)s.map.terrain.size() - 1))->first);
		if (r.Chance(1)) s.map.ClearTerrain();

		// Objects move, are created and destroyed, change size
		for (Obj& o : objs)
		{
			if (r.Chance(30)) { o.x += r.Real(-6.f, 6.f); o.y += r.Real(-6.f, 6.f); }
			if (r.Chance(2)) { o.x = px(); o.y = py(); }
			if (r.Chance(1)) o.radius = size();
		}
		if (r.Chance(4) && objs.size() < 40) spawn();
		if (r.Chance(4) && !objs.empty()) objs.erase(objs.begin() + r.Int(0, (int)objs.size() - 1));

		// Personal space, as Handle() collects it every frame
		s.crowd.Clear();
		for (const Obj& o : objs)
			if (o.crowd)
			{
				Agent a;
				a.id = o.id; a.x = o.x; a.y = o.y; a.r = r.Chance(2) ? r.Odd(0.f, 30.f) : 10.f; a.pathR = o.radius;
				a.rMin = r.Chance(30) ? 5.f : -1.f;
				s.crowd.Add(a);
				if (r.Chance(2)) s.crowd.Add(a); // (by its type and through a qualifier)
			}
		s.crowd.Rebuild();
		s.UpdateSpacing();
		s.Update();

		// Questions
		if (objs.size() >= 2)
		{
			const int questions = r.Int(1, 30);
			for (int q = 0; q < questions; ++q)
			{
				const Obj& a = objs[(std::size_t)r.Int(0, (int)objs.size() - 1)];
				const Obj& b = objs[(std::size_t)r.Int(0, (int)objs.size() - 1)];
				const int directions = directionsChoices[r.Int(0, 7)];
				Sample smp;
				switch (r.Int(0, 6))
				{
				case 0: smp = s.Query(a.x, a.y, b.x, b.y, a.radius, b.id); break;
				case 1: smp = s.Query(px(), py(), px(), py(), r.Odd(0.f, 30.f)); break;
				case 2:
				{
					std::vector<Target> targets;
					for (int i = r.Int(0, 6); i > 0; --i) { const Obj& t = objs[(std::size_t)r.Int(0, (int)objs.size() - 1)]; targets.push_back({ t.id, t.x, t.y }); }
					int nearest = System::NoTarget;
					smp = s.QueryNearest(a.x, a.y, a.radius, r.Int(1, 4), targets, &nearest);
					if (smp.reachable && nearest == System::NoTarget && !targets.empty()) Fail("a nearest target was reached but not named", seed, frame);
					break;
				}
				case 3:
				{
					// Fleeing as the action does it: the threats it is told about are remembered, also ones that are gone
					std::vector<Target> seen;
					if (r.Chance(5)) for (const Obj& t : objs) seen.push_back({ t.id, t.x, t.y });
					else if (r.Chance(5)) for (int i = 0; i < 300; ++i) seen.push_back({ 1000000 + r.Int(0, 2000), px(), py() }); // (bullets)
					else seen.push_back({ b.id, b.x, b.y });
					std::sort(seen.begin(), seen.end(), [](const Target& t, const Target& u) { return t.id < u.id; });
					std::vector<Target>& known = threatsOf[a.id];
					AddThreats(known, seen, a.id, a.x, a.y, [&](int id) { return id < 1000000 || r.Chance(50); });
					if (known.size() > MaxThreats) Fail("too many threats are remembered", seed, frame);
					for (std::size_t i = 0; i < known.size(); ++i)
						if (known[i].id == a.id || (i > 0 && known[i].id < known[i - 1].id)) Fail("the threats are not sorted, or hold the object itself", seed, frame);
					smp = s.QueryFleeMany(a.x, a.y, a.radius, ThreatGroup(known), known, r.Odd(0.f, 500.f), r.Odd(0.f, 12.f));
					break;
				}
				case 4:
				{
					std::vector<Target> threats;
					for (int i = r.Int(1, 4); i > 0; --i) { const Obj& t = objs[(std::size_t)r.Int(0, (int)objs.size() - 1)]; threats.push_back({ t.id, t.x, t.y }); }
					smp = s.QueryFleeMany(a.x, a.y, a.radius, 0x40000000 | r.Int(0, 3), threats, r.Odd(0.f, 500.f), r.Odd(0.f, 12.f));
					progress[a.id].Stalled(smp, s.tick, s.map.cellSize);
					break;
				}
				case 5:
				{
					(void)s.CanSee(a.x, a.y, b.x, b.y);
					(void)s.LineOfSight(px(), py(), px(), py());
					continue;
				}
				case 6:
				{
					const std::vector<char> reached = s.CrowdReached(b.x, b.y, b.id, r.Odd(0.f, 100.f));
					if (reached.size() != s.crowd.agents.size()) Fail("CrowdReached gives one answer per crowd object", seed, frame);
					continue;
				}
				}
				if (!SampleOk(smp)) Fail("an answer is not finite or not in range", seed, frame);
				// What the extension does with it: personal space, then the direction format
				if (const Agent* self = s.crowd.Find(a.id))
				{
					const Vec2 push = s.crowd.Separation(*self);
					if (!std::isfinite(push.x) || !std::isfinite(push.y)) Fail("the push from the crowd is not finite", seed, frame);
					if (!SeparateWithoutPath(smp, push)) ApplyCrowd(s.map, a.radius, a.x, a.y, smp, push);
					// (only its direction is used: one without a path is still pushed apart from its neighbours)
					if (!std::isfinite(smp.vec.x) || !std::isfinite(smp.vec.y) || smp.vec.x * smp.vec.x + smp.vec.y * smp.vec.y > 1.0001f)
						Fail("a direction adjusted for personal space is not finite or not a unit vector", seed, frame);
				}
				// ... and freeing an object whose body is stuck
				if (s.unstick.Note(a.id, a.x, a.y, s.tick) || r.Int(0, 3) == 0)
				{
					const float w = r.Odd(0.f, 60.f), h = r.Odd(0.f, 60.f);
					s.unstick.Help(s.map, a.id, { a.x - w, a.y - h, a.x + w, a.y + h }, directions, s.tick, smp);
					if (!std::isfinite(smp.vec.x) || !std::isfinite(smp.vec.y) || smp.vec.x * smp.vec.x + smp.vec.y * smp.vec.y > 1.0001f)
						Fail("the direction for a stuck object is not finite or not a unit vector", seed, frame);
				}
				if (!DirectionOk(FormatDirection(smp, directions), directions)) Fail("a direction is out of range", seed, frame);
			}
		}

		// The memory the core keeps stays bounded
		if (s.fields.size() > s.FieldLimit()) Fail("more fields are kept than the limit", seed, frame);
		// Within the budget, give or take what one question needs by itself (a flee answer needs two fields at once,
		// with their cost tables; one path round a crowd needs two as well)
		const std::size_t oneQuestion = s.map.CellCount() * 100 + 64 * 1024;
		if (s.PathMemory() > s.memoryBudget + oneQuestion) Fail("the remembered paths use more memory than the budget", seed, frame);
		if (s.map.TerrainName(s.map.TerrainTypeFor(0)).size() > 4) Fail("an odd terrain name", seed, frame);

		const double ms = Ms(t0);
		slowest = (std::max)(slowest, ms);
		if (ms > 500.0) Fail("a frame took more than half a second", seed, frame);
	}
}

int main(int argc, char** argv)
{
	const unsigned firstSeed = argc > 1 ? (unsigned)std::strtoul(argv[1], nullptr, 10) : 1u;
	const int frames = argc > 2 ? std::atoi(argv[2]) : 400;
	const int games = argc > 3 ? std::atoi(argv[3]) : argc > 1 ? 1 : 25; // (arguments: first seed, frames, games)
	double slowest = 0.0;
	const auto t0 = std::chrono::steady_clock::now();
	for (int g = 0; g < games; ++g)
		Run(firstSeed + (unsigned)g, frames, slowest);
	printf("%d games of %d frames in %.0f ms, slowest frame %.1f ms\n", games, frames, Ms(t0), slowest);
	printf(fails ? "%d FAILURES\n" : "ALL FUZZ TESTS PASSED\n", fails);
	return fails ? 1 : 0;
}
