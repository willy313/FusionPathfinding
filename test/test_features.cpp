// Tests for the features added for the first release: line of sight, destination precision, following a moving
// target every N frames, the maximum chase distance, the nearest of several destinations, and fleeing.
#include "../src/FlowField.hpp"
#include "../src/MaskObstacle.hpp"
#include <random>
#include <set>
#include <cstdio>
#include <chrono>
#include <limits>
using namespace FlowPath;

static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); ++fails; } else printf("ok:   %s\n", msg); } while (0)

static const float NaN = std::numeric_limits<float>::quiet_NaN();
static double Ms(std::chrono::steady_clock::time_point t0) { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); }
static float Dot(Vec2 v, float x, float y) { const float l = std::sqrt(x * x + y * y); return l > 0.f ? (v.x * x + v.y * y) / l : 0.f; }
static void Wall(Map& m, int cx0, int cy0, int cx1, int cy1) { CellRect r; r.cx0 = cx0; r.cy0 = cy0; r.cx1 = cx1; r.cy1 = cy1; m.AddObjectCells(r, +1); }

// Moves a mover along a direction function until it stops (no direction) or the step limit; returns the end position.
template<class Ask> static Vec2 Walk(float x, float y, int steps, float speed, Ask ask)
{
	for (int i = 0; i < steps; ++i)
	{
		const Sample s = ask(x, y);
		if (!s.reachable || (s.vec.x == 0.f && s.vec.y == 0.f)) break;
		x += s.vec.x * speed; y += s.vec.y * speed;
	}
	return { x, y };
}

// Fleeing from one threat at (tx, ty)
static Sample FleeOne(System& s, float ax, float ay, float tx, float ty, float radius, float safeDistance, float stretch)
{
	const std::vector<Target> threat = { Target{ 7, tx, ty } };
	return s.QueryFleeMany(ax, ay, radius, ThreatGroup(threat), threat, safeDistance, stretch);
}

int main()
{
	// ---- Line of sight -------------------------------------------------------------------------------------------
	{
		System s; s.ResizeMap(40, 30, 16.f, 0.f, 0.f);
		CHECK(s.LineOfSight(20.f, 20.f, 600.f, 450.f), "an empty map: everything is in sight");
		Wall(s.map, 20, 0, 20, 25);
		CHECK(!s.LineOfSight(100.f, 100.f, 500.f, 100.f), "a wall between two positions blocks the line of sight");
		CHECK(s.LineOfSight(100.f, 450.f, 500.f, 450.f), "a line that passes below the end of the wall is clear");
		CHECK(s.LineOfSight(100.f, 100.f, 300.f, 300.f), "a line that stays on one side of the wall is clear");
		CHECK(!s.LineOfSight(-50.f, 100.f, 100.f, 100.f) && !s.LineOfSight(100.f, 100.f, 100.f, 9999.f), "a line that starts or ends outside the map is not clear");
		CHECK(!s.LineOfSight(NaN, 100.f, 100.f, 100.f) && !s.LineOfSight(100.f, 100.f, Inf, 100.f), "positions that are not numbers give no line of sight");
		CHECK(!s.LineOfSight(328.f, 100.f, 328.f, 100.f), "a position inside a wall sees nothing");
		CHECK(s.LineOfSight(100.f, 100.f, 104.f, 101.f), "two positions in the same free cell see each other");
		// Exactly through the corner between two diagonally touching obstacles: no slipping through
		System d; d.ResizeMap(10, 10, 10.f, 0.f, 0.f);
		Wall(d.map, 5, 4, 5, 4); Wall(d.map, 4, 5, 4, 5);
		CHECK(!d.LineOfSight(95.f, 5.f, 5.f, 95.f), "a line through the corner between two diagonal obstacles is blocked");
		CHECK(d.LineOfSight(25.f, 5.f, 95.f, 75.f), "a line through the corner of a single obstacle is clear");
		CHECK(d.LineOfSight(95.f, 5.f, 5.f, 95.f) == LineOfSight(d.map, 5.f, 95.f, 95.f, 5.f), "the answer is the same in both directions");
		// Long lines are cheap
		System big; big.ResizeMap(2000, 2000, 4.f, 0.f, 0.f);
		const auto t0 = std::chrono::steady_clock::now();
		bool all = true;
		for (int i = 0; i < 1000; ++i) all = all && big.LineOfSight(1.f, 1.f + i * 7.f, 7999.f, 7999.f - i * 7.f);
		const double ms = Ms(t0);
		printf("      1000 lines across a 2000x2000 map: %.2f ms\n", ms);
		CHECK(all && ms < 200.0, "1000 lines across a 2000x2000 map are quick");
	}

	// ---- Destination precision -----------------------------------------------------------------------------------
	{
		System s; s.ResizeMap(60, 40, 16.f, 0.f, 0.f);
		Wall(s.map, 30, 5, 31, 34);
		s.precision = 4;
		// A target moving around inside one block of 4x4 cells needs one field
		for (int i = 0; i < 4; ++i) s.Query(80.f, 300.f, 776.f + i * 16.f, 200.f, 8.f); // cells 48 to 51
		CHECK(s.fields.size() == 1, "a target moving within one block of cells shares one field");
		s.Query(80.f, 300.f, 900.f, 200.f, 8.f);
		CHECK(s.fields.size() == 2, "a target moving into the next block gets a new field");

		// Far away the direction is the same as with full precision
		System exact; exact.ResizeMap(60, 40, 16.f, 0.f, 0.f);
		Wall(exact.map, 30, 5, 31, 34);
		const Sample a = s.Query(80.f, 300.f, 810.f, 210.f, 8.f), b = exact.Query(80.f, 300.f, 810.f, 210.f, 8.f);
		CHECK(a.reachable && Dot(a.vec, b.vec.x, b.vec.y) > 0.9f, "far from the target the direction matches full precision");
		CHECK(std::fabs(a.distance - b.distance) < 4.f * 16.f, "far from the target the distance is close to the exact one");
		// Close by, in a clear line: straight for the exact position
		const Sample c = s.Query(780.f, 230.f, 810.f, 210.f, 8.f);
		CHECK(c.reachable && Dot(c.vec, 30.f, -20.f) > 0.999f, "close to the target the mover heads straight for its exact position");
		CHECK(std::fabs(c.distance - std::sqrt(30.f * 30.f + 20.f * 20.f)) < 0.5f, "close to the target the distance is the straight distance");
		CHECK(!c.atTarget && s.Query(812.f, 212.f, 810.f, 210.f, 8.f).atTarget, "arrival is judged on the exact position");
		// Walking there ends on the exact position, whatever the block
		const Vec2 end = Walk(80.f, 300.f, 2000, 2.f, [&](float x, float y) { return s.Query(x, y, 810.f, 210.f, 8.f); });
		CHECK(std::fabs(end.x - 810.f) < 9.f && std::fabs(end.y - 210.f) < 9.f, "a mover walking to the target arrives at its exact position");
		// A target deep inside a wall is still reported as not clear (one just inside a wall's face counts as touched)
		{
			System t; t.ResizeMap(60, 40, 16.f, 0.f, 0.f);
			Wall(t.map, 28, 5, 33, 34); // 96 px thick
			t.precision = 4;
			const Sample in = t.Query(80.f, 300.f, 496.f, 300.f, 8.f);
			CHECK(in.reachable && !in.Clear(), "a target in a wall is not a clear path, with precision too");
		}
		CHECK(s.Query(80.f, 300.f, 810.f, 210.f, 8.f).Clear(), "a free target is a clear path");
		// A thin wall between mover and target inside one block: no straight line, so the path is followed
		System w; w.ResizeMap(40, 30, 16.f, 0.f, 0.f); w.precision = 6;
		Wall(w.map, 20, 0, 20, 26);
		const Vec2 e2 = Walk(300.f, 40.f, 3000, 2.f, [&](float x, float y) { return w.Query(x, y, 350.f, 40.f, 6.f); });
		CHECK(std::fabs(e2.x - 350.f) < 9.f && std::fabs(e2.y - 40.f) < 9.f, "with a wall between them in the same block, the mover goes around and arrives");
	}

	// ---- Following a moving target every N frames ----------------------------------------------------------------
	{
		System s; s.ResizeMap(60, 40, 16.f, 0.f, 0.f);
		s.followEvery = 3;
		const int player = 1234;
		int created[6];
		for (int frame = 0; frame < 6; ++frame)
		{
			s.Update();
			s.Query(80.f, 300.f, 500.f + frame * 16.f, 300.f, 8.f, player); // a new cell every frame
			created[frame] = (int)s.fields.size();
		}
		CHECK(created[0] == 1 && created[1] == 1 && created[2] == 1 && created[3] == 2 && created[5] == 2, "a target moving every frame gets a new field only every 3 frames");
		const std::size_t before = s.fields.size();
		s.Query(80.f, 300.f, 900.f, 100.f, 8.f);
		CHECK(s.fields.size() == before + 1, "a plain position (no target object) is followed at once");
		// close to the target the mover still goes for its current position
		const Sample c = s.Query(560.f, 330.f, 600.f, 300.f, 8.f, player);
		CHECK(c.reachable && c.Clear(), "a delayed field still answers with a path");
		s.followEvery = 1;
		s.Update();
		const std::size_t n = s.fields.size();
		s.Query(80.f, 300.f, 300.f, 500.f, 8.f, player);
		CHECK(s.fields.size() == n + 1, "with N = 1 a moving target is followed every frame");
	}

	// ---- Maximum chase distance ----------------------------------------------------------------------------------
	{
		System s; s.ResizeMap(80, 60, 16.f, 0.f, 0.f);
		s.maxChaseDistance = 160.f;
		const Sample nearS = s.Query(500.f, 500.f, 600.f, 500.f, 8.f), farS = s.Query(100.f, 500.f, 600.f, 500.f, 8.f);
		CHECK(nearS.reachable && nearS.Clear(), "within the chase distance there is a path");
		CHECK(!farS.reachable && !farS.Clear(), "beyond the chase distance there is no path");
		int reached = 0;
		for (const auto& kv : s.fields) for (float d : kv.second.dist) reached += d != Inf ? 1 : 0;
		CHECK(reached > 0 && reached < 80 * 60 / 10, "the field only covers the cells within the chase distance");
		s.maxChaseDistance = 0.f;
		CHECK(s.Query(100.f, 500.f, 600.f, 500.f, 8.f).reachable, "0 = no limit: far objects have a path again");
		// With destination precision the range still covers the full distance
		s.maxChaseDistance = 160.f; s.precision = 4;
		CHECK(s.Query(470.f, 500.f, 600.f, 500.f, 8.f).reachable, "with precision, objects within the chase distance still have a path");
	}

	// ---- Nearest of several destinations -------------------------------------------------------------------------
	{
		System s; s.ResizeMap(60, 40, 16.f, 0.f, 0.f);
		std::vector<Target> packs = { { 11, 100.f, 300.f }, { 22, 850.f, 300.f } };
		int id = 0;
		Sample a = s.QueryNearest(700.f, 300.f, 8.f, 5, packs, &id);
		CHECK(a.reachable && id == 22 && a.vec.x > 0.9f, "the mover heads for the nearer destination");
		CHECK(std::fabs(a.distance - 150.f) < 20.f, "the distance is to the nearest destination");
		a = s.QueryNearest(200.f, 300.f, 8.f, 5, packs, &id);
		CHECK(id == 11 && a.vec.x < -0.9f, "a mover on the other side heads for the other destination");
		for (int i = 0; i < 50; ++i) s.QueryNearest(20.f + i * 15.f, 100.f, 8.f, 5, packs);
		CHECK(s.fields.size() == 1, "every mover of one size shares one field for the whole group");
		// Nearest by path, not in a straight line
		System w; w.ResizeMap(60, 40, 16.f, 0.f, 0.f);
		Wall(w.map, 40, 0, 40, 38);  // a long wall with a gap at the bottom between the mover and the closer pack
		std::vector<Target> two = { { 1, 720.f, 50.f }, { 2, 200.f, 50.f } };
		w.QueryNearest(600.f, 50.f, 8.f, 9, two, &id);
		CHECK(id == 2, "the nearest destination is the nearest by path, around walls");
		// Moving, adding and removing destinations
		packs[1].x = 500.f;
		s.Update();
		a = s.QueryNearest(700.f, 300.f, 8.f, 5, packs, &id);
		CHECK(id == 22 && a.vec.x < -0.9f, "a destination that moved is followed");
		packs.push_back({ 33, 760.f, 300.f });
		s.Update();
		s.QueryNearest(700.f, 300.f, 8.f, 5, packs, &id);
		CHECK(id == 33, "a new destination is used at once");
		packs.pop_back();
		s.followEvery = 50;
		s.Update();
		s.QueryNearest(700.f, 300.f, 8.f, 5, packs, &id);
		CHECK(id == 22, "a destination that is gone is dropped at once, even with N frames");
		packs[1].x = 900.f;
		s.Update();
		s.QueryNearest(700.f, 300.f, 8.f, 5, packs, &id);
		const Sample delayed = s.QueryNearest(520.f, 300.f, 8.f, 5, packs, &id);
		CHECK(delayed.reachable, "with N frames, destinations that only moved are followed later (the old field still answers)");
		s.followEvery = 1;
		// Closing in: arrival at the exact position
		const Sample close = s.QueryNearest(902.f, 301.f, 8.f, 5, packs, &id);
		s.Update();
		const Sample close2 = s.QueryNearest(902.f, 301.f, 8.f, 5, packs, &id);
		CHECK(close2.atTarget && id == 22, "a mover on top of the nearest destination has arrived");
		(void)close;
		// None at all, or one in a wall
		std::vector<Target> none;
		a = s.QueryNearest(300.f, 300.f, 8.f, 6, none, &id);
		CHECK(!a.reachable && id == System::NoTarget, "no destinations: no path and no nearest");
		Wall(s.map, 10, 10, 14, 14); // 80 px across, the destination in its middle
		std::vector<Target> walled = { { 44, 200.f, 200.f } };
		a = s.QueryNearest(400.f, 400.f, 8.f, 7, walled, &id);
		CHECK(a.reachable && !a.Clear() && id == 44, "a destination in a wall is reached as near as possible, but not a clear path");
		std::vector<Target> odd = { { 55, NaN, 100.f }, { 66, 1e30f, -1e30f } };
		a = s.QueryNearest(400.f, 400.f, 8.f, 8, odd, &id);
		CHECK(std::isfinite(a.vec.x) && (id == 66 || id == System::NoTarget), "destinations that are not numbers are ignored, enormous ones are kept within the map");
		// Spread over frames
		System b; b.ResizeMap(60, 40, 16.f, 0.f, 0.f); b.cellsPerFrame = 300;
		bool readyLater = false;
		for (int f = 0; f < 30 && !readyLater; ++f) { b.Update(); readyLater = b.QueryNearest(700.f, 300.f, 8.f, 5, packs, &id).reachable; }
		CHECK(readyLater && id == 22, "with a limit on cells per frame the nearest field is ready after a few frames");
		// Many destinations
		System m; m.ResizeMap(200, 150, 8.f, 0.f, 0.f);
		std::vector<Target> lots;
		for (int i = 0; i < 2000; ++i) lots.push_back({ i + 1, (float)((i * 37) % 1600), (float)((i * 53) % 1200) });
		const auto t0 = std::chrono::steady_clock::now();
		m.QueryNearest(800.f, 600.f, 6.f, 1, lots, &id);
		const double ms = Ms(t0);
		printf("      nearest of 2000 destinations on a 200x150 map: %.2f ms\n", ms);
		CHECK(id > 0 && ms < 100.0, "the nearest of 2000 destinations costs about one path");
	}

	// ---- Fleeing ---------------------------------------------------------------------------------------------------
	{
		System s; s.ResizeMap(60, 40, 16.f, 0.f, 0.f);
		const float tx = 480.f, ty = 320.f;
		Sample f = FleeOne(s, 560.f, 340.f, tx, ty, 8.f, 300.f, 1.2f);
		CHECK(f.reachable && !f.atTarget && Dot(f.vec, 560.f - tx, 340.f - ty) > 0.7f, "in the open, fleeing leads away from the threat");
		CHECK(std::fabs(f.distance - std::sqrt(80.f * 80.f + 20.f * 20.f)) < 16.f, "the distance is the threat's distance by path");
		f = FleeOne(s, 900.f, 320.f, tx, ty, 8.f, 300.f, 1.2f);
		CHECK(f.reachable && f.atTarget && f.vec.x == 0.f && f.vec.y == 0.f, "beyond the safe distance the object is safe: no direction");
		// Walking away ends at least the safe distance away
		const Vec2 end = Walk(520.f, 330.f, 3000, 2.f, [&](float x, float y) { return FleeOne(s, x, y, tx, ty, 8.f, 300.f, 1.2f); });
		CHECK(s.fields.size() == 2, "fleeing uses two fields (the threat's and the flee field), shared by everyone of that size");
		FleeOne(s, 560.f, 340.f, tx, ty, 8.f, 300.f, 2.f);
		CHECK(s.fields.size() == 3, "a different stretch gets its own flee field");
		const Sample after = s.Query(end.x, end.y, tx, ty, 8.f);
		CHECK(after.distance >= 290.f, "a fleeing object ends up at the safe distance");

		// Stretch: in a corridor with a dead end behind the object, a small stretch runs into the dead end, a large one
		// slips past the threat towards the long open end.
		System c; c.ResizeMap(60, 9, 16.f, 0.f, 0.f);
		Wall(c.map, 0, 0, 59, 1); Wall(c.map, 0, 7, 59, 8); // a corridor 5 cells high, closed at both ends by the map edge
		const float threatX = 40 * 16.f + 8.f, cy = 4 * 16.f + 8.f;
		const Sample timid = FleeOne(c, 45 * 16.f + 8.f, cy, threatX, cy, 4.f, 0.f, 1.f);
		const Sample bold = FleeOne(c, 45 * 16.f + 8.f, cy, threatX, cy, 4.f, 0.f, 3.f);
		CHECK(timid.reachable && timid.vec.x > 0.5f, "stretch 1: straight away from the threat, into the dead end");
		CHECK(bold.reachable && bold.vec.x < -0.5f, "stretch 3: past the threat, towards the far open end");

		// A safe distance far beyond the map gives the same directions as "as far as possible"
		const Sample huge = FleeOne(c, 45 * 16.f + 8.f, cy, threatX, cy, 4.f, 1e9f, 3.f);
		const Sample unlimited = FleeOne(c, 45 * 16.f + 8.f, cy, threatX, cy, 4.f, 0.f, 3.f);
		CHECK(huge.reachable && Dot(huge.vec, unlimited.vec.x, unlimited.vec.y) > 0.99f, "an enormous safe distance flees like no safe distance");

		// Out of the threat's reach: safe at once
		System r; r.ResizeMap(40, 30, 16.f, 0.f, 0.f);
		Wall(r.map, 20, 0, 20, 29);
		f = FleeOne(r, 100.f, 100.f, 500.f, 100.f, 8.f, 300.f, 1.2f);
		CHECK(f.reachable && f.atTarget, "a threat that cannot reach the object: it is safe");
		// No safe distance: run as far as possible, then stop. Straight away from the threat is the wall two cells to
		// the left, a spot only a little farther than where it stands; the farthest spot is the bottom left corner.
		f = FleeOne(r, 400.f, 100.f, 500.f, 100.f, 8.f, 0.f, 1.2f);
		CHECK(f.reachable && !f.atTarget && f.vec.y > 0.7f, "no safe distance: flees towards the farthest spot, not into the wall nearby");
		const Vec2 far = Walk(400.f, 100.f, 600, 2.f, [&](float x, float y) { return FleeOne(r, x, y, 500.f, 100.f, 8.f, 0.f, 1.2f); });
		CHECK(far.x < 380.f && far.y > 440.f, "and stops there");
		// Odd input
		CHECK(!FleeOne(r, NaN, 100.f, 500.f, 100.f, 8.f, 300.f, 1.2f).reachable, "a position that is not a number gives no direction");
		f = FleeOne(r, 400.f, 100.f, 500.f, 100.f, 8.f, NaN, NaN);
		CHECK(std::isfinite(f.vec.x) && std::isfinite(f.vec.y), "a safe distance or stretch that is not a number is handled");
		f = FleeOne(r, 400.f, 100.f, 500.f, 100.f, 8.f, 1e30f, 1e30f);
		CHECK(std::isfinite(f.vec.x) && std::isfinite(f.vec.y), "an enormous safe distance or stretch is handled");
		// A fully blocked map
		System full; full.ResizeMap(50, 50, 16.f, 0.f, 0.f);
		Wall(full.map, 0, 0, 49, 49);
		const auto t0 = std::chrono::steady_clock::now();
		f = FleeOne(full, 100.f, 100.f, 300.f, 300.f, 8.f, 200.f, 1.5f);
		CHECK(Ms(t0) < 50.0 && std::isfinite(f.vec.x), "fleeing on a fully blocked map is quick and harmless");
		// Spread over frames
		System b; b.ResizeMap(60, 40, 16.f, 0.f, 0.f); b.cellsPerFrame = 500;
		bool later = false;
		for (int i = 0; i < 40 && !later; ++i) { b.Update(); const Sample x = FleeOne(b, 560.f, 340.f, tx, ty, 8.f, 300.f, 1.2f); later = x.reachable && x.vec.x > 0.5f; }
		CHECK(later, "with a limit on cells per frame the flee direction is ready after a few frames");
		// Cost on a larger map
		System big; big.ResizeMap(300, 200, 8.f, 0.f, 0.f);
		const auto t1 = std::chrono::steady_clock::now();
		FleeOne(big, 1200.f, 800.f, 1100.f, 800.f, 6.f, 0.f, 1.5f);
		const double ms = Ms(t1);
		printf("      flee field on a 300x200 map: %.2f ms\n", ms);
		CHECK(ms < 200.0, "a flee field on a 300x200 map is quick");
	}

	// ---- Fleeing from all instances of a threat, and seeing objects ----------------------------------------------
	{
		System s; s.ResizeMap(60, 40, 16.f, 0.f, 0.f);
		// Two grenades left and right of the object: running from both leads up or down, never towards the other one
		std::vector<Target> grenades = { { 1, 300.f, 320.f }, { 2, 660.f, 320.f } };
		Sample f = s.QueryFleeMany(480.f, 330.f, 8.f, 3, grenades, 400.f, 1.2f);
		CHECK(f.reachable && !f.safe && std::fabs(f.vec.y) > 0.7f, "between two threats, fleeing leads away from both");
		const Sample one = FleeOne(s, 420.f, 330.f, 300.f, 320.f, 8.f, 400.f, 1.2f);
		CHECK(one.reachable && one.vec.x > 0.5f, "(with one threat only it would run straight towards the other)");
		f = s.QueryFleeMany(480.f, 30.f, 8.f, 3, grenades, 100.f, 1.2f);
		CHECK(f.safe && f.vec.x == 0.f && f.vec.y == 0.f, "far from every threat: safe");
		std::vector<Target> none;
		f = s.QueryFleeMany(480.f, 330.f, 8.f, 4, none, 300.f, 1.2f);
		CHECK(f.safe, "no threats at all: safe");
		const Vec2 end = Walk(470.f, 330.f, 3000, 2.f, [&](float x, float y) { return s.QueryFleeMany(x, y, 8.f, 3, grenades, 250.f, 1.5f); });
		const Sample after = s.QueryFleeMany(end.x, end.y, 8.f, 3, grenades, 250.f, 1.5f);
		CHECK(after.safe, "walking away ends at the safe distance from both threats");
		CHECK(!s.QueryFleeMany(NaN, 1.f, 8.f, 3, grenades, 250.f, 1.5f).reachable, "a position that is not a number gives no direction");
		// A threat that moves is followed
		grenades[1].x = 520.f;
		s.Update();
		f = s.QueryFleeMany(600.f, 330.f, 8.f, 3, grenades, 400.f, 1.2f);
		CHECK(f.reachable && f.vec.x > 0.3f, "a threat that moved is followed");

		// A flee route that turns sharply around the end of a thin wall: a round body that stops when it touches a wall
		// (like a Fusion sprite) must get round it and come to rest at the best spot, without turning back and forth
		for (float stretch : { 1.f, 1.2f, 2.f }) for (float rad : { 6.f, 11.3f })
		{
			System h; h.ResizeMap(40, 22, 16.f, 0.f, 0.f);
			Wall(h.map, 8, 4, 16, 4); Wall(h.map, 16, 4, 16, 18);
			const std::vector<Target> mine = { { 7, 290.f, 150.f } };
			float x = 250.f, y = 40.f; int stalled = 0, turns = 0; bool rest = false; Vec2 prev;
			for (int i = 0; i < 1500 && !rest; ++i)
			{
				const Sample m = h.QueryFleeMany(x, y, rad, 1, mine, 1000.f, stretch);
				if (m.atTarget) { rest = true; break; }
				const float a = VecToFusionAngle(m.vec) * 3.14159265f / 180.f; // (32 directions are close enough here)
				const Vec2 v = { std::cos(a), -std::sin(a) };
				if (v.x * prev.x + v.y * prev.y < -0.3f) ++turns;
				prev = v;
				const float nx = x + v.x * 2.f, ny = y + v.y * 2.f;
				bool hit = false;
				for (int cy2 = h.map.CellY(ny) - 2; cy2 <= h.map.CellY(ny) + 2; ++cy2)
					for (int cx2 = h.map.CellX(nx) - 2; cx2 <= h.map.CellX(nx) + 2; ++cx2)
					{
						if (!h.map.InBounds(cx2, cy2) || !h.map.obstacle[h.map.Index(cx2, cy2)]) continue;
						const float ex = (std::max)((std::max)(cx2 * 16.f - nx, nx - (cx2 + 1) * 16.f), 0.f);
						const float ey = (std::max)((std::max)(cy2 * 16.f - ny, ny - (cy2 + 1) * 16.f), 0.f);
						hit |= std::sqrt(ex * ex + ey * ey) < rad * 0.9f;
					}
				if (hit) { ++stalled; continue; }
				x = nx; y = ny;
			}
			char msg[160];
			std::snprintf(msg, sizeof msg, "stretch %.1f, radius %.0f: fleeing round the end of a thin wall comes to rest (stalled %d, turned back %d times)", stretch, rad, stalled, turns);
			CHECK(rest && stalled < 20 && turns < 5 && y > 64.f, msg);
		}

		// Seeing an object: like line of sight, but an object pressed against a wall still sees and is seen
		System v; v.ResizeMap(40, 30, 16.f, 0.f, 0.f);
		Wall(v.map, 20, 0, 20, 25);
		CHECK(!v.CanSee(100.f, 100.f, 500.f, 100.f), "a wall in between: not seen");
		CHECK(v.CanSee(100.f, 100.f, 322.f, 100.f), "a grenade lying in the wall's cell is still seen from its side");
		CHECK(!v.CanSee(100.f, 100.f, 340.f, 100.f), "but not through the wall from the other side");
		CHECK(v.CanSee(322.f, 450.f, 100.f, 450.f) && !v.CanSee(NaN, 1.f, 2.f, 3.f), "an object against a wall sees out; values that are not numbers see nothing");
	}

	// "Has reached" with a crowd streaming in through a gap: the ones that only touch the queue in front of them must
	// not count as arrived while there is room round the target, or the crowd freezes into a long tail (a user's
	// video). In a dead-end corridor, though, the queue does count, so nobody stands pushing for ever.
	{
		struct Case { const char* name; bool corridor; };
		for (const Case& cs : { Case{ "open room behind a gap", false }, Case{ "dead-end corridor", true } })
		{
			System s; s.ResizeMap(60, 40, 16.f, 0.f, 0.f);
			float tx, ty;
			if (!cs.corridor) { Wall(s.map, 30, 0, 30, 17); Wall(s.map, 30, 22, 30, 39); tx = 200.f; ty = 320.f; }
			else { Wall(s.map, 0, 17, 39, 17); Wall(s.map, 0, 21, 39, 21); Wall(s.map, 0, 18, 0, 20); tx = 40.f; ty = 312.f; }
			const int N = 60; const float pr = 8.f, rad = 6.f;
			std::vector<Vec2> u;
			for (int i = 0; i < N; ++i) u.push_back({ 640.f + (float)(i % 6) * 20.f, 230.f + (float)(i / 6) * 18.f });
			std::vector<char> reached;
			for (int step = 0; step < 3000; ++step)
			{
				s.Update();
				s.crowd.Clear();
				for (int i = 0; i < N; ++i) { Agent a; a.id = i + 1; a.x = u[i].x; a.y = u[i].y; a.r = pr; a.pathR = rad; s.crowd.Add(a); }
				s.crowd.Rebuild();
				reached = s.CrowdReached(tx, ty, 99, 64.f);
				for (int i = 0; i < N; ++i)
				{
					const Agent* self = s.crowd.Find(i + 1);
					if (reached[(std::size_t)(self - s.crowd.agents.data())]) continue; // stops
					Sample m = s.Query(u[i].x, u[i].y, tx, ty, rad, 99);
					if (!m.reachable) continue;
					ApplyCrowd(s.map, rad, u[i].x, u[i].y, m, s.crowd.Separation(*self));
					u[i].x += m.vec.x * 2.f; u[i].y += m.vec.y * 2.f;
				}
			}
			int arrived = 0; float tail = 0.f;
			for (int i = 0; i < N; ++i)
			{
				arrived += reached[(std::size_t)(s.crowd.Find(i + 1) - s.crowd.agents.data())];
				tail = (std::max)(tail, s.Query(u[i].x, u[i].y, tx, ty, rad, 99).distance);
			}
			char msg[200];
			if (!cs.corridor)
			{
				std::snprintf(msg, sizeof msg, "%s: the crowd gathers round the target instead of stopping in a tail (farthest %.0f px by path, the gap is 280 px away; %d of %d arrived)", cs.name, tail, arrived, N);
				CHECK(tail < 180.f && arrived == N, msg);
			}
			else
			{
				std::snprintf(msg, sizeof msg, "%s: the queue counts as arrived (%d of %d, farthest %.0f px)", cs.name, arrived, N, tail);
				CHECK(arrived == N, msg);
			}
		}
	}

	// A crowd arriving at the player in the open on a user's level (40 x 23 cells of 32 px): the ones at the back
	// that cannot get any closer past the others must settle (count as arrived and stop), not push and turn back
	// and forth for ever.
	{
		static const char* const level[] = {
			"........#####....#........##.......##...",
			"........####.....#........#.........##..",
			".................#.......##..........###",
			".................#.......#..............",
			"................##......................",
			".......#.......##.......................",
			".......###..####........................",
			".........####................######.....",
			"..........................####....###...",
			".........................##.........##..",
			"........................##...........##.",
			".......................##.............##",
			"......................##...............#",
			".....................##.................",
			".....................#..................",
			"....................##..................",
			"....................#...................",
			"....................##..................",
			".....................##................#",
			"......................###....#........##",
			"........................#######......##.",
			"..............................##...###..",
			"........................................",
		};
		struct Result { int arrived = 0, shaking = 0, farSide = 0; float mean = 0.f; double ms = 0.0; };
		const auto run = [&](int N, float spreading, std::size_t cellsPerFrame, float maxR = 10.f, float minR = -1.f) {
			System s; s.ResizeMap(40, 23, 32.f, 0.f, 0.f);
			s.crowdCost = spreading; s.cellsPerFrame = cellsPerFrame;
			for (int y = 0; y < 23; ++y) for (int x = 0; x < 40; ++x) if (level[y][x] == '#') Wall(s.map, x, y, x, y);
			const float tx = 432.f, ty = 368.f, rad = 11.f;
			std::vector<Vec2> u, prev((std::size_t)N);
			std::vector<int> flips((std::size_t)N, 0);
			for (int i = 0; i < N; ++i) u.push_back({ 960.f + (float)(i % 13) * 22.f, 100.f + (float)(i / 13) * 14.f });
			std::vector<char> reached;
			const auto t0 = std::chrono::steady_clock::now();
			for (int step = 0; step < 3000; ++step)
			{
				s.Update();
				s.crowd.Clear();
				for (int i = 0; i < N; ++i) { Agent a; a.id = i + 1; a.x = u[i].x; a.y = u[i].y; a.r = maxR; a.rMin = minR; a.pathR = rad; s.crowd.Add(a); }
				s.crowd.Rebuild();
				s.UpdateSpacing();
				reached = s.CrowdReached(tx, ty, 99, 64.f);
				for (int i = 0; i < N; ++i)
				{
					const Agent* self = s.crowd.Find(i + 1);
					if (reached[(std::size_t)(self - s.crowd.agents.data())]) continue; // Stop
					Sample m = s.Query(u[i].x, u[i].y, tx, ty, rad, 99);
					if (!m.reachable) continue;
					ApplyCrowd(s.map, rad, u[i].x, u[i].y, m, s.crowd.Separation(*self));
					const float a = std::round(VecToFusionAngle(m.vec) / 11.25f) * 11.25f * 3.14159265f / 180.f; // 32 directions
					const Vec2 v = { std::cos(a), -std::sin(a) };
					if (step > 2000 && v.x * prev[(std::size_t)i].x + v.y * prev[(std::size_t)i].y < -0.5f) ++flips[(std::size_t)i];
					prev[(std::size_t)i] = v;
					const float nx = u[i].x + v.x * 2.f, ny = u[i].y + v.y * 2.f;
					if (!s.map.InBounds(s.map.CellX(nx), s.map.CellY(ny)) || s.map.obstacle[s.map.Index(s.map.CellX(nx), s.map.CellY(ny))]) continue;
					u[i] = { nx, ny };
				}
			}
			Result r;
			r.ms = Ms(t0) / 3000.0;
			for (int i = 0; i < N; ++i)
			{
				r.arrived += reached[(std::size_t)(s.crowd.Find(i + 1) - s.crowd.agents.data())];
				r.shaking += flips[(std::size_t)i] > 20;
				r.farSide += u[i].x < tx;
				r.mean += s.Query(u[i].x, u[i].y, tx, ty, rad, 99).distance / (float)N;
			}
			return r;
		};
		for (int N : { 30, 60, 100 })
		{
			const Result on = run(N, 6.f, 0), off = run(N, 0.f, 0), spread = run(N, 6.f, 300);
			char msg[220];
			std::snprintf(msg, sizeof msg, "%d enemies arriving at the player: all settle (%d arrived, %d still turning back and forth; without crowd spreading %d and %d)",
				N, on.arrived, on.shaking, off.arrived, off.shaking);
			CHECK(on.arrived == N && on.shaking == 0 && off.arrived == N && off.shaking == 0, msg);
			std::snprintf(msg, sizeof msg, "  and they spread round the player: %d on its far side, %.0f px away on average (without crowd spreading: %d, %.0f px)",
				on.farSide, on.mean, off.farSide, off.mean);
			CHECK(on.farSide >= 3 && off.farSide == 0 && on.mean <= off.mean, msg);
			std::snprintf(msg, sizeof msg, "  with path calculations spread over frames too (%d arrived, %d on the far side)", spread.arrived, spread.farSide);
			CHECK(spread.arrived == N && spread.shaking == 0 && spread.farSide >= 3, msg);
			printf("      time per frame for the whole crowd: %.3f ms with crowd spreading, %.3f ms without\n", on.ms, off.ms);
		}
		// Personal space 16 px that may squeeze to 8 px: the crowd packs in closer round the player
		for (int N : { 30, 100 })
		{
			const Result fixed = run(N, 6.f, 0, 16.f), squeeze = run(N, 6.f, 0, 16.f, 8.f);
			char msg[220];
			std::snprintf(msg, sizeof msg, "%d enemies with personal space 16 px, or 8 to 16 px: all settle (%d and %d arrived, %d and %d turning back and forth)",
				N, fixed.arrived, squeeze.arrived, fixed.shaking, squeeze.shaking);
			CHECK(fixed.arrived == N && squeeze.arrived == N && fixed.shaking == 0 && squeeze.shaking == 0, msg);
			std::snprintf(msg, sizeof msg, "  squeezing packs them closer: %.0f px from the player on average, %d on its far side (without: %.0f px, %d)",
				squeeze.mean, squeeze.farSide, fixed.mean, fixed.farSide);
			CHECK(squeeze.mean < fixed.mean * 0.95f, msg);
		}
	}

	// A player standing in a doorway (the level of a user's video): a channel from the right leads into a cave, which
	// has a second entrance at the bottom left, under an "A"-shaped wall. Enemies with personal space are made one
	// per frame at the far right and stop when they have reached the player (within 64 px), as in these events:
	//   Enemy has a clear path to Player: set direction to Direction(...), start;  otherwise: stop
	//   Enemy has reached Player (within 64 px): stop
	// The ones in front move on into the cave instead of blocking the doorway, and once the channel is jammed the
	// ones behind take the other entrance, instead of all queueing in one long tail.
	{
		static const char* const cave[] = {
			"........................................",
			"........................................",
			"..........##............................",
			".........##........................#....",
			"........##...........#.............##...",
			".......##............########.......#...",
			".......#......####..........###.....#...",
			"......##.....##...#...........##....#...",
			"......#......#....##...........#....#...",
			"......#......#.....#...........#....#...",
			".....##.....##.....#...........#....#...",
			".....#.....##......##..........#....#...",
			".....#.....##.......#..........#....#...",
			".....#.....#........##........##....#...",
			".....#....##.........##.......#.....#...",
			"....##....#...........##.....##.....#...",
			"....#....##.....##.....##...##......#...",
			".........#.....####.....#####.......#...",
			"..............##..#.....................",
			".............##...##....................",
			".............#.....##...................",
			"........................................",
			"........................................",
		};
		struct Result { int arrived = 0, shaking = 0, otherSide = 0; float farthest = 0.f; };
		const auto run = [&](int N, float spreading, float maxR, float minR) {
			System s; s.ResizeMap(40, 23, 32.f, 0.f, 0.f);
			s.crowdCost = spreading;
			for (int y = 0; y < 23; ++y) for (int x = 0; x < 40; ++x) if (cave[y][x] == '#') Wall(s.map, x, y, x, y);
			const float tx = 513.f, ty = 448.f, rad = 14.f;
			const int steps = 2500;
			std::vector<Vec2> u, prev((std::size_t)N);
			std::vector<int> flips((std::size_t)N, 0);
			std::vector<char> reached;
			for (int step = 0; step < steps; ++step)
			{
				if ((int)u.size() < N) { const int i = (int)u.size(); u.push_back({ 1074.f + (float)((i * 7) % 11 - 5), 403.f + (float)((i * 5) % 9 - 4) }); }
				const int n = (int)u.size();
				s.Update();
				s.crowd.Clear();
				for (int i = 0; i < n; ++i) { Agent a; a.id = i + 1; a.x = u[i].x; a.y = u[i].y; a.r = maxR; a.rMin = minR; a.pathR = rad; s.crowd.Add(a); }
				s.crowd.Rebuild();
				s.UpdateSpacing();
				const std::vector<char> all = s.CrowdReached(tx, ty, 99, 64.f);
				reached.assign((std::size_t)n, 0);
				for (int i = 0; i < n; ++i) reached[(std::size_t)i] = all[(std::size_t)(s.crowd.Find(i + 1) - s.crowd.agents.data())];
				for (int i = 0; i < n; ++i)
				{
					if (reached[(std::size_t)i]) continue; // Stop
					Sample m = s.Query(u[i].x, u[i].y, tx, ty, rad, 99);
					if (!m.Clear()) continue;              // Stop
					ApplyCrowd(s.map, rad, u[i].x, u[i].y, m, s.crowd.Separation(*s.crowd.Find(i + 1)));
					const float a = std::round(VecToFusionAngle(m.vec) / 11.25f) * 11.25f * 3.14159265f / 180.f; // 32 directions
					const Vec2 v = { std::cos(a), -std::sin(a) };
					if (step > steps - 1000 && v.x * prev[(std::size_t)i].x + v.y * prev[(std::size_t)i].y < -0.5f) ++flips[(std::size_t)i];
					prev[(std::size_t)i] = v;
					const float nx = u[i].x + v.x * 2.f, ny = u[i].y + v.y * 2.f;
					if (!s.map.InBounds(s.map.CellX(nx), s.map.CellY(ny)) || s.map.obstacle[s.map.Index(s.map.CellX(nx), s.map.CellY(ny))]) continue;
					u[i] = { nx, ny };
				}
			}
			Result r;
			for (int i = 0; i < N; ++i)
			{
				r.arrived += reached[(std::size_t)i];
				r.shaking += flips[(std::size_t)i] > 20;
				r.otherSide += u[i].x < tx - 20.f;
				r.farthest = (std::max)(r.farthest, s.Query(u[i].x, u[i].y, tx, ty, rad, 99).distance);
			}
			return r;
		};
		for (const Vec2 space : { Vec2{ 5.f, 5.f }, Vec2{ 8.f, 16.f } })
		{
			const Result on = run(300, 6.f, space.y, space.x), off = run(300, 0.f, space.y, space.x);
			char msg[260];
			std::snprintf(msg, sizeof msg, "300 enemies, personal space %.0f to %.0f px, player in a doorway: all arrive (%d), none turning back and forth (%d)",
				space.x, space.y, on.arrived, on.shaking);
			CHECK(on.arrived == 300 && on.shaking == 0, msg);
			std::snprintf(msg, sizeof msg, "  %d come in by the other entrance, the farthest is %.0f px from the player (without crowd spreading: %d, %.0f px)",
				on.otherSide, on.farthest, off.otherSide, off.farthest);
			CHECK(on.otherSide >= 30 && on.otherSide >= off.otherSide + 20, msg);
		}

		// The same level with large enemies made in the room on the right (another video of the same user): they leave
		// it at the top left and crowd past the end of the cave's roof. Pressed against the wall there, they stand in
		// cells too close to it for their size, and were sent to the nearest cell they could use, which can be inside
		// the cave, on the other side of the wall; with no collisions in the game they walked straight through it.
		// Here walls do not stop them either; none may step into one, with small cells and with large ones.
		for (const Vec2 sizes : { Vec2{ 8.f, 28.f }, Vec2{ 16.f, 24.f } })
		{
			const int k = (int)(32.f / sizes.x);
			System s; s.ResizeMap(40 * k, 23 * k, sizes.x, 0.f, 0.f);
			for (int y = 0; y < 23; ++y) for (int x = 0; x < 40; ++x) if (cave[y][x] == '#') Wall(s.map, x * k, y * k, x * k + k - 1, y * k + k - 1);
			const float tx = 513.f, ty = 448.f, rad = sizes.y;
			const int N = 300;
			std::vector<Vec2> u;
			std::vector<char> inWall((std::size_t)N, 0);
			int entries = 0;
			for (int step = 0; step < 1000; ++step)
			{
				if ((int)u.size() < N) { const int i = (int)u.size(); u.push_back({ 818.f + (float)((i * 7) % 11 - 5), 330.f + (float)((i * 5) % 9 - 4) }); }
				const int n = (int)u.size();
				s.Update();
				s.crowd.Clear();
				for (int i = 0; i < n; ++i) { Agent a; a.id = i + 1; a.x = u[i].x; a.y = u[i].y; a.r = 5.f; a.rMin = 5.f; a.pathR = rad; s.crowd.Add(a); }
				s.crowd.Rebuild();
				s.UpdateSpacing();
				const std::vector<char> all = s.CrowdReached(tx, ty, 99, 64.f);
				for (int i = 0; i < n; ++i)
				{
					if (all[(std::size_t)(s.crowd.Find(i + 1) - s.crowd.agents.data())]) continue;
					Sample m = s.Query(u[i].x, u[i].y, tx, ty, rad, 99);
					if (!m.Clear()) continue;
					ApplyCrowd(s.map, rad, u[i].x, u[i].y, m, s.crowd.Separation(*s.crowd.Find(i + 1)));
					const float a = std::round(VecToFusionAngle(m.vec) / 11.25f) * 11.25f * 3.14159265f / 180.f;
					u[i] = { u[i].x + std::cos(a) * 2.f, u[i].y - std::sin(a) * 2.f };
					const int bx = (int)std::floor(u[i].x / 32.f), by = (int)std::floor(u[i].y / 32.f);
					const bool in = bx >= 0 && by >= 0 && bx < 40 && by < 23 && cave[by][bx] == '#';
					entries += in && !inWall[(std::size_t)i];
					inWall[(std::size_t)i] = in;
				}
			}
			char msg[200];
			std::snprintf(msg, sizeof msg, "300 large enemies (path radius %.0f px, cells of %.0f px) crowding along a wall, nothing stopping them: none walks into it (%d did)",
				rad, sizes.x, entries);
			CHECK(entries == 0, msg);
		}
	}

	// Personal space that gives way: objects standing pressed together squeeze (here down to their minimum), one that
	// keeps moving keeps its full space, and once apart they grow back slowly
	{
		System s; s.ResizeMap(20, 20, 32.f, 0.f, 0.f);
		float moverX = 400.f;
		const auto frame = [&](bool apart) {
			s.Update();
			s.crowd.Clear();
			Agent a; a.r = 16.f; a.rMin = 8.f; a.pathR = 8.f;
			a.id = 1; a.x = 100.f; a.y = 100.f; s.crowd.Add(a);
			a.id = 2; a.x = apart ? 200.f : 112.f; a.y = 100.f; s.crowd.Add(a);
			moverX -= 2.f; a.id = 3; a.x = moverX; a.y = 400.f; s.crowd.Add(a); // alone, moving
			a.id = 4; a.x = 600.f; a.y = 300.f; a.rMin = -1.f; s.crowd.Add(a);  // no minimum, touching nobody
			a.id = 5; a.x = 615.f; a.y = 300.f; s.crowd.Add(a);                // no minimum, touching 4
			s.crowd.Rebuild();
			s.UpdateSpacing();
		};
		for (int t = 0; t < 10; ++t) frame(false);
		const float early = s.crowd.Find(1)->r;
		for (int t = 0; t < 60; ++t) frame(false);
		const float r1 = s.crowd.Find(1)->r, r2 = s.crowd.Find(2)->r, r3 = s.crowd.Find(3)->r, r5 = s.crowd.Find(5)->r;
		CHECK(early == 16.f && r1 == 8.f && r2 == 8.f && r3 == 16.f && r5 == 16.f,
			"objects standing touching squeeze to their minimum after a while; a moving one and ones without a minimum keep their space");
		for (int t = 0; t < 30; ++t) frame(true);
		const float growing = s.crowd.Find(1)->r;
		for (int t = 0; t < 120; ++t) frame(true);
		CHECK(growing > 8.f && growing < 16.f && s.crowd.Find(1)->r == 16.f, "once apart they grow back to their full space, slowly");
	}

	// ---- A target standing against a wall, where a big mover's middle cannot go -----------------------------------
	// (Found in a game: the player hugged a wall, so its spot was too close to the wall for the enemies' size; they
	// saw no clear path and stopped, though they could have touched the player.)
	{
		System s; s.ResizeMap(60, 40, 16.f, 0.f, 0.f);
		Wall(s.map, 0, 0, 0, 39);                    // the left wall
		Wall(s.map, 30, 10, 59, 10);                  // a wall with a target behind it
		const float R = 20.f;                         // the enemy's radius: its middle keeps 20 px off walls
		const float px = 16.f + 6.f, py = 300.f;      // the player's hotspot 6 px from the left wall
		const Sample before = s.Query(500.f, 400.f, px, py, R);
		CHECK(before.reachable && before.Clear(), "a target against a wall counts as reachable for a mover that can touch it");
		float ex = 500.f, ey = 400.f;
		for (int i = 0; i < 400; ++i) { const Sample a = s.Query(ex, ey, px, py, R); if (a.atTarget) break; ex += a.vec.x * 3.f; ey += a.vec.y * 3.f; }
		CHECK(std::hypot(px - ex, py - ey) <= R + 16.f, "and the mover goes right up to it");
		// But not through a wall: a target just behind the thin wall is still out of reach from this side
		const Sample behind = s.Query(500.f, 400.f, 700.f, 10.f * 16.f - 4.f, R);
		CHECK(!behind.Clear() || behind.distance > 200.f, "a target on the other side of a wall is not counted as touched through it");
		// Nor deep inside a gap far too narrow for the mover
		Wall(s.map, 40, 20, 59, 22); Wall(s.map, 40, 24, 59, 26); // a 1-cell corridor from x = 40 to the right edge
		const Sample deep = s.Query(300.f, 300.f, 58.f * 16.f, 23.5f * 16.f, R);
		CHECK(!deep.Clear(), "a target deep in a gap too narrow for the mover still has no clear path");
	}

	// ---- Destination precision next to a wall: the path must not lead round to the wall's other side ---------------
	// (Found in a game: with precision 4 the player in a corner above a wall was grouped into a block whose middle was
	// in the wall, nearer its underside, so every enemy, even those above it, was led round underneath.)
	{
		int under = 0, tried = 0;
		for (int prec : { 4, 6 })
			for (int shift = 0; shift < 8; ++shift)
			{
				System s; s.ResizeMap(80, 45, 16.f, 0.f, 0.f); s.precision = prec;
				const int wr = 20 + shift;
				Wall(s.map, 35 + shift, 3, 36 + shift, 44);   // a vertical wall
				Wall(s.map, 10, wr, 67, wr + 1);              // and a horizontal one crossing it
				const float px = (37 + shift) * 16.f + 16.f, py = wr * 16.f - 16.f; // the player in the corner above
				float x = 1100.f, y = 80.f;
				bool wentUnder = false;
				for (int i = 0; i < 1500; ++i)
				{
					s.Update();
					const Sample m = s.Query(x, y, px, py, 11.3f, 1);
					if (!m.reachable) break;
					x += m.vec.x * 2.f; y += m.vec.y * 2.f;
					wentUnder = wentUnder || y > (wr + 2) * 16.f;
					if (std::hypot(x - px, y - py) < 30.f) break;
				}
				++tried; under += wentUnder;
			}
		printf("      precision 4 and 6, player in a corner above a wall: led round underneath in %d of %d placements\n", under, tried);
		CHECK(under == 0, "with destination precision, a target against a wall is approached from its own side");
	}

	// ---- A target standing on top of a wall, in a cell the wall only clips ---------------------------------------
	// (Found in a game: the player stood on a wall, its hotspot a few pixels above it but in a cell the wall touches,
	// so counted as wall. The free cell found next to it was not the nearest one, but one two columns over, just out of
	// reach: every enemy saw no clear path and stopped. They must see one wherever the player stands along the wall.)
	{
		System s; s.ResizeMap(80, 45, 16.f, 0.f, 0.f);
		s.map.AddObjectCells(s.map.RectToCells(603.f, 90.f, 635.f, 714.f), +1);  // a vertical wall
		s.map.AddObjectCells(s.map.RectToCells(187.f, 378.f, 1083.f, 410.f), +1); // the wall the player stands on (top at 378)
		const float R = 11.3f; // a 32 x 32 enemy at the default size
		int notClear = 0, asked = 0;
		for (float px = 660.f; px <= 1070.f; px += 10.f)
			for (float py = 360.f; py <= 377.f; py += 1.f)
			{
				Sample q;
				for (int k = 0; k < 20 && !q.reachable; ++k) { s.Update(); q = s.Query(800.f, 550.f, px, py, R, 1); }
				++asked;
				notClear += !q.Clear();
			}
		// The same with the player as one of several destinations (DirectionToNearest)
		int notClearNearest = 0;
		for (float px = 660.f; px <= 1070.f; px += 10.f)
			for (float py = 360.f; py <= 377.f; py += 1.f)
			{
				const std::vector<Target> players = { { 7, px, py } };
				Sample q;
				for (int k = 0; k < 20 && !q.reachable; ++k) { s.Update(); q = s.QueryNearest(800.f, 550.f, R, 3, players); }
				notClearNearest += !q.Clear();
			}
		CHECK(notClearNearest == 0, "and so is it as one of several destinations");
		printf("      player standing on a wall: no clear path for %d of %d spots\n", notClear, asked);
		CHECK(notClear == 0, "a target standing right on top of a wall is reachable from below, round the wall's end");
		// Nearest means nearest: of the free cells round a wall cell, the one straight above, not one off to the side
		int cx = 50, cy = 23;
		CHECK(NearestCell(s.map, cx, cy, 5, [&](int i) { return !s.map.BlockedFor(i, 16.f); }, true) && cx == 50 && cy == 21,
		      "the nearest free cell is the nearest one, not the first one found on its ring");
	}

	// ---- "Limit path calculations" set far too low for the map: a path still gets finished --------------------------
	// (Found in a game: a limit of 1 cell per frame on a map of about a million cells. A path would have taken hours,
	// so the enemy never got a direction while the player walked about and new paths piled up.)
	{
		System s; s.ResizeMap(400, 200, 4.f, 0.f, 0.f); // 80,000 cells
		Wall(s.map, 200, 0, 201, 150);                   // a wall to go round
		s.cellsPerFrame = 1;
		float ex = 100.f, ey = 100.f, px = 1300.f, py = 100.f;
		int firstDirection = -1, frames = 0;
		for (; frames < 2000; ++frames)
		{
			s.Update();
			py = 100.f + (float)(frames % 400);            // the player keeps walking up and down
			const Sample a = s.Query(ex, ey, px, py, 6.f);
			if (a.reachable && firstDirection < 0) firstDirection = frames;
			ex += a.vec.x * 4.f; ey += a.vec.y * 4.f;
			if (std::hypot(px - ex, py - ey) < 20.f) break;
		}
		printf("      limit of 1 cell per frame on 80,000 cells: first direction after %d frames, caught the player after %d\n", firstDirection, frames);
		CHECK(firstDirection >= 0 && firstDirection <= 40, "with a limit far too low for the map, a path is still ready within about half a second");
		CHECK(frames < 2000, "and the enemy goes round the wall and catches the moving player");
	}

	// ---- Reading obstacles in blocks (as backdrops are read) ------------------------------------------------------------
	{
		// A picture of walls, and a test that says whether a rectangle touches one, like Fusion's backdrop test
		const int W = 700, H = 500;
		std::vector<std::uint8_t> wall((std::size_t)W * H, 0);
		std::uint32_t seed = 12345;
		auto rnd = [&](int n) { seed = seed * 1664525u + 1013904223u; return (int)((seed >> 8) % (std::uint32_t)n); };
		long tests = 0;
		auto touches = [&](int x, int y, int w, int h) {
			++tests;
			for (int py = (std::max)(y, 0); py < (std::min)(y + h, H); ++py)
				for (int px = (std::max)(x, 0); px < (std::min)(x + w, W); ++px)
					if (wall[(std::size_t)py * W + px]) return true;
			return false;
		};
		int wrong = 0;
		long blockTests = 0, cellTests = 0;
		for (int round = 0; round < 40; ++round)
		{
			std::fill(wall.begin(), wall.end(), (std::uint8_t)0);
			const int pieces = round % 4 == 0 ? 0 : rnd(30);
			for (int k = 0; k < pieces; ++k)
			{
				const int x = rnd(W), y = rnd(H), w = 1 + rnd(round % 3 == 0 ? 3 : 120), h = 1 + rnd(round % 3 == 0 ? 3 : 120);
				for (int py = y; py < (std::min)(y + h, H); ++py) for (int px = x; px < (std::min)(x + w, W); ++px) wall[(std::size_t)py * W + px] = 1;
			}
			Map m;
			const float cell = (float)(4 + rnd(30));
			m.Resize(1 + (int)(W / cell), 1 + (int)(H / cell), cell, (float)(rnd(20) - 10), (float)(rnd(20) - 10));
			const int inset = round % 2 ? (int)cell / 4 : 0;
			CellRect r; r.cx0 = rnd(4); r.cy0 = rnd(4); r.cx1 = m.width - 1 - rnd(4); r.cy1 = m.height - 1 - rnd(4);
			std::set<int> found, expected;
			tests = 0;
			FindObstacleCells(m, r, inset, touches, [&](int cx, int cy) { found.insert(m.Index(cx, cy)); });
			blockTests += tests;
			tests = 0;
			const int size = (int)cell - 2 * inset;
			for (int cy = r.cy0; cy <= r.cy1; ++cy)
				for (int cx = r.cx0; cx <= r.cx1; ++cx)
					if (touches((int)(m.originX + cx * m.cellSize) + inset, (int)(m.originY + cy * m.cellSize) + inset, size, size))
						expected.insert(m.Index(cx, cy));
			cellTests += tests;
			if (found != expected) ++wrong;
		}
		printf("      reading obstacles in blocks: %ld tests instead of %ld one per cell\n", blockTests, cellTests);
		CHECK(wrong == 0, "reading obstacles in blocks finds exactly the cells a test per cell finds");
		CHECK(blockTests * 3 < cellTests, "and needs far fewer tests on a mostly open map");
	}

	// ---- Obstacles from another object's collision mask ---------------------------------------------------------------
	{
		// A mask like Fusion's: 1 bit per pixel in 16-bit words (low byte first), the leftmost pixel in the top bit
		struct TestMask
		{
			int w, h, rowBytes; std::vector<std::uint8_t> bits;
			TestMask(int w_, int h_) : w(w_), h(h_), rowBytes(((w_ + 15) / 16) * 2 + 2), bits((std::size_t)rowBytes * h_, 0) {} // (a spare word per row)
			void Clear() { std::fill(bits.begin(), bits.end(), (std::uint8_t)0); }
			void Set(int x, int y)
			{
				const std::size_t word = (std::size_t)y * rowBytes + (std::size_t)(x >> 4) * 2;
				const unsigned v = 0x8000u >> (x & 15);
				bits[word] |= (std::uint8_t)(v & 0xFF); bits[word + 1] |= (std::uint8_t)(v >> 8);
			}
			void Block(int x0, int y0, int bw, int bh) { for (int y = y0; y < y0 + bh; ++y) for (int x = x0; x < x0 + bw; ++x) if (x >= 0 && y >= 0 && x < w && y < h) Set(x, y); }
			MaskView View() const { MaskView v; v.bits = bits.data(); v.width = w; v.height = h; v.rowBytes = rowBytes; return v; }
		};
		// The cells the solid pixels are in, worked out pixel by pixel
		auto expected = [](const Map& m, const TestMask& k, float left, float top) {
			std::set<int> cells;
			for (int y = 0; y < k.h; ++y)
				for (int x = 0; x < k.w; ++x)
				{
					const std::size_t word = (std::size_t)y * k.rowBytes + (std::size_t)(x >> 4) * 2;
					const unsigned v = (unsigned)k.bits[word] | ((unsigned)k.bits[word + 1] << 8);
					if (!(v & (0x8000u >> (x & 15)))) continue;
					const int cx = m.CellX(left + x + 0.5f), cy = m.CellY(top + y + 0.5f);
					if (m.InBounds(cx, cy)) cells.insert(m.Index(cx, cy));
				}
			return cells;
		};
		auto onMap = [](const Map& m) {
			std::set<int> cells;
			for (int i = 0; i < (int)m.CellCount(); ++i) if (m.objectCount[(std::size_t)i]) cells.insert(i);
			return cells;
		};

		// A 16 x 16 block moving down 2 px per frame inside a 100 x 90 mask, wrapping round at the bottom (the mask
		// is drawn again every frame, as a tile map or a canvas would)
		System s; s.ResizeMap(40, 30, 16.f, 0.f, 0.f);
		TestMask k(100, 90);
		MaskObstacle o;
		int wrong = 0, changes = 0;
		for (int frame = 0; frame < 120; ++frame)
		{
			k.Clear();
			const int by = (frame * 2) % 90;
			k.Block(37, by, 16, 16);
			k.Block(37, by - 90, 16, 16); // (the part that wrapped round to the top)
			changes += UpdateMaskObstacle(s.map, o, k.View(), 103.f, 61.f) ? 1 : 0;
			s.map.Refresh();
			if (onMap(s.map) != expected(s.map, k, 103.f, 61.f)) ++wrong;
		}
		printf("      a block moving down 2 px a frame: the cells changed in %d of 120 frames, wrong in %d\n", changes, wrong);
		CHECK(wrong == 0, "a moving block in another object's mask: exactly the cells it is in are obstacles, every frame");
		CHECK(changes > 10 && changes < 120, "and the map changes only when the block moves into other cells");
		const std::uint32_t version = s.map.version;
		CHECK(!UpdateMaskObstacle(s.map, o, k.View(), 103.f, 61.f) && (s.map.Refresh(), s.map.version == version), "an unchanged mask changes nothing");

		// The object itself moves (the mask stays the same)
		UpdateMaskObstacle(s.map, o, k.View(), 300.5f, 200.f); s.map.Refresh();
		CHECK(onMap(s.map) == expected(s.map, k, 300.5f, 200.f), "when the object moves, its solid pixels go with it");

		// Only the solid pixels count, not the mask's rectangle; a single pixel is enough for a cell
		k.Clear(); k.Set(0, 0); k.Set(99, 89);
		UpdateMaskObstacle(s.map, o, k.View(), 0.f, 0.f); s.map.Refresh();
		CHECK(s.map.ObstacleCount() == 2 && s.map.objectCount[(std::size_t)s.map.Index(0, 0)] && s.map.objectCount[(std::size_t)s.map.Index(6, 5)],
			"an empty mask with two solid pixels makes only their two cells obstacles");

		// Another obstacle in the same cells stays when this one leaves
		Wall(s.map, 0, 0, 0, 0);
		k.Clear();
		UpdateMaskObstacle(s.map, o, k.View(), 0.f, 0.f); s.map.Refresh();
		CHECK(s.map.ObstacleCount() == 1 && s.map.objectCount[0] == 1, "an obstacle added another way stays where the mask's pixel was");
		s.map.ClearObstacles();

		// Partly or wholly outside the map, and at another cell size
		k.Clear(); k.Block(0, 0, 100, 90);
		MaskObstacle edge;
		UpdateMaskObstacle(s.map, edge, k.View(), 600.f, -40.f); s.map.Refresh();
		CHECK(onMap(s.map) == expected(s.map, k, 600.f, -40.f), "a mask over the edge of the map: only the part on the map counts");
		MaskObstacle away;
		UpdateMaskObstacle(s.map, away, k.View(), -5000.f, NaN);
		CHECK(away.cells.empty(), "a mask off the map, or at a position that is not a number, covers no cells");
		s.SetCellSize(10.f);
		ReapplyMaskObstacle(s.map, edge); s.map.Refresh();
		CHECK(onMap(s.map) == expected(s.map, k, 600.f, -40.f), "at another cell size the mask is put back from where it last was");
		ForgetMaskObstacle(s.map, edge); s.map.Refresh();
		CHECK(s.map.ObstacleCount() == 0, "and removing it leaves no obstacle behind");

		// The other ways a mask can be written (leftmost pixel in the lowest bit, solid pixels clear): the same cells
		{
			const auto word = [](bool msb, bool set) {
				unsigned v = 0;
				for (const int x : { 0, 1, 2, 5 }) v |= msb ? 0x8000u >> x : 1u << x;
				return (std::uint16_t)(set ? v : ~v);
			};
			int bad = 0;
			TestMask p(83, 40);
			p.Block(3, 5, 9, 9); p.Block(31, 0, 34, 3); p.Set(82, 39); p.Set(16, 20);
			for (const bool msb : { true, false })
				for (const bool set : { true, false })
				{
					bool gotMsb = !msb, gotSet = !set;
					if (!ReadMaskLayout(word(msb, set), gotMsb, gotSet) || gotMsb != msb || gotSet != set) ++bad;
					TestMask q = p;
					for (int y = 0; y < p.h; ++y)
						for (int w = 0; w < p.rowBytes / 2; ++w)
						{
							const std::size_t at = (std::size_t)y * p.rowBytes + (std::size_t)w * 2;
							const unsigned v = (unsigned)p.bits[at] | ((unsigned)p.bits[at + 1] << 8);
							unsigned r = v;
							if (!msb) { r = 0; for (int b = 0; b < 16; ++b) if (v & (1u << b)) r |= 0x8000u >> b; }
							if (!set) r ^= 0xFFFFu;
							q.bits[at] = (std::uint8_t)(r & 0xFF); q.bits[at + 1] = (std::uint8_t)(r >> 8);
						}
					MaskView v = q.View(); v.msbFirst = msb; v.setIsSolid = set;
					System t; t.ResizeMap(30, 20, 7.f, 0.f, 0.f);
					MaskObstacle a;
					UpdateMaskObstacle(t.map, a, v, 11.f, 4.f); t.map.Refresh();
					if (onMap(t.map) != expected(t.map, p, 11.f, 4.f)) ++bad;
					t.map.ClearObstacles(); ReapplyMaskObstacle(t.map, a); t.map.Refresh(); // (from the copy it keeps)
					if (onMap(t.map) != expected(t.map, p, 11.f, 4.f)) ++bad;
				}
			CHECK(bad == 0, "a mask written in any of the four ways gives the same cells");
			bool msb = true, set = true;
			CHECK(!ReadMaskLayout(0, msb, set) && !ReadMaskLayout(0xFFFF, msb, set) && !ReadMaskLayout(0x1234, msb, set) && msb && set, "an answer that makes no sense changes nothing");
		}

		// Random masks at random positions and cell sizes that are no whole number: the same as pixel by pixel
		{
			std::mt19937 r(5);
			int bad = 0;
			for (int n = 0; n < 6000; ++n)
			{
				TestMask q(1 + (int)(r() % 200), 1 + (int)(r() % 60));
				const int kind = (int)(r() % 3);
				for (std::uint8_t& b : q.bits) b = (std::uint8_t)(kind == 0 ? (r() % 40 ? 0u : 1u << (r() % 8)) : kind == 1 ? r() & 0xFFu : 0xFFu);
				Map m;
				m.Resize(1 + (int)(r() % 30), 1 + (int)(r() % 20), 2.f + (float)(r() % 300) / 10.f, (float)(r() % 100) - 49.7f, (float)(r() % 100) - 50.f);
				const float left = (float)(r() % 400) - 200.f + (float)(r() % 4) * 0.25f, top = (float)(r() % 200) - 100.f + (float)(r() % 4) * 0.25f;
				std::vector<int> cells;
				MaskCells(m, q.View(), left, top, cells);
				const std::set<int> right = expected(m, q, left, top);
				if (cells != std::vector<int>(right.begin(), right.end())) ++bad;
			}
			CHECK(bad == 0, "6000 random masks: exactly the cells found pixel by pixel, each once and in order");
		}

		// A mask the size of a big tile map, checked again every frame while nothing changes
		s.ResizeMap(250, 250, 16.f, 0.f, 0.f);
		TestMask big(4000, 4000);
		for (int t = 0; t < 4000; t += 32) big.Block(t, 0, 16, 4000);  // walls every other tile
		MaskObstacle map;
		auto t0 = std::chrono::steady_clock::now();
		UpdateMaskObstacle(s.map, map, big.View(), 0.f, 0.f);
		const double first = Ms(t0);
		t0 = std::chrono::steady_clock::now();
		for (int i = 0; i < 10; ++i) UpdateMaskObstacle(s.map, map, big.View(), 0.f, 0.f);
		printf("      a 4000 x 4000 px mask: %.1f ms to read, %.2f ms to check when unchanged\n", first, Ms(t0) / 10.0);
		CHECK(map.cells.size() == 125u * 250u, "a mask the size of a big tile map gives the cells of its walls");
	}

	// ---- The threats an object flees from ----
	{
		const auto alive = [](int) { return true; };
		const auto crowdOf = [](int n) { std::vector<Target> t; for (int i = 0; i < n; ++i) t.push_back({ 100 + i, 40.f + (float)(i % 40) * 20.f, 40.f + (float)(i / 40) * 40.f }); return t; };
		char msg[200];
		for (int n : { 1, 32, 33, 40, 60, 256, 257, 400 })
		{
			// The same threats every frame, as with "can see: flee" every frame: the set must settle at once
			std::vector<Target> known; const std::vector<Target> seen = crowdOf(n);
			int changes = 0; std::set<int> groups;
			for (int f = 0; f < 60; ++f) { changes += AddThreats(known, seen, 1, 50.f, 50.f, alive); groups.insert(ThreatGroup(known)); }
			std::snprintf(msg, sizeof msg, "%d threats, given again every frame: the set is made once (%d changes, %d groups, %d kept)", n, changes, (int)groups.size(), (int)known.size());
			CHECK(changes == 1 && groups.size() == 1 && known.size() == (std::min)((std::size_t)n, MaxThreats), msg);
		}
		// More than the most: the nearest are kept, and one more only comes in when it is clearly nearer
		std::vector<Target> known; const std::vector<Target> many = crowdOf(400);
		AddThreats(known, many, 1, 40.f, 40.f, alive);
		const auto has = [&](int id) { return std::any_of(known.begin(), known.end(), [&](const Target& t) { return t.id == id; }); };
		CHECK(has(100) && !has(499), "of 400 threats the nearest are kept");
		CHECK(!AddThreats(known, { Target{ 900, 2000.f, 2000.f } }, 1, 40.f, 40.f, alive) && !has(900), "a far threat does not push out a nearer one");
		CHECK(AddThreats(known, { Target{ 901, 45.f, 40.f } }, 1, 40.f, 40.f, alive) && has(901) && known.size() == MaxThreats, "a much nearer one comes in");
		// Threats that are gone
		known.clear();
		AddThreats(known, crowdOf(20), 1, 0.f, 0.f, alive);
		const auto gone = [](int id) { return id >= 900; };
		AddThreats(known, { Target{ 910, 5.f, 5.f } }, 1, 0.f, 0.f, gone);
		CHECK(known.size() == 21, "a few threats that are gone are kept: the object still runs from where they were");
		std::vector<Target> bullets; for (int i = 0; i < 15; ++i) bullets.push_back({ 920 + i, 5.f, 5.f });
		AddThreats(known, bullets, 1, 0.f, 0.f, gone);
		CHECK(known.size() == 16, "with more than 32, the ones that are gone are forgotten");
		known.clear();
		CHECK(!AddThreats(known, { Target{ 5, 1.f, 1.f } }, 5, 1.f, 1.f, alive) && known.empty(), "an object never flees from itself");
		known.clear();
		std::vector<Target> odd = crowdOf(300); odd[3].x = NaN; odd[7].y = Inf;
		AddThreats(known, odd, 1, NaN, 0.f, alive);
		CHECK(known.size() == MaxThreats, "positions that are not numbers do no harm");
		// Two objects told about the same threats in another order share one calculation
		std::vector<Target> a, b; const std::vector<Target> t = crowdOf(6);
		AddThreats(a, { t[0], t[1], t[2], t[3] }, 1, 0.f, 0.f, alive); AddThreats(a, { t[4], t[5] }, 1, 0.f, 0.f, alive);
		AddThreats(b, { t[4], t[5] }, 2, 0.f, 0.f, alive); AddThreats(b, { t[0], t[1], t[2], t[3] }, 2, 0.f, 0.f, alive);
		CHECK(ThreatGroup(a) == ThreatGroup(b), "the same threats, given in another order, are one group");
	}

	// ---- An object with personal space both by its own type and through a qualifier ----
	{
		Crowd once, twice;
		Agent a; a.id = 5; a.x = 100.f; a.y = 100.f; a.r = 14.f;
		Agent b; b.id = -9; b.x = 112.f; b.y = 100.f; b.r = 14.f;
		once.Add(a); once.Add(b); once.Rebuild();
		Agent bAgain = b; bAgain.r = 40.f;
		twice.Add(a); twice.Add(b); twice.Add(bAgain); twice.Add(a); twice.Rebuild();
		const Vec2 p = once.Separation(*once.Find(5)), q = twice.Separation(*twice.Find(5));
		CHECK(twice.agents.size() == 2 && twice.Find(-9)->r == 14.f, "an object added twice counts once, as it was added first");
		CHECK(p.x == q.x && p.y == q.y && p.x < 0.f, "and its neighbours are pushed as hard as by one");
		twice.Rebuild();
		CHECK(twice.agents.size() == 2, "and stays so");
	}

	// ---- Terrain of objects whose Fixed value is negative (after 32767 objects were created) ----
	{
		System s; s.ResizeMap(50, 50, 16.f, 0.f, 0.f);
		const int fixed = (int)((40000u << 16) | 5u);
		TerrainArea a; a.x0 = 0.f; a.y0 = 0.f; a.x1 = 100.f; a.y1 = 100.f; a.multiplier = 2.f; a.type = s.map.TerrainType("mud");
		s.map.SetTerrain(fixed, a);
		CHECK(fixed < 0 && s.map.PositionAreaCount() == 0, "an object with a negative Fixed value is not taken for an area given by position");
		const auto key = s.map.AddTerrainArea(a);
		CHECK(Map::IsPositionArea(key) && s.map.terrain.size() == 2 && s.map.PositionAreaCount() == 1, "the same rectangle by position is an area of its own");
		for (int i = 0; i < 1500; ++i) { a.x0 = (float)i; s.map.AddTerrainArea(a); }
		CHECK(s.map.terrain.count(fixed) == 1 && s.map.PositionAreaCount() == Map::MaxPositionAreas, "many areas by position never replace the object's");
		CHECK(!Map::IsPositionArea((std::numeric_limits<int>::min)()) && !Map::IsPositionArea(-1), "whatever its Fixed value");
		s.map.RemoveTerrain(fixed);
		CHECK(s.map.terrain.count(fixed) == 0, "and it is removed by its Fixed value");
	}

	// ---- A crowd on its way: the way round it is not worked out again for every step of the farthest one ----
	{
		System s; s.ResizeMap(240, 160, 16.f, 0.f, 0.f);
		std::vector<Vec2> u;
		unsigned seed = 3; const auto rnd = [&seed](float lo, float hi) { seed = seed * 1103515245u + 12345u; return lo + (hi - lo) * (float)((seed >> 16) & 0x7fff) / 32767.f; };
		for (int i = 0; i < 200; ++i) u.push_back({ rnd(50.f, 3790.f), rnd(50.f, 2510.f) });
		std::unordered_map<FieldKey, std::uint32_t, FieldKeyHash> before; int builds = 0; std::size_t most = 0; double mb = 0.0;
		for (int f = 0; f < 600; ++f)
		{
			s.crowd.Clear();
			for (int i = 0; i < 200; ++i) { Agent a; a.id = 100 + i; a.x = u[i].x; a.y = u[i].y; a.r = 14.f; a.rMin = 8.f; a.pathR = 10.f; s.crowd.Add(a); }
			s.crowd.Rebuild(); s.UpdateSpacing(); s.Update();
			const std::vector<char> reached = s.CrowdReached(1920.f, 1280.f, 7, 25.f);
			for (int i = 0; i < 200; ++i)
			{
				if (reached[i]) continue;
				Sample q = s.Query(u[i].x, u[i].y, 1920.f, 1280.f, 10.f, 7);
				ApplyCrowd(s.map, 10.f, u[i].x, u[i].y, q, s.crowd.Separation(*s.crowd.Find(100 + i)));
				u[i].x += q.vec.x * 2.f; u[i].y += q.vec.y * 2.f;
			}
			for (const auto& kv : s.fields) { std::uint32_t& b = before[kv.first]; builds += (int)(kv.second.builds - (kv.second.builds >= b ? b : 0)); b = kv.second.builds; }
			most = (std::max)(most, s.fields.size()); mb = (std::max)(mb, s.PathMemory() / 1048576.0);
		}
		char msg[200];
		std::snprintf(msg, sizeof msg, "200 enemies heading for one target: %d paths kept, %d calculations in 600 frames, %.1f MB", (int)most, builds, mb);
		CHECK(most <= 4 && builds <= 62 && mb < 5.0, msg);
	}

	// ---- Paths by the thousand: nothing is left behind of the ones forgotten ----
	{
		System s; s.ResizeMap(60, 40, 16.f, 0.f, 0.f); s.maxFields = 8;
		bool ok = true;
		for (int f = 0; f < 3000; ++f)
		{
			s.Update();
			ok = ok && FleeOne(s, 100.f, 100.f, 400.f, 300.f, 10.f, (float)(100 + f), 1.f).reachable;
			ok = ok && s.fields.size() <= 8;
		}
		s.Update();
		CHECK(ok && s.StandInCount() <= s.fields.size(), "3000 different safe distances: only as many stand-ins as paths");
	}

	// ---- The room round the destination, counted once per path, is what a fresh count gives ----
	{
		System s; s.ResizeMap(50, 40, 16.f, 0.f, 0.f);
		Wall(s.map, 20, 5, 20, 34); Wall(s.map, 5, 20, 30, 20);
		bool same = true;
		for (int round = 0; round < 3; ++round)
		{
			Field& f = *s.Acquire(200.f, 100.f, 10.f);
			for (float half : { 3.f, 1.f, 10.f, 200.f, 40.f, 5000.f, 7.f })
			{
				const std::vector<std::uint32_t>& got = f.CellsWithin(half);
				for (float d = 0.f; d <= half; d += 1.f)
				{
					std::uint32_t n = 0;
					for (std::size_t i = 0; i < f.dist.size(); ++i) n += f.Usable((int)i) && std::floor(f.length[i] * 2.f) <= d;
					same = same && n == got[(std::size_t)(std::min)(d, (float)(got.size() - 1))];
					if (d > 400.f) break;
				}
			}
			Wall(s.map, 30 + round, 0, 30 + round, 10); // (the map changes: worked out again, and counted again)
		}
		CHECK(same, "the table of the room near the destination is right, also after the map changed");
	}

	// ---- Tight spots: an enemy pushed into a pocket it does not quite fit in finds its way out, round corners ----
	{
		// Part of a level: blocks of 32 px that touch at their corners, with one-tile pockets between them (# = wall).
		// The enemies slide along the walls like physics objects, with a body of 14 x 16 px.
		const char* const level[] = {
			"..............",
			"..............",
			".......#......",
			".....#..#.#...",
			".......#..#...",
			"...####.#.....",
			"..............",
			"..............",
		};
		const int tw = 14, th = 8;
		const auto wallAt = [&](float x, float y) { return x < 0.f || y < 0.f || x >= tw * 32.f || y >= th * 32.f || level[(int)(y / 32.f)][(int)(x / 32.f)] == '#'; };
		const auto hits = [&](float x, float y) {
			for (int j = -1; j <= 1; ++j) for (int i2 = -1; i2 <= 1; ++i2) if (wallAt(x + i2 * 6.99f, y + j * 7.99f)) return true;
			return false;
		};
		int starts = 0, noPath = 0, stuck = 0;
		const float px = 60.f, py = 220.f;
		for (float cell : { 8.f, 16.f })
			for (float radius : { 6.f, 9.f, 11.3f, 16.f })
				for (float offset : { 0.f, 0.25f, 0.5f })
				{
					const float o = offset * cell;
					System s; s.ResizeMap((int)((tw * 32 + o) / cell + 0.99f), (int)((th * 32 + o) / cell + 0.99f), cell, -o, -o);
					for (int ty = 0; ty < th; ++ty)
						for (int tx = 0; tx < tw; ++tx)
							if (level[ty][tx] == '#') s.map.AddObjectCells(s.map.RectToCells(tx * 32.f, ty * 32.f, tx * 32.f + 32.f, ty * 32.f + 32.f), 1);
					for (float y = 12.f; y < th * 32.f; y += 8.f)
						for (float x = 12.f; x < tw * 32.f; x += 8.f)
						{
							if (hits(x, y)) continue;
							++starts;
							if (!s.Query(x, y, px, py, radius, 7).Clear()) { ++noPath; continue; }
							const Vec2 end = [&] {
								float ex = x, ey = y;
								for (int f = 0; f < 500 && std::hypot(ex - px, ey - py) > 30.f; ++f)
								{
									const Sample q = s.Query(ex, ey, px, py, radius, 7);
									if (!hits(ex + q.vec.x * 2.f, ey)) ex += q.vec.x * 2.f;
									if (!hits(ex, ey + q.vec.y * 2.f)) ey += q.vec.y * 2.f;
								}
								return Vec2{ ex, ey };
							}();
							if (std::hypot(end.x - px, end.y - py) > 30.f) ++stuck;
						}
				}
		char msg[200];
		std::snprintf(msg, sizeof msg, "from %d spots between blocks: %d without a path, %d get stuck", starts, noPath, stuck);
		CHECK(starts > 20000 && noPath == 0 && stuck == 0, msg);
	}
	{
		// A closed room with enough room for the object, and only a gap too narrow for it, stays closed
		System s; s.ResizeMap(40, 20, 16.f, 0.f, 0.f);
		Wall(s.map, 10, 0, 10, 8); Wall(s.map, 10, 10, 10, 19); // a gap of one cell
		CHECK(!s.Query(60.f, 150.f, 500.f, 150.f, 20.f).reachable, "a room whose only exit is too narrow has no path");
		const Sample inGap = s.Query(168.f, 152.f, 500.f, 150.f, 20.f);
		CHECK(inGap.Clear() && inGap.vec.x > 0.5f, "but an object standing in that gap is led out of it");
	}
	{
		// A whole maze too tight for a thousand objects: still quick
		System s; s.ResizeMap(240, 134, 16.f, 0.f, 0.f);
		for (int ty = 1; ty < 67; ty += 2) for (int tx = 1; tx < 90; tx += 2) Wall(s.map, tx * 2, ty * 2, tx * 2 + 1, ty * 2 + 1);
		int found = 0;
		const auto t0 = std::chrono::steady_clock::now();
		for (int f = 0; f < 10; ++f)
		{
			s.Update();
			for (int i2 = 0; i2 < 1000; ++i2) found += s.Query(16.f + 64.f * (i2 % 44), 16.f + 64.f * (i2 / 44), 3500.f, 1000.f + f * 16.f, 17.f, 7).reachable;
		}
		const double ms = Ms(t0) / 10.0;
		printf("      1000 objects in a maze too tight for them, target moving: %.2f ms per frame\n", ms);
		CHECK(found == 10000 && ms < 300.0, "1000 objects in a maze too tight for them all find the way out");
	}

	// ---- Bodies stuck against walls: a movement that cancels the whole step when the body touches a wall (Stop) ----
	{
		// Blocks and one-tile ways; an enemy of 14 x 16 px, pathfinder size 50%, from every free spot to several players.
		// It moves in Fusion's 32 directions. Everyone has to arrive.
		const char* const level[] = {
			"####################",
			"#..................#",
			"#..................#",
			"#...##......####...#",
			"#....##........#...#",
			"#......#.......#...#",
			"#....#..#.#.#..#...#",
			"#.......#..##..#...#",
			"#...####.#.........#",
			"#..................#",
			"#..................#",
			"####################",
		};
		const int tw = 20, th = 12;
		const auto hits = [&](float x, float y) {
			const float l = std::floor(x) - 7.f, t = std::floor(y) - 8.f;
			for (const float yy : { t, t + 8.f, t + 15.f }) for (const float xx : { l, l + 7.f, l + 13.f })
				if (level[(int)(yy / 32.f)][(int)(xx / 32.f)] == '#') return true;
			return false;
		};
		const auto stuckCount = [&](bool help, float cell, float speed, int& starts) {
			System s; s.ResizeMap((int)(tw * 32 / cell), (int)(th * 32 / cell), cell, 0.f, 0.f);
			for (int ty = 0; ty < th; ++ty)
				for (int tx = 0; tx < tw; ++tx)
					if (level[ty][tx] == '#') s.map.AddObjectCells(s.map.RectToCells(tx * 32.f, ty * 32.f, tx * 32.f + 32.f, ty * 32.f + 32.f), 1);
			const Vec2 players[] = { { 300.f, 300.f }, { 208.f, 208.f }, { 80.f, 80.f }, { 336.f, 240.f }, { 580.f, 100.f } };
			int stuck = 0, id = 0;
			for (const Vec2 player : players)
				for (float y0 = 40.f; y0 < th * 32 - 40.f; y0 += 7.f)
					for (float x0 = 40.f; x0 < tw * 32 - 40.f; x0 += 7.f)
					{
						if (hits(x0, y0)) continue;
						++starts; ++id;
						float x = x0, y = y0, dir = 0.f, leftX = x0, leftY = y0;
						int still = 0;
						while (still < 150)
						{
							s.Update();
							const float px = std::floor(x), py = std::floor(y);
							if (std::hypot(px - player.x, py - player.y) < 30.f) break;
							Sample q = s.Query(px, py, player.x, player.y, 5.3f, 7);
							if (help && q.reachable && !q.atTarget && s.unstick.Note(id, px, py, s.tick))
								s.unstick.Help(s.map, id, { px - 7.f, py - 8.f, px + 7.f, py + 8.f }, 32, s.tick, q);
							const float d = FormatDirection(q, 32);
							if (d >= 0.f) dir = d;
							const float angle = dir * 0.19634954f, nx = x + std::cos(angle) * speed, ny = y - std::sin(angle) * speed;
							if (!hits(nx, ny)) { x = nx; y = ny; }
							if (std::hypot(x - leftX, y - leftY) > 6.f) { leftX = x; leftY = y; still = 0; }
							else ++still;
						}
						if (still >= 150) ++stuck;
					}
			return stuck;
		};
		char msg[200];
		for (const float cell : { 8.f, 16.f })
			for (const float speed : { cell == 8.f ? 3.75f : 1.6f })
			{
				int starts = 0, again = 0;
				const int before = stuckCount(false, cell, speed, starts), after = stuckCount(true, cell, speed, again);
				std::snprintf(msg, sizeof msg, "cells of %.0f px, speed %.2f: from %d spots %d end stuck against a wall (%d without help)", cell, speed, starts, after, before);
				CHECK(after == 0 && before > 0, msg);
			}
	}
	{
		// Only objects that are stuck, and only where a wall is in the way, get another direction
		Map m; m.Resize(40, 40, 8.f, 0.f, 0.f);
		Wall(m, 0, 0, 39, 9); m.Refresh();
		Unsticker u;
		const Vec2 up{ std::cos(0.2f), -std::sin(0.2f) }; // along the wall above, and a little into it
		Sample q; q.reachable = true;
		bool helped = false;
		for (std::uint64_t t = 1; t <= 200; ++t) helped |= u.Note(1, 20.f + (float)t, 88.f, t);
		CHECK(!helped, "an object that gets on is never helped");
		for (std::uint64_t t = 1; t <= 20; ++t) helped = u.Note(2, 100.f, 88.f, t);
		q.vec = up; u.Help(m, 2, { 93.f, 80.f, 107.f, 96.f }, 32, 20, q);
		CHECK(helped && q.vec.y > 0.f && q.vec.x >= -1e-3f, "one stuck under a wall is led away from it");
		for (std::uint64_t t = 1; t <= 20; ++t) u.Note(3, 100.f, 200.f, t);
		q.vec = up; u.Help(m, 3, { 93.f, 192.f, 107.f, 208.f }, 32, 20, q);
		CHECK(q.vec.x == up.x && q.vec.y == up.y, "one standing still in the open keeps its direction");
		u.ForgetIdle(1000);
		CHECK(u.Count() == 0, "objects that stopped asking are forgotten");
	}

	printf(fails ? "\n%d FAILED\n" : "\nALL FEATURE TESTS PASSED\n", fails);
	return fails ? 1 : 0;
}
