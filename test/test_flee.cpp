// Crowd fleeing on a real level: a group of enemies with personal space runs from a mine, as in the events of the
// README's Fleeing section (sees the mine within 150 px -> flee; fleeing -> flee direction; otherwise chase the
// player). Each enemy is a round body that stops when it touches a wall, so a direction into a wall shows up as a
// stall. The level is a copy of a user's test level (40 x 22 cells of 32 px).
// To look into one case: ONLY=<the mine's x> runs only the cases with that mine, TRACE=<enemy id> prints its way.
#include "../src/FlowField.hpp"
#include <cstdio>
#include <string>
#include <cstdlib>
using namespace FlowPath;

static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); ++fails; } else printf("ok:   %s\n", msg); } while (0)

static const char* const Level[] = {
	"........................................",
	"........................................",
	"........................................",
	"..................##....................",
	"......####.........##.......#...........",
	".........####.......##############......",
	"............##...................######.",
	".............#........................#.",
	".............##.......................#.",
	"..............#............###........#.",
	"..............##.........###.##.........",
	".......#.......#.........#....##........",
	"......####.....#.........#.....###......",
	"......#####....#........##.......##.....",
	"......####.....#........#.........##....",
	"...............#.......##..........####.",
	"...............#.......#..............#.",
	"..............##........................",
	".....#.......##.........................",
	".....###..####..........................",
	".......####................######.......",
	"........................####....###.....",
};
static const int W = 40, H = 22;
static const float Cell = 32.f, PathR = 17.f, BodyR = 12.f, Personal = 10.f;

static void LoadLevel(System& s)
{
	s.ResizeMap(W, H, Cell, 0.f, 0.f);
	for (int y = 0; y < H; ++y)
		for (int x = 0; x < W; ++x)
			if (Level[y][x] == '#') { CellRect r; r.cx0 = r.cx1 = x; r.cy0 = r.cy1 = y; s.map.AddObjectCells(r, +1); }
	s.Update();
}

static bool Touches(const Map& m, float x, float y)
{
	if (x < BodyR || y < BodyR || x > W * Cell - BodyR || y > H * Cell - BodyR) return true;
	for (int cy = m.CellY(y) - 1; cy <= m.CellY(y) + 1; ++cy)
		for (int cx = m.CellX(x) - 1; cx <= m.CellX(x) + 1; ++cx)
		{
			if (!m.InBounds(cx, cy) || !m.obstacle[m.Index(cx, cy)]) continue;
			const float ex = (std::max)((std::max)(cx * Cell - x, x - (cx + 1) * Cell), 0.f);
			const float ey = (std::max)((std::max)(cy * Cell - y, y - (cy + 1) * Cell), 0.f);
			if (ex * ex + ey * ey < BodyR * BodyR) return true;
		}
	return false;
}

struct Enemy { FleeProgress progress; int id; float x, y; int dir = 0; bool moving = false, fleeing = false; int stall = 0, worstStall = 0, starts = 0; bool endedSafe = false, endedBest = false; float endDistance = 0.f; };
struct Result { int enemies = 0, stuck = 0, pocket = 0, stillFleeing = 0, restless = 0; };

// mineFrames: how long the mine lies there before it disappears; chase: the mine moves towards the nearest enemy
static Result Run(float mx, float my, float safe, float stretch, int mineFrames, bool chase, bool verbose = false)
{
	if (getenv("ONLY") && (int)mx != atoi(getenv("ONLY"))) return Result();
	System s; LoadLevel(s);
	std::vector<Enemy> en;
	for (int i = 0; i < 40; ++i)
	{
		Enemy e; e.id = 100 + i;
		const float a = i * 2.4f, r = 20.f + 30.f * std::sqrt((float)i);
		e.x = mx + std::cos(a) * r; e.y = my + std::sin(a) * r;
		if (!Touches(s.map, e.x, e.y)) en.push_back(e);
	}
	std::vector<Target> mine = { { 7, mx, my } }, last = mine;
	for (int frame = 0; frame < mineFrames + 900; ++frame)
	{
		s.Update();
		s.crowd.Clear();
		for (const Enemy& e : en) { Agent a; a.id = e.id; a.x = e.x; a.y = e.y; a.r = Personal; a.pathR = PathR; s.crowd.Add(a); }
		s.crowd.Rebuild();
		const bool there = frame < mineFrames;
		if (there && chase)
		{
			const Enemy* near = nullptr; float best = 1e30f;
			for (const Enemy& e : en) { const float d = std::hypot(e.x - mine[0].x, e.y - mine[0].y); if (d < best) { best = d; near = &e; } }
			const Sample c = near ? s.Query(mine[0].x, mine[0].y, near->x, near->y, 8.f, 0) : Sample();
			if (c.reachable && !c.atTarget) { mine[0].x += c.vec.x * 2.f; mine[0].y += c.vec.y * 2.f; }
			last = mine;
		}
		const std::vector<Target>& threats = there ? mine : last;
		for (Enemy& e : en)
		{
			if (there && std::hypot(mine[0].x - e.x, mine[0].y - e.y) <= 150.f && s.CanSee(e.x, e.y, mine[0].x, mine[0].y))
			{
				if (!e.fleeing) { ++e.starts; e.progress = FleeProgress(); }
				e.fleeing = true;
			}
			Sample m;
			if (e.fleeing)
			{
				m = s.QueryFleeMany(e.x, e.y, PathR, 1, threats, safe, stretch);
				if (m.safe || m.atTarget || (m.reachable && e.progress.Stalled(m, s.tick, Cell)))
				{
					e.fleeing = false; e.endedSafe = m.safe; e.endedBest = !m.safe; e.endDistance = m.distance;
				}
			}
			if (getenv("TRACE") && e.id == atoi(getenv("TRACE")) && frame % 15 == 0)
				printf("        f%d (%.0f, %.0f) fleeing %d vec (%.2f, %.2f) dist %.0f at %d\n", frame, e.x, e.y, e.fleeing, m.vec.x, m.vec.y, m.distance, m.atTarget);
			if (!e.fleeing) m = s.Query(e.x, e.y, 640.f, 352.f, PathR, 1); // the player
			e.moving = m.reachable && !m.atTarget && (e.fleeing || (m.Clear() && m.distance > 64.f));
			if (!e.moving) continue;
			const Agent* self = s.crowd.Find(e.id);
			const Vec2 push = s.crowd.Separation(*self);
			if (!SeparateWithoutPath(m, push)) ApplyCrowd(s.map, PathR, e.x, e.y, m, push);
			const float d = FormatDirection(m, 32);
			if (d >= 0.f) e.dir = (int)d;
		}
		for (Enemy& e : en)
		{
			if (!e.moving) { e.stall = 0; continue; }
			const float a = e.dir * 11.25f * 3.14159265f / 180.f;
			const float nx = e.x + std::cos(a) * 3.f, ny = e.y - std::sin(a) * 3.f;
			if (Touches(s.map, nx, ny)) { if (e.fleeing) e.worstStall = (std::max)(e.worstStall, ++e.stall); }
			else { e.x = nx; e.y = ny; e.stall = 0; }
		}
	}
	Result r; r.enemies = (int)en.size();
	for (const Enemy& e : en)
	{
		const bool stuck = e.worstStall > 30, pocket = e.endedBest && e.endDistance < 0.6f * safe;
		r.stuck += stuck; r.pocket += pocket; r.stillFleeing += e.fleeing; r.restless += e.starts > (chase ? 10 : 3);
		if (verbose && (stuck || pocket || e.fleeing))
			printf("      enemy %d: stalled %d frames, ended %s %.0f px from the mine, started fleeing %d times\n", e.id, e.worstStall,
				e.fleeing ? "(still fleeing)" : e.endedSafe ? "safe" : e.endedBest ? "at its best spot" : "?", e.endDistance, e.starts);
	}
	return r;
}

int main()
{
	char msg[200];
	// The level from the user's video: the mine in the middle of the group, gone after a second. Every enemy must
	// get the full 1000 px away (more than the level allows from some spots, so they end at the farthest place they
	// can reach) and not stop in a pocket next to a wall that is only a little farther than the cells around it.
	const struct { float x, y; } spots[] = { { 633, 352 }, { 300, 400 }, { 900, 300 }, { 700, 150 }, { 200, 150 }, { 1150, 100 } };
	for (const auto& p : spots)
		for (float stretch : { 1.f, 1.5f, 2.f })
		{
			const Result r = Run(p.x, p.y, 1000.f, stretch, 60, false);
			std::snprintf(msg, sizeof msg, "mine at (%.0f, %.0f), stretch %.1f: %d enemies flee without getting stuck (%d stuck, %d stopped in a pocket, %d never stop)",
				p.x, p.y, stretch, r.enemies, r.stuck, r.pocket, r.stillFleeing);
			CHECK(r.enemies > 15 && r.stuck == 0 && r.pocket == 0 && r.stillFleeing == 0, msg);
			if (r.stuck || r.pocket || r.stillFleeing) Run(p.x, p.y, 1000.f, stretch, 60, false, true);
		}

	// A shorter safe distance: every enemy ends safe, none at a "best spot". Except near a corner of the level: an
	// enemy between the mine and the corner is cornered (with stretch 1 it doesn't run past the mine), so there it
	// only has to stop, not be safe.
	for (const auto& p : spots)
	{
		const bool corner = p.x < 250.f || p.x > 1100.f;
		const Result r = Run(p.x, p.y, 300.f, 1.f, 60, false);
		std::snprintf(msg, sizeof msg, "mine at (%.0f, %.0f), safe distance 300: all end %s (%d stuck, %d short, %d never stop)",
			p.x, p.y, corner ? "safe or cornered" : "safe", r.stuck, r.pocket, r.stillFleeing);
		CHECK(r.stuck == 0 && (corner || r.pocket == 0) && r.stillFleeing == 0, msg);
		if (r.stuck || (!corner && r.pocket) || r.stillFleeing) Run(p.x, p.y, 300.f, 1.f, 60, false, true);
	}

	// A mine that chases the enemies for ten seconds: they may get cornered, but never stand pushing into a wall,
	// and they don't switch between fleeing and not fleeing over and over
	for (const auto& p : spots)
	{
		const Result r = Run(p.x, p.y, 1000.f, 1.5f, 600, true);
		std::snprintf(msg, sizeof msg, "a chasing mine from (%.0f, %.0f): nobody stuck against a wall (%d), nobody restless (%d), all stop in the end (%d)", p.x, p.y, r.stuck, r.restless, r.stillFleeing);
		CHECK(r.stuck == 0 && r.restless == 0 && r.stillFleeing == 0, msg);
		if (r.stuck || r.restless || r.stillFleeing) Run(p.x, p.y, 1000.f, 1.5f, 600, true, true);
	}

	printf(fails ? "\n%d FAILED\n" : "\nALL FLEE TESTS PASSED\n", fails);
	return fails ? 1 : 0;
}
