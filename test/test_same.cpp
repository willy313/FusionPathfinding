// The quick ways to answer give exactly the same as working everything out: HasClearPath (against Query), and the
// remembered answers (AnswerMemory, against forgetting them before every question).
#include "../src/FlowField.hpp"
#include "crowd_game.hpp"
#include <cstdio>
#include <limits>
using namespace FlowPath;

static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); ++fails; } else printf("ok:   %s\n", msg); } while (0)

// Asks for everything in full
struct AskInFull
{
	static bool Clear(System& s, float ax, float ay, float bx, float by, float r, int target, int) { return s.Query(ax, ay, bx, by, r, target).Clear(); }
	static void BeforeQuestion(System& s) { s.answers.Clear(); }
};

static bool Same(const Sample& a, const Sample& b)
{
	return a.vec.x == b.vec.x && a.vec.y == b.vec.y && a.distance == b.distance && a.reachable == b.reachable && a.atTarget == b.atTarget &&
		a.targetBlocked == b.targetBlocked && a.bestWay.x == b.bestWay.x && a.bestWay.y == b.bestWay.y && a.agree == b.agree &&
		a.routeLeft == b.routeLeft && a.routeBuild == b.routeBuild && a.routeCrowdCost == b.routeCrowdCost;
}

// The same game played both ways, in every combination of the settings that matter
static void WholeGames()
{
	int games = 0, different = 0;
	for (const Space space : { Space::None, Space::Fixed, Space::Range })
		for (const std::size_t limit : { 0, 400 })
			for (const std::size_t maxFields : { 0, 4 }) // (4: paths still in use have to be forgotten all the time)
				for (const bool targetWalks : { true, false })
					for (const bool reachedFirst : { false, true })
					{
						GameSettings set;
						set.objects = 120; set.roomsX = 3; set.roomsY = 2;
						set.space = space; set.cellsPerFrame = limit; set.maxFields = maxFields;
						set.targetWalks = targetWalks; set.reachedFirst = reachedFirst;
						CrowdGame<AskAsExtension> quick(set);
						CrowdGame<AskInFull> full(set);
						int frame = 0;
						while (frame < 150 && quick.fingerprint == full.fingerprint) { quick.Frame(); full.Frame(); ++frame; }
						++games;
						if (quick.fingerprint == full.fingerprint) continue;
						++different;
						printf("      different from frame %d: space %d, limit %d, max fields %d, target walks %d, reached first %d\n",
							frame, (int)space, (int)limit, (int)maxFields, targetWalks, reachedFirst);
					}
	printf("      %d games of 150 frames\n", games);
	CHECK(different == 0, "whole games: the same directions, the same yes and no, the same positions");
}

// Single questions, on maps that change, from and to anywhere (also in walls, outside the map, and nowhere at all)
static void SingleQuestions()
{
	std::mt19937 random(11);
	const auto upTo = [&](int n) { return (int)(random() % (unsigned)n); };
	int questions = 0, clear = 0, wrongClear = 0, wrongAnswer = 0;
	for (int map = 0; map < 60; ++map)
	{
		System quick, full;
		System* const both[2] = { &quick, &full };
		const int w = 8 + upTo(30), h = 8 + upTo(30), precision = 1 + upTo(3) * 2;
		const float cell = 8.f + (float)upTo(20), range = upTo(4) ? 0.f : 150.f;
		const std::size_t limit = map % 2 ? 40 : 0; // (with a limit, answers come from an older path until the new one is ready)
		for (System* s : both) { s->ResizeMap(w, h, cell, -20.f, 13.f); s->precision = precision; s->maxChaseDistance = range; s->cellsPerFrame = limit; }
		// A few places that are asked about again and again
		std::vector<Vec2> places;
		for (int i = 0; i < 6; ++i) places.push_back({ -60.f + (float)upTo((int)(w * cell) + 80), -30.f + (float)upTo((int)(h * cell) + 80) });
		places.push_back({ std::numeric_limits<float>::quiet_NaN(), 5.f });
		for (int step = 0; step < 400; ++step)
		{
			if (step % 40 == 0)
			{
				CellRect r;
				r.cx0 = upTo(w); r.cx1 = r.cx0 + upTo(6); r.cy0 = upTo(h); r.cy1 = r.cy0 + upTo(6);
				for (System* s : both) s->map.AddObjectCells(r, 1);
			}
			if (step % 8 == 0)
				for (System* s : both) s->Update();
			const Vec2 a = places[(std::size_t)upTo((int)places.size())], b = places[(std::size_t)upTo((int)places.size())];
			const float radius = (float)(upTo(5) * 5);
			full.answers.Clear();
			const Sample expected = full.Query(a.x, a.y, b.x, b.y, radius);
			++questions;
			clear += expected.Clear();
			if (quick.HasClearPath(a.x, a.y, b.x, b.y, radius) != expected.Clear()) ++wrongClear;
			if (!Same(quick.Query(a.x, a.y, b.x, b.y, radius), expected)) ++wrongAnswer;
		}
	}
	printf("      %d questions, %d with a clear path\n", questions, clear);
	CHECK(wrongClear == 0, "HasClearPath says the same as Query");
	CHECK(wrongAnswer == 0, "a remembered answer is the same as one worked out again");
}

int main()
{
	SingleQuestions();
	WholeGames();
	printf(fails ? "\n%d CHECKS FAILED\n" : "\nQUICK AND FULL ANSWERS ARE THE SAME\n", fails);
	return fails ? 1 : 0;
}
