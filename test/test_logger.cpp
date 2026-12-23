// Tests for Logger.hpp: warnings are kept in memory only, one warning cannot flood, and C++ exceptions inside an
// action, condition or expression become warnings instead of crashing the game.
#include "../src/Logger.hpp"
#include <cstdio>
#include <stdexcept>
#include <string>
using namespace FlowLog;

static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL: %s\n", msg); ++fails; } else printf("ok:   %s\n", msg); } while (0)

static int Throws() { FP_TRY throw std::runtime_error("boom"); return 1; FP_CATCH("Test Throws", -7) }
static void ThrowsVoid(int& ran) { FP_TRY ++ran; throw 42; FP_CATCH_VOID("Test ThrowsVoid") }
static float Fine() { FP_TRY return 2.5f; FP_CATCH("Test Fine", -1.f) }

int main()
{
	Log& L = Log::Get();
	CHECK(L.Last().empty() && L.Count() == 0, "there is no warning at the start");

	Warn("test.a", "first %d %s", 7, "x");
	CHECK(L.Last() == "first 7 x" && L.Count() == 1, "a warning is formatted and kept as the latest");

	for (int i = 0; i < 20; ++i) Warn("test.flood", "same warning %d", i);
	CHECK(L.Count() == 1 + Log::MaxRepeats, "the same warning is passed on MaxRepeats times at most");
	CHECK(L.Last() == "same warning 4 (this warning is not shown again)", "the last time it is passed on says so");

	Warn("test.b", "another");
	CHECK(L.Last() == "another", "a different warning still gets through after one was silenced");

	std::string longText(2000, 'z');
	Warn("test.long", "%s", longText.c_str());
	CHECK(!L.Last().empty() && L.Last().size() < 600, "a very long warning is cut short instead of overflowing");

	CHECK(Throws() == -7, "FP_CATCH returns the fallback value when a C++ exception is thrown");
	CHECK(L.Last() == "Test Throws: C++ exception: boom", "the exception's text becomes a warning");
	int ran = 0;
	ThrowsVoid(ran);
	CHECK(ran == 1 && L.Last() == "Test ThrowsVoid: unknown C++ exception", "FP_CATCH_VOID catches anything thrown");
	const int before = L.Count();
	CHECK(Fine() == 2.5f && L.Count() == before, "nothing is warned when nothing goes wrong");

	// "On warning": each object goes through the warnings that came since it started, once each, in order
	int seenA = L.Count(), seenB = L.Count();
	std::string w;
	CHECK(!L.Next(seenA, w), "no new warning: nothing to trigger");
	Warn("test.q1", "one"); Warn("test.q2", "two");
	std::string got;
	while (L.Next(seenA, w)) got += w + ";";
	CHECK(got == "one;two;", "each new warning is given once, in order");
	CHECK(L.Next(seenB, w) && w == "one", "another object goes through the same warnings on its own");
	CHECK(!L.Next(seenA, w), "a warning already given is not given again");
	static std::string keys[100]; // (each a warning of its own: the key is compared by address)
	for (int i = 0; i < 100; ++i) { keys[i] = "q" + std::to_string(i); Warn(keys[i].c_str(), "queued %d", i); }
	int n = 0; std::string first;
	while (L.Next(seenA, w)) { if (n++ == 0) first = w; }
	CHECK(n == (int)Log::MaxKept && first == "queued 36", "after a burst of warnings, only the latest MaxKept are given");

	// The frame starts again: a silenced warning is given again
	const int silenced = L.Count();
	Warn("test.flood", "same warning again");
	CHECK(L.Count() == silenced, "a silenced warning stays silent");
	static std::string shown;
	L.output = [](const char* text) { shown = text; };
	L.ForgetRepeats();
	Warn("test.flood", "same warning again");
	CHECK(L.Count() == silenced + 1 && L.Last() == "same warning again", "after ForgetRepeats it is given again");
	CHECK(shown == "same warning again", "and goes to the debug output");
	L.output = nullptr;

	printf(fails ? "%d FAILURES\n" : "ALL LOGGER TESTS PASSED\n", fails);
	return fails ? 1 : 0;
}
