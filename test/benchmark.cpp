// Measures how long the pathfinding takes per frame for a big crowd, and prints a fingerprint of everything it answered
// and where everybody went. To compare two versions, use compare_versions.py. (Build with -I to the src folder.)
//    benchmark [objects = 4000] [frames = 60]
#include <FlowField.hpp>
#include "crowd_game.hpp"
#include <cstdio>
#include <cstdlib>

int main(int argc, char** argv)
{
	const int objects = argc > 1 ? std::atoi(argv[1]) : 4000, frames = argc > 2 ? std::atoi(argv[2]) : 60;
	const struct { const char* name; Space space; } spaces[] = {
		{ "no personal space", Space::None }, { "personal space 8 px", Space::Fixed }, { "personal space 3-10 px", Space::Range } };
	for (const auto& space : spaces)
		for (const std::size_t limit : { 0, 5000 })
		{
			GameSettings set;
			set.objects = objects;
			set.space = space.space;
			set.cellsPerFrame = limit;
			set.roomsX = 12; set.roomsY = 8;
			CrowdGame<> game(set);
			for (int i = 0; i < frames; ++i) game.Frame();
			std::printf("%s, %s\t%016llx\t%.3f\t%.3f\t%.3f\t%.3f\n", space.name, limit ? "5000 cells per frame" : "no calculation limit",
				(unsigned long long)game.fingerprint, game.ms.frameStart / frames, game.ms.clearPath / frames, game.ms.reached / frames, game.ms.direction / frames);
		}
	return 0;
}
