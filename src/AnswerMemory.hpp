#pragma once
// Remembers the answers to "which way from A to B?", so asking the same again costs very little. Events usually ask
// about the same object several times per frame: has it reached its destination, and then which way it should go.
//
// Each answer is kept with everything it was worked out from, and only given again while all of that is the same. So
// it is always exactly the answer that working it out again would give.
#include "PathField.hpp"
#include <cstdint>
#include <cstring>
#include <vector>

namespace FlowPath
{
	// Everything an answer depends on.
	struct AnswerSource
	{
		float ax = 0.f, ay = 0.f, bx = 0.f, by = 0.f; // from A to B
		float approach = 0.f;                         // see SampleField
		std::uint32_t mapVersion = 0;
		std::uint32_t field = 0, builds = 0;           // the path field (Field::id), and which build of it
		std::uint32_t crowdField = 0, crowdBuilds = 0; // the same for the way round a crowd (0 if there is none)
		bool operator==(const AnswerSource& o) const
		{
			return ax == o.ax && ay == o.ay && bx == o.bx && by == o.by && approach == o.approach && mapVersion == o.mapVersion &&
				field == o.field && builds == o.builds && crowdField == o.crowdField && crowdBuilds == o.crowdBuilds;
		}
	};

	class AnswerMemory
	{
	public:
		// The remembered answer, or the one workOut() gives (which is then remembered).
		template<class WorkOut> Sample Get(const AnswerSource& source, WorkOut workOut)
		{
			if (places.empty()) places.resize(Smallest);
			Place& place = places[PlaceOf(source)];
			if (!(place.source == source))
			{
				place.answer = workOut();
				place.source = source;
				++workedOut;
			}
			return place.answer;
		}

		// Call once per frame: doubles the memory if the last frame had more answers than fit well.
		void NextFrame()
		{
			if (workedOut * 2 > places.size() && places.size() < Largest)
				places.assign(places.size() * 2, Place());
			workedOut = 0;
		}

		void Clear() { places = {}; workedOut = 0; }

	private:
		// Every answer has one place, given by the position of A. Two answers with the same place replace each other:
		// the one that is gone is simply worked out again. (An empty place has field 0, which no real field has.)
		struct Place { AnswerSource source; Sample answer; };
		static constexpr std::size_t Smallest = 256, Largest = 16384; // places (powers of two); the largest take about 2 MB
		std::vector<Place> places;
		std::size_t workedOut = 0; // answers worked out in this frame

		std::size_t PlaceOf(const AnswerSource& s) const
		{
			std::uint32_t x, y; // (the bits of the two numbers)
			std::memcpy(&x, &s.ax, sizeof x);
			std::memcpy(&y, &s.ay, sizeof y);
			const std::uint64_t mixed = (((std::uint64_t)x << 32) | y) * 0x9E3779B97F4A7C15ull;
			return (std::size_t)(mixed >> 40) & (places.size() - 1);
		}
	};
}
