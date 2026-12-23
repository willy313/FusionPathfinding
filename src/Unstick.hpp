#pragma once
// Freeing objects that are stuck against a wall. Plain C++, no Fusion.
//
// A path is worked out for an object's pathfinding size around its hotspot, which is often smaller than its real body
// (the default is half its size). So the path can lead the hotspot along a way on which the body touches a wall. Most
// movements in Fusion then cancel the whole step (the Stop action), the object is on the same spot in the next frame,
// gets the same direction again, and would stand there for ever.
//
// So for every object that asks for a direction, this remembers whether it gets anywhere. Only one that does not is
// helped: it gets the direction closest to its path in which its real body can move. All others are left alone.
#include "PathField.hpp"
#include <unordered_map>

namespace FlowPath
{
	// The rectangle an object's body covers, in frame coordinates
	struct BodyRect { float left = 0.f, top = 0.f, right = 0.f, bottom = 0.f; };

	class Unsticker
	{
	public:
		// Frames on (nearly) the same spot before an object is helped, and how long it is then helped at least, so it
		// gets past the wall instead of running into it again right away
		static constexpr std::uint64_t StuckTicks = 8, HelpTicks = 45;
		static constexpr float MaxStep = 16.f; // pixels per frame; anything faster counts as this

		// Notes where an object that asks for a direction is, once per frame. Returns whether it needs help.
		bool Note(int id, float x, float y, std::uint64_t tick)
		{
			if (!std::isfinite(x) || !std::isfinite(y)) return false;
			State& s = states[id];
			if (s.seen == tick && s.known) return tick < s.helpUntil;
			// (new, not asked about for a while, or put somewhere else)
			if (!s.known || tick - s.seen > 2 || std::hypot(x - s.x, y - s.y) > 4.f * MaxStep) { s = State(); s.known = true; s.ax = s.x = x; s.ay = s.y = y; s.anchorTick = tick; }
			const float step = (std::min)(std::hypot(x - s.x, y - s.y), MaxStep);
			if (step > 0.f) s.speed = (std::max)(step, s.speed * 0.9f); // (its usual speed, also while it is stuck)
			s.x = x; s.y = y; s.seen = tick;
			// Getting on: farther away than turning back and forth takes it
			if (std::hypot(x - s.ax, y - s.ay) >= (std::max)(3.f, 3.f * s.speed)) { s.ax = x; s.ay = y; s.anchorTick = tick; }
			if (tick - s.anchorTick >= StuckTicks) { s.helpUntil = tick + HelpTicks; ++s.trouble; }
			else if (tick >= s.helpUntil) s.trouble = 0;
			return tick < s.helpUntil;
		}

		// Changes the direction of an object that needs help to the closest one in which its body does not run into an
		// obstacle or, where it touches one whatever it does, touches it least (so one that is stuck in a wall is led
		// out). `directions`: how many directions the movement knows (32 for Fusion's own).
		void Help(const Map& m, int id, const BodyRect& body, int directions, std::uint64_t tick, Sample& s)
		{
			const auto it = states.find(id);
			if (it == states.end() || !s.reachable || s.atTarget || (s.vec.x == 0.f && s.vec.y == 0.f)) return;
			State& st = it->second;
			// How it is helped changes every third of a second while it stays in trouble, so that whatever keeps it there
			// (such as turning back and forth at a corner) does not go on for ever
			static const struct { float room, agree; } ways[4] = { { 1.f, 0.35f }, { 2.f, 0.35f }, { 1.f, 0.6f }, { 4.f, 0.6f } };
			const auto& way = ways[st.trouble / 20 % 4];
			// Between two equally good ways it can turn back and forth: there it takes one of them
			if (s.agree < way.agree && (s.bestWay.x != 0.f || s.bestWay.y != 0.f)) s.vec = s.bestWay;
			const float w = (body.right - body.left) / m.cellSize, h = (body.bottom - body.top) / m.cellSize;
			if (!(w > 0.f && h > 0.f && w * h <= 4096.f)) return; // (nothing sensible to test, or too much of it)
			// The step it makes per frame, and room to spare round the body (what Fusion tests can be larger than the
			// image: the shape of a physics object)
			const float step = (std::min)((std::max)(st.speed, 1.f), MaxStep);
			const float room = way.room;
			const int n = directions >= 4 && directions < 32 ? directions : 32;
			const float turn = 6.2831853f / (float)n;
			const float wanted = std::atan2(s.vec.y, s.vec.x);
			const int first = (int)std::lround(wanted / turn);
			// Of two ways round that are equally good, it keeps to the one it took last, or it would turn back and forth
			const bool again = tick - st.helped <= 2;
			const int firstSide = again && std::sin(st.angle - wanted) < 0.f ? -1 : 1;
			float best = Inf, bestAngle = wanted;
			for (int k = 0; k <= n / 2; ++k)
				for (const int side : { firstSide, -firstSide })
				{
					if (side != firstSide && (k == 0 || 2 * k == n)) continue;
					const float angle = (float)(first + side * k) * turn;
					const float dx = std::cos(angle) * step, dy = std::sin(angle) * step;
					const float hit = Covered(m, body.left + dx - room, body.top + dy - room, body.right + dx + room, body.bottom + dy + room);
					if (k == 0 && hit <= 0.f) return; // nothing in the way
					if (hit < best - 0.5f) { best = hit; bestAngle = angle; }
				}
			st.helped = tick; st.angle = bestAngle;
			s.vec = { std::cos(bestAngle), std::sin(bestAngle) };
		}

		// Forgets the objects that have not asked for a while
		void ForgetIdle(std::uint64_t tick)
		{
			for (auto it = states.begin(); it != states.end();)
				it = tick - it->second.seen > 2 ? states.erase(it) : std::next(it);
		}
		void Clear() { states.clear(); }
		std::size_t Count() const { return states.size(); }

	private:
		struct State
		{
			float x = 0.f, y = 0.f, ax = 0.f, ay = 0.f, speed = 0.f; // where it is; where it was when it last got on
			std::uint64_t seen = 0, anchorTick = 0, helpUntil = 0;
			std::uint64_t helped = 0; float angle = 0.f;               // when it was last led round something, and which way
			unsigned trouble = 0;                                      // frames it was stuck since it last got away
			bool known = false;
		};
		std::unordered_map<int, State> states; // by Fixed value

		// How much of a rectangle obstacles cover, in square pixels
		static float Covered(const Map& m, float x0, float y0, float x1, float y1)
		{
			const int cx0 = (std::max)(m.CellX(x0), 0), cx1 = (std::min)(m.CellX(x1), m.width - 1);
			const int cy0 = (std::max)(m.CellY(y0), 0), cy1 = (std::min)(m.CellY(y1), m.height - 1);
			float sum = 0.f;
			for (int cy = cy0; cy <= cy1; ++cy)
				for (int cx = cx0; cx <= cx1; ++cx)
				{
					if (!m.obstacle[(std::size_t)m.Index(cx, cy)]) continue;
					const float l = m.originX + cx * m.cellSize, t = m.originY + cy * m.cellSize;
					const float w = (std::min)(x1, l + m.cellSize) - (std::max)(x0, l), h = (std::min)(y1, t + m.cellSize) - (std::max)(y0, t);
					if (w > 0.f && h > 0.f) sum += w * h;
				}
			return sum;
		}
	};
}
