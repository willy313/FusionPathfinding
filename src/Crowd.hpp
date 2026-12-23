#pragma once
// Personal space: objects that keep their distance from each other.
//
// A shared path field cannot do this (each object would be pushed away by its own space), so it is done per
// question instead: the objects of this frame are put in a spatial index, and an object asking for a direction gets
// a push away from the neighbours whose personal space overlaps its own, itself left out.

#include "PathField.hpp"
#include <queue>
#include <functional>

namespace FlowPath
{
	// An object with personal space. Positions are hotspot positions; r is its personal space, a circle around the
	// hotspot (not around the whole body), so bodies may overlap a little before they push each other.
	struct Agent
	{
		int id = 0;        // the object's Fixed value
		float x = 0.f, y = 0.f;
		float r = 0.f;     // personal space radius: when added, the one it keeps when it can (System::UpdateSpacing
		                   // then makes it smaller while the object is stuck among others, down to rMin)
		float pathR = 0.f; // the radius pathfinding uses for this object
		float rMin = -1.f; // the smallest personal space it may squeeze down to (below 0: never squeezes)
		float rMax = 0.f;  // set by Crowd::Add: r as given
	};

	// All objects with personal space this frame, indexed by position (cells of a coarse grid) and by Fixed value.
	// The index is rebuilt every frame without allocating memory once it has grown to the crowd's size.
	class Crowd
	{
	public:
		std::vector<Agent> agents;

		void Clear() { agents.clear(); order.clear(); byId.clear(); for (Slot& s : table) s.used = false; }
		// Unusable numbers are dealt with here, so one odd object can never stall or crash the whole crowd: an object
		// at a position that is not a finite number is left out, and the sizes are kept within 0.5 .. 2048 px.
		void Add(Agent a)
		{
			if (!std::isfinite(a.x) || !std::isfinite(a.y)) return;
			a.x = SafeCoordinate(a.x); a.y = SafeCoordinate(a.y);
			a.r = std::isnan(a.r) ? 0.5f : (std::min)((std::max)(a.r, 0.5f), 2048.f);
			a.rMax = a.r;
			a.rMin = (std::isnan(a.rMin) || a.rMin < 0.f) ? a.r : (std::min)((std::max)(a.rMin, 0.5f), a.r);
			a.pathR = std::isnan(a.pathR) ? 0.f : (std::min)((std::max)(a.pathR, 0.f), 2048.f);
			agents.push_back(a);
		}
		// Call once after adding this frame's objects. An object added more than once (given personal space both by its
		// own type and through a qualifier) counts once, as it was added first.
		void Rebuild()
		{
			SortById();
			if (RemoveDuplicates()) SortById();
			maxRadius = 0.f;
			for (const Agent& a : agents) maxRadius = (std::max)(maxRadius, (std::max)(a.r, a.rMax));
			cellSize = (std::max)(32.f, 2.f * maxRadius);
			const std::size_t n = agents.size();

			// Objects by index cell, with a counting sort: count per cell, then hand out ranges of `order`.
			std::size_t size = 16;
			while (size < 2 * n) size *= 2;
			if (table.size() != size) table.assign(size, Slot());
			else for (Slot& s : table) s.used = false;
			slotOf.resize(n);
			for (std::size_t i = 0; i < n; ++i)
			{
				Slot& s = Insert(Key(CellOf(agents[i].x), CellOf(agents[i].y)));
				++s.count;
				slotOf[i] = (std::uint32_t)(&s - table.data());
			}
			std::uint32_t start = 0;
			for (Slot& s : table)
				if (s.used) { s.start = start; start += s.count; s.count = 0; }
			order.resize(n);
			for (std::size_t i = 0; i < n; ++i)
			{
				Slot& s = table[slotOf[i]];
				order[s.start + s.count++] = (std::uint32_t)i;
			}
		}
		const Agent* Find(int id) const
		{
			const auto it = std::lower_bound(byId.begin(), byId.end(), std::pair<int, std::uint32_t>(id, 0));
			return (it != byId.end() && it->first == id) ? &agents[it->second] : nullptr;
		}

		// The largest personal space in the index (as added: Agent.rMax)
		float MaxRadius() const { return maxRadius; }

		// Sum of pushes away from everybody overlapping the object's personal space (itself left out). Each push has a
		// length of 0 (circles just touching) to 3 (on top of each other). Circles may overlap a little: an object that
		// is pulled towards its destination settles at about two thirds of the touching distance.
		Vec2 Separation(const Agent& self) const
		{
			Vec2 push;
			ForEachNear(self.x, self.y, self.r + maxRadius, [&](const Agent& o) {
				if (o.id == self.id) return;
				const float range = self.r + o.r; // the personal-space circles touch at this distance
				const float dx = self.x - o.x, dy = self.y - o.y;
				const float d = std::sqrt(dx * dx + dy * dy);
				if (d >= range) return;
				float strength = 1.f - d / range;
				if (d < 0.5f * range) strength += 2.f * (1.f - d / (0.5f * range)); // deep overlap: push much harder
				if (d > 1e-3f) { push.x += dx / d * strength; push.y += dy / d * strength; }
				else
				{
					// Exactly on top of each other: split in a direction that differs per object
					const float angle = (float)(self.id % 1000) * 2.3999632f;
					push.x += std::cos(angle) * strength; push.y += std::sin(angle) * strength;
				}
			});
			return push;
		}

		// Whether the object's personal space touches another one's (or nearly: they may be 5% apart).
		bool Touches(const Agent& self) const
		{
			bool touching = false;
			ForEachNear(self.x, self.y, self.r + maxRadius, [&](const Agent& o) {
				if (touching || o.id == self.id) return;
				const float dx = self.x - o.x, dy = self.y - o.y, range = (self.r + o.r) * 1.05f;
				touching = dx * dx + dy * dy <= range * range;
			});
			return touching;
		}

		// The room an object takes up in a packed clump (square pixels), and how much of the room the clump must fill.
		static float Footprint(const Agent& a) { const float r = a.rMin > 0.f ? a.rMin : a.pathR; return 4.f * r * r; }
		// The same, but at least its body (its pathfinding size), however small its personal space
		static float BodyFootprint(const Agent& a) { const float r = (std::max)(a.rMin, a.pathR); return 4.f * r * r; }
		static constexpr float PackedShare = 0.35f;
		// Which objects count as having reached a destination: the ones in `core` (e.g. within a set distance of it), and
		// the clump round them. A crowd that cannot get any closer clumps up round the destination, touching with their
		// personal space, and the whole clump has arrived. But a long line of objects that only touch each other does
		// not count: the clump grows from the ones in `core` outwards in order of their path distance `dist` (pixels),
		// and an object touching it only joins while the clump is packed: all its members together take up at least a
		// third of the room an object can stand in within that path distance of the destination (areaWithin(d), in
		// square pixels). In the open, objects queueing behind the clump keep coming and gather round the destination;
		// in a corridor or a dead end, where there is little room, the queue counts as arrived.
		// `core`, `dist` and `settled` have one entry per object (same order as `agents`). Call after Rebuild().
		// `settled` (optional): objects that have stopped getting closer; touching the clump, they join it whether it is
		// packed or not, so an object that cannot get past the others stops instead of pushing.
		// `waitingOut` (optional) receives the objects that touch the clump but were not let in (they queue).
		template<class Area> std::vector<char> ReachedByPackedClump(const std::vector<char>& core, const std::vector<float>& dist, Area areaWithin,
			const std::vector<char>* settled = nullptr, float slack = 1.15f, std::vector<char>* waitingOut = nullptr) const
		{
			std::vector<char> reached(core);
			reached.resize(agents.size(), 0);
			const auto footprint = [](const Agent& a) { return Footprint(a); };
			const auto isSettled = [&](std::size_t i) { return settled && i < settled->size() && (*settled)[i]; };
			std::vector<char> queued(agents.size(), 0);
			float packed = 0.f;
			for (std::size_t i = 0; i < reached.size(); ++i)
				if (reached[i]) packed += footprint(agents[i]);
			using Item = std::pair<float, std::size_t>; // (path distance, object)
			std::vector<Item> waiting; // touching, but not (yet) let in
			std::priority_queue<Item, std::vector<Item>, std::greater<Item>> next;
			const auto touch = [&](std::size_t i) {
				const Agent& a = agents[i];
				ForEachNear(a.x, a.y, (a.rMax + maxRadius) * slack, [&](const Agent& o) {
					const std::size_t k = (std::size_t)(&o - agents.data());
					if (reached[k] || queued[k] || k >= dist.size() || !(dist[k] < Inf)) return;
					const float dx = a.x - o.x, dy = a.y - o.y;
					if (std::sqrt(dx * dx + dy * dy) <= (a.rMax + o.rMax) * slack) { queued[k] = 1; next.push({ dist[k], k }); }
				});
			};
			for (std::size_t i = 0; i < reached.size(); ++i)
				if (reached[i]) touch(i);
			for (bool grew = true; grew;)
			{
				grew = false;
				while (!next.empty())
				{
					const Item it = next.top(); next.pop();
					const bool stopped = isSettled(it.second);
					if (!stopped && packed + footprint(agents[it.second]) < PackedShare * areaWithin(it.first))
					{
						waiting.push_back(it);
						continue;
					}
					reached[it.second] = 1;
					packed += footprint(agents[it.second]);
					grew = true;
					touch(it.second);
				}
				// The clump grew: the ones turned away may fit now
				if (grew && !waiting.empty())
				{
					for (const Item& w : waiting) next.push(w);
					waiting.clear();
				}
				else
					grew = false;
			}
			if (waitingOut)
			{
				waitingOut->assign(agents.size(), 0);
				for (const Item& w : waiting) (*waitingOut)[w.second] = 1;
			}
			return reached;
		}

	private:
		// One index cell: its objects are order[start .. start + count).
		struct Slot { std::uint64_t key = 0; std::uint32_t start = 0, count = 0; bool used = false; };
		float maxRadius = 0.f, cellSize = 32.f;
		std::vector<Slot> table;                          // open addressing, at least twice as many slots as objects
		std::vector<std::uint32_t> order, slotOf;         // objects sorted by cell; each object's slot (while rebuilding)
		std::vector<std::pair<int, std::uint32_t>> byId;  // (Fixed value, object index), sorted

		void SortById()
		{
			byId.resize(agents.size());
			for (std::size_t i = 0; i < agents.size(); ++i) byId[i] = { agents[i].id, (std::uint32_t)i };
			std::sort(byId.begin(), byId.end());
		}
		// Removes the objects whose Fixed value an earlier one has too (byId is sorted). Returns whether there were any.
		bool RemoveDuplicates()
		{
			std::vector<char> again;
			for (std::size_t i = 1; i < byId.size(); ++i)
				if (byId[i].first == byId[i - 1].first)
				{
					again.resize(agents.size(), 0);
					again[byId[i].second] = 1;
				}
			if (again.empty()) return false;
			std::size_t kept = 0;
			for (std::size_t i = 0; i < agents.size(); ++i)
				if (!again[i]) agents[kept++] = agents[i];
			agents.resize(kept);
			return true;
		}

		int CellOf(float v) const { return FloorToInt(v / cellSize); }
		static std::uint64_t Key(int cx, int cy) { return ((std::uint64_t)(std::uint32_t)cx << 32) | (std::uint32_t)cy; }
		std::size_t Hash(std::uint64_t key) const { return (std::size_t)((key * 0x9E3779B97F4A7C15ull) >> 32) & (table.size() - 1); }
		Slot& Insert(std::uint64_t key)
		{
			for (std::size_t i = Hash(key);; i = (i + 1) & (table.size() - 1))
			{
				Slot& s = table[i];
				if (!s.used) { s.used = true; s.key = key; s.start = s.count = 0; return s; }
				if (s.key == key) return s;
			}
		}
		const Slot* Lookup(std::uint64_t key) const
		{
			if (table.empty()) return nullptr;
			for (std::size_t i = Hash(key);; i = (i + 1) & (table.size() - 1))
			{
				const Slot& s = table[i];
				if (!s.used) return nullptr;
				if (s.key == key) return &s;
			}
		}

	public:
		// Calls f for every object in the index cells within `reach` of (x, y) (and some a little farther).
		template<class F> void ForEachNear(float x, float y, float reach, F f) const
		{
			const int rings = (std::min)(8, (int)std::ceil(reach / cellSize));
			const int cx = CellOf(x), cy = CellOf(y);
			for (int j = -rings; j <= rings; ++j)
				for (int i = -rings; i <= rings; ++i)
					if (const Slot* s = Lookup(Key(cx + i, cy + j)))
						for (std::uint32_t k = s->start; k < s->start + s->count; ++k)
							f(agents[order[k]]);
		}
	};

	// Blends a push away from neighbours into a direction (the path still wins when nobody is close).
	inline void ApplySeparation(Sample& s, Vec2 push, float gain = 3.f)
	{
		if (!s.reachable) return;
		const float pl = std::sqrt(push.x * push.x + push.y * push.y);
		if (pl < 1e-4f) return;
		const float vl = std::sqrt(s.vec.x * s.vec.x + s.vec.y * s.vec.y);
		if (vl < 1e-6f && pl * gain < 0.3f) return; // already at the destination and barely touched: stay put
		float vx = vl > 1e-6f ? s.vec.x / vl : 0.f, vy = vl > 1e-6f ? s.vec.y / vl : 0.f;
		vx += push.x * gain; vy += push.y * gain;
		const float len = std::sqrt(vx * vx + vy * vy);
		if (len > 1e-6f) s.vec = { vx / len, vy / len };
	}

	// Distance from a position to the nearest obstacle (blended between cell centres; Inf if there are no obstacles).
	inline float WallDistanceAt(const Map& m, float x, float y)
	{
		const float fx = (std::min)((std::max)((x - m.originX) / m.cellSize - 0.5f, 0.f), (float)(m.width - 1));
		const float fy = (std::min)((std::max)((y - m.originY) / m.cellSize - 0.5f, 0.f), (float)(m.height - 1));
		if (std::isnan(fx) || std::isnan(fy)) return Inf;
		const int x0 = (int)std::floor(fx), y0 = (int)std::floor(fy);
		const int x1 = (std::min)(x0 + 1, m.width - 1), y1 = (std::min)(y0 + 1, m.height - 1);
		const float tx = fx - x0, ty = fy - y0;
		const float a = m.wallDistance[m.Index(x0, y0)], b = m.wallDistance[m.Index(x1, y0)];
		const float c = m.wallDistance[m.Index(x0, y1)], d = m.wallDistance[m.Index(x1, y1)];
		if (a == Inf || b == Inf || c == Inf || d == Inf) return Inf;
		return (a * (1.f - tx) + b * tx) * (1.f - ty) + (c * (1.f - tx) + d * tx) * ty;
	}

	// Keeps a direction from heading into a wall: close to a wall the part of the direction that points at it is taken
	// away (fully where the body touches, fading out at twice the radius).
	inline void ApplyWallGuard(const Map& m, float radius, float x, float y, Sample& s)
	{
		if (!s.reachable || (s.vec.x == 0.f && s.vec.y == 0.f)) return;
		const float e = WallDistanceAt(m, x, y);
		const float zone = 2.f * radius + m.cellSize * 0.5f;
		if (e >= zone) return;
		const float h = m.cellSize * 0.5f;
		float nx = WallDistanceAt(m, x + h, y) - WallDistanceAt(m, x - h, y);
		float ny = WallDistanceAt(m, x, y + h) - WallDistanceAt(m, x, y - h);
		const float nl = std::sqrt(nx * nx + ny * ny);
		if (!(nl > 1e-6f) || !std::isfinite(nl)) return;
		nx /= nl; ny /= nl;                       // points away from the wall
		const float into = -(s.vec.x * nx + s.vec.y * ny);
		if (into <= 0.f) return;                  // already heading along or away from the wall
		const float w = e <= radius ? 1.f : (zone - e) / (zone - radius);
		float vx = s.vec.x + nx * into * w, vy = s.vec.y + ny * into * w; // drop the into-the-wall part
		vx += nx * 0.2f * w; vy += ny * 0.2f * w;                          // and lean slightly away from it
		const float len = std::sqrt(vx * vx + vy * vy);
		if (len > 1e-6f) s.vec = { vx / len, vy / len };
	}

	// An object with no path at all still shouldn't pile up on top of its neighbours: if they push it hard enough,
	// steer it away from them. Returns true if it did.
	inline bool SeparateWithoutPath(Sample& s, Vec2 push, float gain = 3.f)
	{
		const float pl = std::sqrt(push.x * push.x + push.y * push.y);
		if (s.reachable || pl * gain < 0.3f) return false;
		s.vec = { push.x / pl, push.y / pl };
		s.reachable = true;
		s.targetBlocked = true; // not a clear path: it only gets the direction away from its neighbours
		return true;
	}

	// Personal space as the extension applies it: blend the push away from neighbours into the path direction,
	// then make sure the result does not head into a wall.
	inline void ApplyCrowd(const Map& m, float radius, float x, float y, Sample& s, Vec2 push)
	{
		if (push.x * push.x + push.y * push.y < 1e-8f) return;
		ApplySeparation(s, push);
		ApplyWallGuard(m, radius, x, y, s);
	}
}
