#pragma once
// A path field: for ONE destination cell and ONE mover size, the cost of getting to the destination from every cell
// of the map, and which way to go from there. Any number of movers heading for the same destination read the same
// field, so the cost per mover is a lookup.
//
// The field is solved with fast marching (an eikonal solver): distances are close to straight-line distances, wrap
// around walls, and never squeeze between two diagonally touching obstacles. A field can be built in one go, or a
// few cells per frame (see System::cellsPerFrame in FlowField.hpp).
//
// Asking a field "which way from here?" blends the directions of the four surrounding cells, so movers get a smooth
// direction rather than one of eight.

#include "PathMap.hpp"

namespace FlowPath
{
	// What a field leads to.
	//  Single:  one destination cell.
	//  Nearest: several destinations at once (all instances of an object); each cell leads to whichever is nearest by
	//           path, and remembers which one that is.
	//  Flee:    away from a threat: built from the threat's own field (see System::QueryFleeMany in FlowField.hpp).
	enum class FieldKind : std::uint8_t { Single, Nearest, Flee };

	// A cell a field grows from, with its starting cost (0 for a destination) and, for Nearest, which object it is.
	struct Seed { int cx = 0, cy = 0; float cost = 0.f; int id = 0; };

	class Field
	{
	public:
		FieldKind kind = FieldKind::Single;
		int targetCX = 0, targetCY = 0;  // Single: the destination cell; Flee: the threat's cell
		int startCX = -1, startCY = -1;  // Single: the cell the field grows from: the destination, or the nearest usable
		                                 // cell when the destination is in a wall or too narrow for this size (-1 if none)
		bool hasTarget = false;          // Single: a destination is set; Nearest and Flee: seeds have been given
		bool closestStart = false;       // Nearest: a destination in a wall grows from the closest usable cell, as for
		                                 // Single (the field for fleeing's threats keeps to the first one found)
		float radius = 0.f;              // mover radius (rounded up to its size class) this field is for
		float range = 0.f;               // in cells: cells farther than this by path are left unreached (0 = no limit)
		std::uint32_t id = 0;            // names this field: System gives every new field another number, from 1 on
		std::uint64_t lastUsed = 0;      // tick of the last question asked of this field
		std::uint64_t question = 0;      // the last question (System::question) that used it: never dropped during it

		// What the field answers with (complete once `ready`)
		std::vector<float> dist;         // cost to the destination in cells (Inf = cannot get there)
		std::vector<float> length;       // Single and Nearest: the real length of that way, in cells (not counting
		                                 // what walls and terrain add to the cost). Empty for Flee
		std::shared_ptr<const std::vector<float>> cost; // the cell costs it was built with (Inf = blocked for this size)
		bool ready = false;              // a build has completed at least once
		std::uint32_t builtMapVersion = 0;
		std::uint32_t builds = 0;        // completed builds (a flee field notices when its threat's field changed)
		bool building = false;           // a (new) build is under way

		// Nearest: per cell, which of the destinations is nearest (an index into the lists below, -1 = none)
		std::vector<int> owner;
		// Single with extra costs: per cell, the extra cost its way to the destination crosses (beyond the cell
		// itself), e.g. large through a crowd and small round it. Empty without extra costs.
		std::vector<float> viaExtra;
		std::vector<int> seedIds;        // per destination: the id it was given (a Fixed value)
		std::vector<int> seedStart;      // per destination: the cell it grows from (moved out of a wall if needed; -1 if none)
		std::vector<char> seedFree;      // per destination: its own cell is usable (not in a wall, not too narrow)

		// Book-keeping for System (FlowField.hpp)
		std::vector<Seed> appliedSeeds;  // Nearest: the destinations last handed over, to notice when they move
		std::uint64_t seedsTick = 0;     // Nearest: when they were last handed over
		std::uint64_t seedsChecked = ~0ull; // Nearest: the tick they were last compared with the destinations' positions
		std::uint32_t seedsMapVersion = 0; // the map version they were handed over for
		std::uint32_t sourceBuilds = ~0u; // Flee: the threat field's `builds` this flee field was made from
		std::uint64_t extraHash = 0;     // Single with extra costs: which extra costs it was last given
		std::uint64_t extraTick = 0;     //   and when (they are handed over at most every few frames)

		void SetTarget(int cx, int cy) { kind = FieldKind::Single; targetCX = cx; targetCY = cy; hasTarget = true; }
		// Single: costs added to some cells on top of the map's (cell index, extra cost), e.g. where a crowd stands,
		// so the paths go round them. The field is rebuilt with them by the next Step().
		void SetExtraCost(std::vector<std::pair<int, float>> extra)
		{
			pendingExtra.swap(extra);
			extraDirty = true;
		}
		// Nearest and Flee: the cells to grow from. The field is rebuilt from them by the next Step().
		void SetSeeds(std::vector<Seed> seeds)
		{
			pendingSeeds.swap(seeds);
			seedsDirty = true;
			hasTarget = true;
		}
		bool NeedsBuild(const Map& m) const
		{
			if (!hasTarget) return false;
			if (kind == FieldKind::Single) return !ready || builtMapVersion != m.version || extraDirty;
			return seedsDirty; // Nearest and Flee are rebuilt when System hands over new seeds
		}
		bool BlockedAt(int idx) const { return (*cost)[idx] == Inf; }
		bool BlockedAt(const Map& m, int cx, int cy) const { return !m.InBounds(cx, cy) || (*cost)[m.Index(cx, cy)] == Inf; }
		bool Usable(int idx) const { return (*cost)[idx] != Inf && dist[idx] != Inf; }

		// How many cells lie within a distance of the destination by the real length of the way: entry b counts those up
		// to b half cells away (System::CrowdReached). Counted once per build and kept, at least as far as `halfCells`
		// (or as far as the field reaches: the last entry then counts them all). Only for a field that is ready.
		const std::vector<std::uint32_t>& CellsWithin(float halfCells) const
		{
			if (withinBuild == builds && (withinAll || halfCells + 2.f <= (float)within.size())) return within;
			const auto away = [this](std::size_t i) { return (length.empty() ? dist[i] : length[i]) * 2.f; };
			float reach = 0.f;
			for (std::size_t i = 0; i < dist.size(); ++i)
				if (Usable((int)i)) reach = (std::max)(reach, away(i));
			// (some way beyond what is asked for, so a crowd that moves a little does not count them again every frame)
			const float wanted = halfCells * 1.5f + 32.f;
			withinAll = !(wanted < reach);
			withinBuild = builds;
			within.assign((std::size_t)((std::min)(wanted, reach) + 2.f), 0u);
			for (std::size_t i = 0; i < dist.size(); ++i)
			{
				if (!Usable((int)i)) continue;
				const float b = away(i);
				if (b < (float)within.size()) ++within[(std::size_t)b];
			}
			for (std::size_t b = 1; b < within.size(); ++b) within[b] += within[b - 1];
			return within;
		}

		// ---- Ways out of tight spots ----
		// A mover can stand where its size does not fit (pushed there by others or by physics, or because its real shape is
		// smaller than its size here). From each such cell: the nearest usable cell, going through free cells only,
		// however tight. Only tight cells are walked through: a place with room for the mover that has no connection to
		// the destination stays closed to it. Worked out once per build, when the first mover needs it, and shared.
		// False if there is no way out of cell `from`; `steps` is its length in cells.
		bool TightWayOut(const Map& m, int from, int& exit, float& steps) const
		{
			if (tightBuild != builds || tightMapVersion != m.version || tightSteps.size() != m.CellCount()) FindTightWays(m);
			if (tightExit[(std::size_t)from] < 0) return false;
			exit = tightExit[(std::size_t)from];
			steps = tightSteps[(std::size_t)from];
			return true;
		}
		// The next cell on the way out of a tight cell (call TightWayOut first), or -1 at its end.
		int TightNext(const Map& m, int at) const
		{
			int best = -1;
			float bestSteps = tightSteps[(std::size_t)at];
			ForEachFreeNeighbour(m, at, [&](int next, float step) {
				if (tightExit[(std::size_t)next] < 0 || tightSteps[(std::size_t)next] + step > tightSteps[(std::size_t)at] + 1e-3f) return;
				if (tightSteps[(std::size_t)next] < bestSteps) { bestSteps = tightSteps[(std::size_t)next]; best = next; }
			});
			return best;
		}

		// ---- Memory (see System::PathMemory in FlowField.hpp) ----
		// What this field holds itself, in bytes: its answers, and while it is being worked out, the calculation.
		// The cell costs it uses are counted apart (ForEachCostTable), because fields of one size share them.
		std::size_t OwnBytes() const
		{
			const auto v = [](const auto& vec) { return vec.capacity() * sizeof(vec[0]); };
			return sizeof(Field) + v(dist) + v(length) + v(owner) + v(viaExtra) + v(seedIds) + v(seedStart)
				+ v(seedFree) + v(appliedSeeds) + v(pendingSeeds) + v(pendingExtra) + v(extraCost) + v(final_) + v(work)
				+ v(buildOwner) + v(buildIds) + v(buildStart) + v(buildFree) + v(buildVia) + v(extraCell) + v(buildLength) + v(within) + v(tightExit) + v(tightSteps)
				+ queue.Bytes();
		}
		// Calls f with each table of cell costs this field holds (the one it answers with, and the one it is being
		// worked out with).
		template<class F> void ForEachCostTable(F f) const
		{
			if (cost) f(cost.get());
			if (buildCost && buildCost != cost) f(buildCost.get());
		}
		// Roughly how many bytes a calculation of this field adds while it runs, and what the finished field keeps,
		// per cell (System makes room for it before the calculation starts).
		std::size_t BuildBytesPerCell() const
		{
			const bool extra = extraDirty ? !pendingExtra.empty() : !extraCost.empty();
			std::size_t b = 8 + 8;                                // settled and best costs, and the queue (about)
			if (kind != FieldKind::Flee) b += 4;                  // length
			if (kind == FieldKind::Nearest) b += 4;               // which destination
			if (extra) b += 12;                                   // its own costs with the extras, and what it crosses
			return b;
		}
		std::size_t KeptBytesPerCell() const
		{
			const bool extra = extraDirty ? !pendingExtra.empty() : !extraCost.empty();
			std::size_t b = 4;                                    // cost to the destination (directions are worked out from it)
			if (kind != FieldKind::Flee) b += 4;                  // length
			if (kind == FieldKind::Nearest) b += 4;               // which destination
			if (extra) b += 8;                                    // its own costs with the extras, and what it crosses
			return b;
		}

		// The direction from cell (cx, cy) towards the destination: a unit vector (screen space: +x right, +y down), or
		// (0, 0) where there is none (blocked, unreachable, or the destination itself). Worked out from the costs of the
		// cell and its four neighbours each time it is asked for, rather than kept for every cell: that would take 8
		// more bytes per cell, half of what a path holds. Only for a field that is ready.
		Vec2 DirectionAt(const Map& m, int cx, int cy) const
		{
			const int W = m.width, H = m.height;
			const float* const c = cost->data();
			const float* const T = dist.data();
			const int i = cy * W + cx;
			const float d = T[i];
			if (c[i] == Inf || d == Inf || d == 0.f) return Vec2{};
			// neighbour values (usable = free for this mover and reachable)
			float l = 0, r = 0, u = 0, dn = 0;
			const bool hl = cx > 0 && c[i - 1] != Inf && T[i - 1] != Inf && ((l = T[i - 1]), true);
			const bool hr = cx + 1 < W && c[i + 1] != Inf && T[i + 1] != Inf && ((r = T[i + 1]), true);
			const bool hu = cy > 0 && c[i - W] != Inf && T[i - W] != Inf && ((u = T[i - W]), true);
			const bool hd = cy + 1 < H && c[i + W] != Inf && T[i + W] != Inf && ((dn = T[i + W]), true);
			// Smooth gradient (central differences where possible).
			float gx = 0.f, gy = 0.f;
			if (hl && hr) gx = (r - l) * 0.5f; else if (hr) gx = r - d; else if (hl) gx = d - l;
			if (hu && hd) gy = (dn - u) * 0.5f; else if (hd) gy = dn - d; else if (hu) gy = d - u;
			// Steepest descent: towards the lower neighbour on each axis. Where the path splits evenly around an
			// obstacle (start, obstacle and destination on one line) the central differences cancel and leave no
			// direction at all, so use this instead, with a fixed tie-break so the mover commits to one side.
			float sx = 0.f, sy = 0.f;
			{
				const float dl = hl ? d - l : -Inf, drr = hr ? d - r : -Inf; // positive = that neighbour is lower
				const float du = hu ? d - u : -Inf, dd = hd ? d - dn : -Inf;
				if (drr > 0.f || dl > 0.f) sx = (drr >= dl) ? -drr : dl;  // the gradient points away from the lower side
				if (dd > 0.f || du > 0.f) sy = (dd >= du) ? -dd : du;
			}
			const float cl = std::sqrt(gx * gx + gy * gy), sl = std::sqrt(sx * sx + sy * sy);
			// The smooth direction must really lead downhill: the neighbour it points towards has to be lower.
			// (On a ridge it can point back uphill, which would trap the mover between two cells.)
			bool uphill = false;
			if (cl > 1e-6f)
			{
				const float ddx = -gx, ddy = -gy;
				if (std::fabs(ddx) > 0.25f * cl) uphill |= ddx > 0.f ? !(hr && r < d) : !(hl && l < d);
				if (std::fabs(ddy) > 0.25f * cl) uphill |= ddy > 0.f ? !(hd && dn < d) : !(hu && u < d);
			}
			if (cl < 0.3f * sl || uphill) { gx = sx; gy = sy; }
			const float len = std::sqrt(gx * gx + gy * gy);
			return len > 1e-6f ? Vec2{ -gx / len, -gy / len } : Vec2{};
		}

		// Continues the build by up to maxCells cells (0 = to the end) and returns how many it settled. A build
		// started on an older map finishes with that map (it is not thrown away): the field is then recalculated
		// on the next call, so a map that changes every frame still gets up-to-date paths.
		std::size_t Step(const Map& m, std::size_t maxCells)
		{
			if (!building)
			{
				if (!NeedsBuild(m)) return 0;
				StartBuild(m);
			}
			const int W = m.width, H = m.height;
			const float* const c = buildCost->data();
			float* const fin = final_.data();
			float* const wk = work.data();
			int* const own = buildOwner.empty() ? nullptr : buildOwner.data();
			float* const via = buildVia.empty() ? nullptr : buildVia.data();
			float* const len = buildLength.empty() ? nullptr : buildLength.data();
			const float* const ex = extraCell.empty() ? nullptr : extraCell.data();
			std::size_t settled = 0;
			while (queue.Size() > 0)
			{
				if (maxCells && settled >= maxCells) return settled;
				const Node top = queue.Pop();
				const int i = top.i;
				if (fin[i] != Inf || top.d > wk[i]) continue; // already settled, or an outdated entry
				if (range > 0.f && top.d > range) break;      // everything left is farther than the range
				fin[i] = top.d;
				++settled;
				const int cx = i % W, cy = i / W;
				for (int k = 0; k < 4; ++k) // the four neighbours (ni), at (nx, ny)
				{
					int ni, nx = cx, ny = cy;
					switch (k)
					{
					case 0: if (cx + 1 >= W) continue; ni = i + 1; ++nx; break;
					case 1: if (cx == 0) continue; ni = i - 1; --nx; break;
					case 2: if (cy + 1 >= H) continue; ni = i + W; ++ny; break;
					default: if (cy == 0) continue; ni = i - W; --ny; break;
					}
					const float s = c[ni];
					if (s == Inf || fin[ni] != Inf) continue; // blocked, or already settled
					// First-order upwind solution of |grad T| = s from the settled neighbours on each axis
					float ax = Inf, ay = Inf;
					int bx = -1, by = -1; // the neighbours that gave ax and ay
					if (nx > 0) { ax = fin[ni - 1]; bx = ni - 1; }
					if (nx + 1 < W && fin[ni + 1] < ax) { ax = fin[ni + 1]; bx = ni + 1; }
					if (ny > 0) { ay = fin[ni - W]; by = ni - W; }
					if (ny + 1 < H && fin[ni + W] < ay) { ay = fin[ni + W]; by = ni + W; }
					float nd, wx = 0.f, wy = 0.f; // nd, and how much the way in comes along each axis (for the length)
					if (ax == Inf) { nd = ay + s; wy = 1.f; }
					else if (ay == Inf) { nd = ax + s; wx = 1.f; }
					else
					{
						const float diff = std::fabs(ax - ay);
						if (diff >= s) { nd = (std::min)(ax, ay) + s; (ax <= ay ? wx : wy) = 1.f; }
						else
						{
							nd = (ax + ay + std::sqrt(2.f * s * s - diff * diff)) * 0.5f;
							wx = (nd - ax) / s; wy = (nd - ay) / s; // the direction of travel (a unit vector)
						}
					}
					if (nd < wk[ni])
					{
						wk[ni] = nd;
						queue.Push({ nd, ni });
						if (own) own[ni] = own[i]; // reached from this cell, so it leads to the same destination
						if (via) via[ni] = via[i] + ex[i]; // and its way crosses what this one's does, and this cell
						// The real length, carried along the way in the same upwind manner: arriving along (wx, wy),
						// (L - Lx) wx + (L - Ly) wy = 1 (one cell of length per cell crossed). Equal to the cost where
						// every cell costs 1.
						if (len)
						{
							const float lx = bx >= 0 ? len[bx] : 0.f, ly = by >= 0 ? len[by] : 0.f;
							len[ni] = (1.f + wx * lx + wy * ly) / (wx + wy);
						}
					}
				}
			}
			Finish();
			return settled;
		}

	private:
		struct Node { float d; int i; };

		// Bucket queue (Dial's algorithm): cells are sorted into narrow cost buckets, so adding and taking out cost the
		// same however many cells are waiting. Cells within one bucket come out in any order, which makes costs at
		// most one bucket width off (0.02 of a cell normally): far below what steering can notice. Only a window of
		// buckets is in use at a time (no cell waits for more than `span` beyond the one being taken out), so they
		// are reused in a ring. Flee fields start every cell at a different cost, so their window is the whole range
		// of starting costs. Where the window would need more buckets than the map has cells (at least 1024, at most
		// 262144), the buckets are made wider instead, so an empty bucket never costs more memory than the map.
		class BucketQueue
		{
		public:
			void Reset(float span, std::size_t cells)
			{
				const float most = (float)(std::min)((std::max)(cells, (std::size_t)1024), (std::size_t)262144);
				width = (std::max)(0.02f, span / most);
				ringSize = (std::size_t)std::ceil(span / width) + 3;
				buckets.assign(ringSize, std::vector<Node>());
				current = 0; slot = 0; size = 0;
			}
			std::size_t Size() const { return size; }
			std::size_t Bytes() const
			{
				std::size_t bytes = buckets.capacity() * sizeof(std::vector<Node>);
				for (const auto& bucket : buckets) bytes += bucket.capacity() * sizeof(Node);
				return bytes;
			}
			void Push(const Node& n)
			{
				std::size_t b = (std::size_t)(n.d / width);
				if (size == 0) { current = b; slot = b % ringSize; } // nothing waiting: start the window here
				else if (b < current) b = current;                  // never behind the bucket being emptied
				// Its place in the ring: within one ring of the current bucket (the ring is made that big), so no
				// division is needed
				if (b - current >= ringSize) b = current + ringSize - 1; // (never happens; keeps it inside the ring)
				std::size_t at = slot + (b - current);
				if (at >= ringSize) at -= ringSize;
				buckets[at].push_back(n);
				++size;
			}
			Node Pop()
			{
				while (buckets[slot].empty()) { ++current; if (++slot == ringSize) slot = 0; }
				std::vector<Node>& b = buckets[slot];
				const Node n = b.back(); b.pop_back();
				--size;
				return n;
			}
		private:
			std::vector<std::vector<Node>> buckets;
			float width = 0.02f;
			std::size_t ringSize = 1, current = 0, size = 0;
			std::size_t slot = 0; // current % ringSize
		};

		std::vector<Seed> pendingSeeds;  // Nearest and Flee: seeds for the next build
		bool seedsDirty = false;
		std::vector<std::pair<int, float>> pendingExtra, extraCost; // Single: extra costs for the next build, and in use
		bool extraDirty = false;
		std::shared_ptr<const std::vector<float>> buildCost;
		std::uint32_t buildMapVersion = 0;
		std::vector<float> final_;   // settled costs (Inf until a cell is reached)
		std::vector<float> work;     // best costs found so far
		std::vector<int> buildOwner; // Nearest: which destination each cell was reached from
		std::vector<int> buildIds, buildStart;
		std::vector<char> buildFree;
		std::vector<float> buildVia, extraCell; // viaExtra being built; the extra cost per cell
		std::vector<float> buildLength;  // length being built
		// See TightWayOut: per cell the usable cell its way out leads to (-1 = none), and the steps to it; for which build
		mutable std::vector<int> tightExit;
		mutable std::vector<float> tightSteps;
		mutable std::uint32_t tightBuild = 0;
		mutable std::uint32_t tightMapVersion = 0;
		// Calls f(cell, step) for the free cells next to a cell, never past the corner of an obstacle.
		template<class F> static void ForEachFreeNeighbour(const Map& m, int at, F f)
		{
			static const int dx[8] = { 1, -1, 0, 0, 1, 1, -1, -1 }, dy[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
			const int cx = at % m.width, cy = at / m.width;
			const auto isFree = [&m](int x, int y) { return m.InBounds(x, y) && !m.obstacle[(std::size_t)m.Index(x, y)]; };
			for (int k = 0; k < 8; ++k)
			{
				const int nx = cx + dx[k], ny = cy + dy[k];
				if (!isFree(nx, ny) || (k >= 4 && (!isFree(nx, cy) || !isFree(cx, ny)))) continue;
				f(m.Index(nx, ny), k < 4 ? 1.f : 1.41421356f);
			}
		}
		void FindTightWays(const Map& m) const
		{
			tightBuild = builds; tightMapVersion = m.version;
			tightExit.assign(m.CellCount(), -1);
			tightSteps.assign(m.CellCount(), Inf);
			// Outwards from the usable cells, nearest first. Every step is 1 or 1.41 long, so with a queue for each kind,
			// both stay in order by themselves and the nearer of the two fronts is the next one.
			struct Reached { int at; float steps; };
			std::vector<Reached> open[2];
			std::size_t head[2] = { 0, 0 };
			const auto spread = [&](int at, float steps, int exit) {
				ForEachFreeNeighbour(m, at, [&](int next, float step) {
					if (!BlockedAt(next) || steps + step >= tightSteps[(std::size_t)next]) return;
					tightSteps[(std::size_t)next] = steps + step;
					tightExit[(std::size_t)next] = exit;
					open[step > 1.f ? 1 : 0].push_back({ next, steps + step });
				});
			};
			for (std::size_t i = 0; i < m.CellCount(); ++i)
				if (Usable((int)i)) { tightSteps[i] = 0.f; tightExit[i] = (int)i; }
			for (std::size_t i = 0; i < m.CellCount(); ++i)
				if (tightSteps[i] == 0.f) spread((int)i, 0.f, (int)i);
			while (head[0] < open[0].size() || head[1] < open[1].size())
			{
				const int q = head[0] >= open[0].size() ? 1 : head[1] >= open[1].size() ? 0 : open[1][head[1]].steps < open[0][head[0]].steps ? 1 : 0;
				const Reached now = open[q][head[q]++];
				if (now.steps <= tightSteps[(std::size_t)now.at]) spread(now.at, now.steps, tightExit[(std::size_t)now.at]);
			}
		}

		mutable std::vector<std::uint32_t> within; // see CellsWithin: for which build, and whether it covers the whole field
		mutable std::uint32_t withinBuild = 0;
		mutable bool withinAll = false;
		BucketQueue queue;

		void StartBuild(const Map& m)
		{
			building = true;
			buildMapVersion = m.version;
			buildCost = m.CostMap(radius);
			if (extraDirty) { extraCost.swap(pendingExtra); pendingExtra.clear(); extraDirty = false; }
			if (!extraCost.empty())
			{
				auto withExtra = std::make_shared<std::vector<float>>(*buildCost);
				extraCell.assign(withExtra->size(), 0.f);
				for (const auto& e : extraCost)
					if (e.first >= 0 && (std::size_t)e.first < withExtra->size() && (*withExtra)[(std::size_t)e.first] != Inf)
					{
						(*withExtra)[(std::size_t)e.first] += e.second;
						extraCell[(std::size_t)e.first] += (std::max)(e.second, 0.f);
					}
				buildCost = withExtra;
				buildVia.assign(withExtra->size(), 0.f);
			}
			else
			{
				extraCell.clear(); buildVia.clear();
			}
			const std::vector<float>& c = *buildCost;
			const std::size_t n = m.CellCount();
			work.assign(n, Inf);
			final_.assign(n, Inf);
			if (kind != FieldKind::Flee) buildLength.assign(n, 0.f); else buildLength.clear();
			float maxStep = 1.f;
			for (float v : c) if (v != Inf && v > maxStep) maxStep = v;

			std::vector<Seed> seeds;
			if (kind == FieldKind::Single) { Seed one; one.cx = targetCX; one.cy = targetCY; seeds.push_back(one); }
			else { seeds.swap(pendingSeeds); seedsDirty = false; }
			float maxSeed = 0.f;
			for (const Seed& sd : seeds) if (sd.cost > maxSeed && sd.cost != Inf) maxSeed = sd.cost;
			queue.Reset(maxStep + maxSeed, n);
			buildIds.clear(); buildStart.clear(); buildFree.clear();
			if (kind == FieldKind::Nearest) buildOwner.assign(n, -1); else buildOwner.clear();

			// A destination in a wall (or somewhere too narrow for this size) grows from the nearest usable cell
			// instead (the closest one, which AimAt in FlowField.hpp aims for): anywhere on the map for a single
			// destination, close by for one of several.
			const int nearby = 4 + 2 * (int)std::ceil(radius / m.cellSize);
			const int searchRing = kind == FieldKind::Single ? (std::max)(m.width, m.height) : nearby;
			const auto free = [&c](int i) { return c[i] != Inf; };
			for (const Seed& sd : seeds)
			{
				if (!(sd.cost >= 0.f) || sd.cost == Inf) continue;
				int sx = (std::min)((std::max)(sd.cx, 0), m.width - 1), sy = (std::min)((std::max)(sd.cy, 0), m.height - 1);
				const bool onMap = sx == sd.cx && sy == sd.cy;
				const bool isFree = onMap && free(m.Index(sx, sy));
				bool found = isFree;
				if (!isFree && kind != FieldKind::Flee) found = NearestCell(m, sx, sy, searchRing, free, kind == FieldKind::Single || closestStart);
				const int label = (int)buildIds.size();
				if (kind != FieldKind::Flee) // (a flee field seeds every cell: no need to keep track of each)
				{
					buildIds.push_back(sd.id);
					buildFree.push_back(isFree ? 1 : 0);
					buildStart.push_back(found ? m.Index(sx, sy) : -1);
				}
				if (!found) continue;
				const int idx = m.Index(sx, sy);
				if (sd.cost < work[idx])
				{
					work[idx] = sd.cost;
					queue.Push({ sd.cost, idx });
					if (!buildOwner.empty() && buildOwner[idx] < 0) buildOwner[idx] = label;
				}
			}
			if (kind == FieldKind::Single)
			{
				startCX = buildStart[0] >= 0 ? buildStart[0] % m.width : -1;
				startCY = buildStart[0] >= 0 ? buildStart[0] / m.width : -1;
			}
		}

		void Finish()
		{
			dist.swap(final_);
			length.swap(buildLength);
			buildLength = std::vector<float>();
			owner.swap(buildOwner);
			viaExtra.swap(buildVia);
			buildVia = std::vector<float>(); extraCell = std::vector<float>();
			if (kind == FieldKind::Nearest) { seedIds.swap(buildIds); seedStart.swap(buildStart); seedFree.swap(buildFree); }
			// free the build memory
			final_ = std::vector<float>(); work = std::vector<float>(); buildOwner = std::vector<int>();
			queue = BucketQueue();
			cost = buildCost;
			buildCost.reset();
			building = false;
			builtMapVersion = buildMapVersion;
			ready = true;
			++builds;
		}

	};

	// The answer to "which way from here, and how far?".
	struct Sample
	{
		Vec2 vec;             // unit direction, screen space (+y down); zero if there is none or the mover has arrived
		float distance = Inf; // path length in pixels (the real length of the way the path takes); Inf if unreachable
		bool reachable = false;
		bool atTarget = false;
		// The destination itself is not usable for this mover (it stands in a wall, or somewhere too narrow for this
		// size), so the path only leads to the nearest usable spot. The mover still gets a direction towards it.
		bool targetBlocked = false;
		Vec2 bestWay{ 0.f, 0.f }; // the way of the best of the cells around it, and how far those agree on the direction
		float agree = 1.f;        // (0 = they cancel out: it is between two equally good ways; 1 = fully). See Unstick.hpp
		// Fleeing only: far enough from the threat by path (or out of its reach), so there is nothing to run from.
		bool safe = false;
		// Fleeing only: how far the object still is from where it runs to (the flee map's value, in pixels). It keeps
		// falling while the object gets away; see FleeProgress.
		float fleeLeft = Inf;
		// With a crowd round the destination: how far it still is along the way round the crowd (pixels; it keeps
		// falling while the object gets on, even where the way round is no closer to the destination).
		float routeLeft = Inf;
		std::uint32_t routeBuild = 0; // which build of the way round gave routeLeft (its costs change now and then)
		float routeCrowdCost = 0.f; // the crowd's extra cost along that way (small if it goes round the crowd)
		// A really clear path: it exists and it leads to the destination itself.
		bool Clear() const { return reachable && !targetBlocked; }
	};

	// Nearest usable cell (free for this size, and connected to the destination) within a few cells of (cx, cy), that
	// a straight line from there reaches without crossing an obstacle (or slipping between two that touch at a corner).
	// Without that, the nearest usable cell can be on the other side of a wall: a large object pressed against a wall
	// stands in cells too close to it for its size, and an object beyond the reach of a field that goes round a crowd
	// stands in cells that field does not cover. Heading for such a cell walks the object through the wall. A position
	// inside an obstacle itself is let out the shortest way, whatever is around.
	// `closest`: see NearestCell.
	inline bool NearestUsableCell(const Map& m, const Field& f, int& cx, int& cy, bool closest = false)
	{
		const int maxRing = 3 + (int)std::ceil(2.f * f.radius / m.cellSize);
		const int sx = (std::min)((std::max)(cx, 0), m.width - 1), sy = (std::min)((std::max)(cy, 0), m.height - 1);
		if (m.obstacle[(std::size_t)m.Index(sx, sy)])
			return NearestCell(m, cx, cy, maxRing, [&f](int i) { return f.Usable(i); }, closest);
		const float x0 = m.CenterX(sx), y0 = m.CenterY(sy);
		const auto wall = [&m](int i) { return m.obstacle[(std::size_t)i] != 0; };
		return NearestCell(m, cx, cy, maxRing, [&](int i) {
			return f.Usable(i) && LineIsClear(m, x0, y0, m.CenterX(i % m.width), m.CenterY(i / m.width), wall);
		}, closest);
	}

	// The way from a cell a mover does not fit in back to the field (see WayBack).
	struct WayOut
	{
		int cx = 0, cy = 0;     // the usable cell it leads to (free for this size, and connected to the destination)
		int viaX = 0, viaY = 0; // the cell to head for first: along the way, as far as a straight line reaches
		float length = 0.f;     // in cells
	};

	// The way back to the field for a mover at (x, y), whose cell is not usable for it.
	//  - Usually a usable cell is close by in a straight line (NearestUsableCell).
	//  - Otherwise, from a spot too tight for its size: along the free cells, round corners (Field::TightWayOut).
	//  - A wall covers part of its cell: from the free cell nearest to it, which is on the mover's side of the wall.
	//  - Right inside obstacles: out the shortest way, whatever is around.
	inline bool WayBack(const Map& m, const Field& f, float x, float y, WayOut& out)
	{
		int cx = (std::min)((std::max)(m.CellX(x), 0), m.width - 1), cy = (std::min)((std::max)(m.CellY(y), 0), m.height - 1);
		const int sx = cx, sy = cy;
		const auto wall = [&m](int i) { return m.obstacle[(std::size_t)i] != 0; };
		const auto straightTo = [&](int tx, int ty) {
			out.cx = out.viaX = tx; out.cy = out.viaY = ty;
			out.length = std::hypot((float)(tx - sx), (float)(ty - sy));
			return true;
		};
		if (!wall(m.Index(sx, sy)))
		{
			if (NearestUsableCell(m, f, cx, cy)) return straightTo(cx, cy);
			int exit;
			if (!f.TightWayOut(m, m.Index(sx, sy), exit, out.length)) return false;
			out.cx = exit % m.width; out.cy = exit / m.width;
			// Head for a cell a little further along the way, so the mover does not walk in steps
			int at = m.Index(sx, sy);
			for (int k = 0; k < 6; ++k)
			{
				const int next = f.TightNext(m, at);
				if (next < 0 || !LineIsClear(m, m.CenterX(sx), m.CenterY(sy), m.CenterX(next % m.width), m.CenterY(next / m.width), wall)) break;
				at = next;
			}
			out.viaX = at % m.width; out.viaY = at / m.width;
			return true;
		}
		int beside = -1;
		float best = Inf;
		for (int ny = sy - 1; ny <= sy + 1; ++ny)
			for (int nx = sx - 1; nx <= sx + 1; ++nx)
			{
				if (!m.InBounds(nx, ny) || wall(m.Index(nx, ny))) continue;
				const float half = 0.5f * m.cellSize;
				const float dx = (std::max)(std::fabs(m.CenterX(nx) - x) - half, 0.f), dy = (std::max)(std::fabs(m.CenterY(ny) - y) - half, 0.f);
				const float d = dx * dx + dy * dy;
				if (d < best) { best = d; beside = m.Index(nx, ny); }
			}
		if (beside >= 0)
		{
			if (f.Usable(beside)) return straightTo(beside % m.width, beside / m.width);
			int exit;
			if (f.TightWayOut(m, beside, exit, out.length))
			{
				out.cx = exit % m.width; out.cy = exit / m.width;
				out.viaX = beside % m.width; out.viaY = beside / m.width; // (into that cell first)
				out.length += 1.f;
				return true;
			}
		}
		return NearestUsableCell(m, f, cx, cy) && straightTo(cx, cy);
	}

	// The cell a mover at (x, y) starts from on the field: its own cell, or the nearest usable one. Next to a wall a
	// mover can stand where neither is found (its own cell is too narrow for it and no usable cell is in a straight
	// line), while the cells around it still lead on (SampleField blends the four cells around a position): then the
	// nearest usable one of those four. False if there is none.
	inline bool StartCell(const Map& m, const Field& f, float x, float y, int& cx, int& cy)
	{
		cx = (std::min)((std::max)(m.CellX(x), 0), m.width - 1);
		cy = (std::min)((std::max)(m.CellY(y), 0), m.height - 1);
		if (f.Usable(m.Index(cx, cy))) return true;
		// (a position outside the map counts from the nearest point inside it, as in SampleField)
		x = (std::min)((std::max)(x, m.originX + 0.5f * m.cellSize), m.originX + (m.width - 0.5f) * m.cellSize);
		y = (std::min)((std::max)(y, m.originY + 0.5f * m.cellSize), m.originY + (m.height - 0.5f) * m.cellSize);
		WayOut out;
		if (WayBack(m, f, x, y, out)) { cx = out.cx; cy = out.cy; return true; }
		const int x0 = (int)std::floor((x - m.originX) / m.cellSize - 0.5f), y0 = (int)std::floor((y - m.originY) / m.cellSize - 0.5f);
		float best = -1.f;
		for (int j = 0; j < 2; ++j)
			for (int i = 0; i < 2; ++i)
			{
				const int nx = x0 + i, ny = y0 + j;
				if (!m.InBounds(nx, ny) || !f.Usable(m.Index(nx, ny))) continue;
				const float dx = m.CenterX(nx) - x, dy = m.CenterY(ny) - y, d = dx * dx + dy * dy;
				if (best < 0.f || d < best) { best = d; cx = nx; cy = ny; }
			}
		return best >= 0.f;
	}

	// Where a mover finally heads once it is close: the exact destination, or (when the destination is not usable for
	// it) the nearest usable spot. System works this out for each kind of field.
	struct Aim
	{
		bool valid = false;   // false: no final approach (flee fields, or nothing to aim at)
		float x = 0.f, y = 0.f;
		bool blocked = false; // the destination itself is not usable (see Sample::targetBlocked)
	};

	// A position as the grid sees it: moved inside the map if it is outside, with the four cells whose centres are
	// around it. What a field says at a position is a blend of those four, each with its weight.
	struct GridSpot
	{
		float px, py;         // the position, moved inside the map
		int cx, cy;           // the top left one of the four cells
		float right, down;    // how far the position is towards the cells to the right and below (0 to 1)
		GridSpot(const Map& m, float x, float y)
		{
			const float loX = m.originX + 0.5f * m.cellSize, hiX = m.originX + (m.width - 0.5f) * m.cellSize;
			const float loY = m.originY + 0.5f * m.cellSize, hiY = m.originY + (m.height - 0.5f) * m.cellSize;
			px = (std::min)((std::max)(x, loX), hiX);
			py = (std::min)((std::max)(y, loY), hiY);
			// In cell-centre units: the centre of cell (0, 0) is at 0.0
			const float fx = (px - m.originX) / m.cellSize - 0.5f;
			const float fy = (py - m.originY) / m.cellSize - 0.5f;
			cx = (int)std::floor(fx); cy = (int)std::floor(fy);
			right = fx - cx; down = fy - cy;
		}
		// Calls use(column, row, cell index, weight) for each of the four cells that is usable in the field.
		template<class Use> void ForUsableCells(const Map& m, const Field& f, Use use) const
		{
			for (int j = 0; j < 2; ++j)
				for (int i = 0; i < 2; ++i)
				{
					const int x = cx + i, y = cy + j;
					if (!m.InBounds(x, y)) continue;
					const int idx = m.Index(x, y);
					if (!f.Usable(idx)) continue;
					const float w = (i ? right : 1.f - right) * (j ? down : 1.f - down);
					if (w > 0.f) use(x, y, idx, w);
				}
		}
	};
	constexpr float LeastWeight = 1e-6f; // (all four weights together; below this none of the cells counts)

	// Whether a field leads on from position (px, py): what SampleField answers as `reachable`, without working out
	// the direction and the distance.
	inline bool HasWay(const Map& m, const Field& f, float px, float py)
	{
		if (!f.ready || !f.hasTarget) return false;
		const GridSpot spot(m, px, py);
		float weights = 0.f;
		spot.ForUsableCells(m, f, [&](int, int, int, float w) { weights += w; });
		WayOut out;
		return weights > LeastWeight || WayBack(m, f, spot.px, spot.py, out);
	}

	// Asks a field which way to go from position (px, py).
	// Blocked and unreachable cells get no weight in the blend, so directions never lean into walls. A position inside
	// a blocked cell is led back to the nearest usable cell, and a position outside the map is led back in.
	// `approach` (pixels, 0 = off) is for destination precision: the field then leads to a spot near the destination
	// rather than the destination itself, so within this distance of the aim, with nothing in between, the mover
	// heads straight for the aim instead.
	// `byCost`: the distance is the path's cost instead of its real length (fleeing measures "far" by how long it takes).
	inline Sample SampleField(const Map& m, const Field& f, float px, float py, const Aim& aim, float approach = 0.f, bool byCost = false)
	{
		Sample s;
		if (!f.ready || !f.hasTarget) return s;

		const GridSpot spot(m, px, py);
		const float wx = spot.px, wy = spot.py;
		const float pushX = wx - px, pushY = wy - py; // non-zero only when the position was outside the map
		const bool outside = pushX != 0.f || pushY != 0.f;

		float vx = 0.f, vy = 0.f, wsum = 0.f, dsum = 0.f;
		float lowest = Inf; // the best of the four cells, and its direction
		Vec2 lowestDir{ 0.f, 0.f };
		spot.ForUsableCells(m, f, [&](int cx, int cy, int idx, float w) {
			const Vec2 dv = f.DirectionAt(m, cx, cy);
			vx += dv.x * w; vy += dv.y * w;
			if (f.dist[idx] < lowest) { lowest = f.dist[idx]; lowestDir = dv; }
			dsum += (byCost || f.length.empty() ? f.dist[idx] : f.length[idx]) * w;
			wsum += w;
		});
		if (wsum > LeastWeight) { vx /= wsum; vy /= wsum; dsum /= wsum; }
		// Exactly between two equally good ways the directions cancel out, and the mover would stand still for ever:
		// then it takes the way of the best cell.
		s.bestWay = lowestDir; s.agree = std::sqrt(vx * vx + vy * vy);
		if (vx * vx + vy * vy < 1e-8f) { vx = lowestDir.x; vy = lowestDir.y; }

		// Is the position inside a blocked cell? Two cases:
		//  - deep inside (all four surrounding cells unusable): head back to the nearest usable cell (WayBack);
		//  - only clipping a wall edge (some neighbours usable): keep following the path and add a gentle push out,
		//    so a mover that grazes a corner is nudged away instead of being thrown back and forth.
		const bool deep = wsum <= LeastWeight;
		const bool inside = deep || f.BlockedAt(m, m.CellX(wx), m.CellY(wy));
		if (inside)
		{
			WayOut out;
			if (!WayBack(m, f, wx, wy, out)) { if (deep) return s; }
			else
			{
				float ex = m.CenterX(out.viaX) - wx, ey = m.CenterY(out.viaY) - wy;
				const float el = std::sqrt(ex * ex + ey * ey);
				if (el > 1e-3f) { ex /= el; ey /= el; } else { ex = ey = 0.f; }
				if (deep)
				{
					vx = ex; vy = ey;
					const int ci = m.Index(out.cx, out.cy);
					dsum = (byCost || f.length.empty() ? f.dist[ci] : f.length[ci]) + (std::max)(out.length, el / m.cellSize);
				}
				else
				{
					const float pl = std::sqrt(vx * vx + vy * vy);
					if (pl > 1e-6f) { vx /= pl; vy /= pl; }
					vx += 0.6f * ex; vy += 0.6f * ey;
				}
			}
		}

		s.reachable = true;
		s.targetBlocked = aim.blocked;
		s.distance = dsum * m.cellSize;
		if (outside)
		{
			const float pl = std::sqrt(pushX * pushX + pushY * pushY), vl = std::sqrt(vx * vx + vy * vy);
			if (vl > 1e-6f) { vx /= vl; vy /= vl; }
			vx += pushX / pl; vy += pushY / pl; // come back into the map first
		}
		const float len = std::sqrt(vx * vx + vy * vy);
		if (len > 1e-6f) s.vec = { vx / len, vy / len };
		if (!aim.valid) return s;

		const auto straightTo = [](float ax, float ay, float al) { return al > 1.f ? Vec2{ ax / al, ay / al } : Vec2{ 0.f, 0.f }; };
		const float ax = aim.x - px, ay = aim.y - py;
		if (approach <= 0.f)
		{
			// Within half a cell of the destination: report arrival and aim at the destination itself (the exact
			// position when it is on a free cell, otherwise the free cell the field grows from), never into a wall.
			s.atTarget = s.distance <= m.cellSize * 0.5f;
			if (s.atTarget && !inside && !outside) s.vec = straightTo(ax, ay, std::sqrt(ax * ax + ay * ay));
			return s;
		}
		const float al = std::sqrt(ax * ax + ay * ay);
		// Destination precision: the field leads to a spot near the destination. Close by, with a clear straight line
		// for this size, head straight for the aim; the distance is then the straight one.
		if (!inside && !outside && al <= approach &&
			LineIsClear(m, px, py, aim.x, aim.y, [&f](int i) { return f.BlockedAt(i); }))
		{
			s.vec = straightTo(ax, ay, al);
			s.distance = al;
			s.atTarget = al <= m.cellSize * 0.5f;
			return s;
		}
		s.distance = (std::max)(s.distance, al); // a path is never shorter than the straight line
		s.atTarget = false;
		return s;
	}

	// Fusion's angles: 0 = right, counter-clockwise, 0..360. Screen y points down, hence the minus.
	inline float VecToFusionAngle(Vec2 v)
	{
		if (v.x == 0.f && v.y == 0.f) return 0.f;
		float a = std::atan2(-v.y, v.x) * (180.f / 3.14159265358979f);
		if (a < 0.f) a += 360.f;
		if (a >= 360.f) a -= 360.f;
		return a;
	}

	// The direction in the requested format, or -1 when there is no usable direction (no path, or already arrived).
	//  directions = 4, 8, 16 or 32: Fusion's own direction numbers (0-31, so the result can go straight into
	//               "Set direction"): 4 gives 0/8/16/24, 8 gives multiples of 4, 16 multiples of 2, 32 every number.
	//  directions = 360 (or anything >= 360 or <= 1): a smooth angle in degrees, 0 = right, counter-clockwise.
	//  any other number of 2..359 snaps to that many directions, still on the 0-31 scale (possibly fractional).
	inline float FormatDirection(const Sample& s, int directions)
	{
		if (!s.reachable || (s.vec.x == 0.f && s.vec.y == 0.f)) return -1.f;
		const float angle = VecToFusionAngle(s.vec);
		if (directions <= 1 || directions >= 360) return angle;
		const float step = 360.f / (float)directions;
		const int idx = (int)std::lround(angle / step) % directions;
		return (float)idx * (32.f / (float)directions);
	}
}
