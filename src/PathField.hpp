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
	class Field
	{
	public:
		int targetCX = 0, targetCY = 0;  // the destination cell
		int startCX = -1, startCY = -1;  // the cell the field grows from: the destination, or the nearest usable cell
		                                 // when the destination is in a wall or too narrow for this size (-1 if none)
		bool hasTarget = false;
		float radius = 0.f;              // mover radius (rounded up to its size class) this field is for
		std::uint64_t lastUsed = 0;      // tick of the last question asked of this field

		// What the field answers with (complete once `ready`)
		std::vector<float> dist;         // cost to the destination in cells (Inf = cannot get there)
		std::vector<Vec2> dir;           // unit direction per cell, towards the destination (screen space: +x right, +y down)
		std::shared_ptr<const std::vector<float>> cost; // the cell costs it was built with (Inf = blocked for this size)
		bool ready = false;              // a build has completed at least once
		std::uint32_t builtMapVersion = 0;
		bool building = false;           // a (new) build is under way

		void SetTarget(int cx, int cy) { targetCX = cx; targetCY = cy; hasTarget = true; }
		bool NeedsBuild(const Map& m) const { return hasTarget && (!ready || builtMapVersion != m.version); }
		bool BlockedAt(int idx) const { return (*cost)[idx] == Inf; }
		bool BlockedAt(const Map& m, int cx, int cy) const { return !m.InBounds(cx, cy) || (*cost)[m.Index(cx, cy)] == Inf; }
		bool Usable(int idx) const { return (*cost)[idx] != Inf && dist[idx] != Inf; }

		// Continues the build by up to maxCells cells (0 = to the end) and returns how many it settled. A build
		// started on an older map finishes with that map (it is not thrown away): the field is then recalculated
		// on the next call, so a map that changes every frame still gets up-to-date paths.
		std::size_t Step(const Map& m, std::size_t maxCells)
		{
			if (!hasTarget) return 0;
			if (!building)
			{
				if (!NeedsBuild(m)) return 0;
				StartBuild(m);
			}
			const int W = m.width, H = m.height;
			const float* const c = buildCost->data();
			float* const fin = final_.data();
			float* const wk = work.data();
			std::size_t settled = 0;
			while (queue.Size() > 0)
			{
				if (maxCells && settled >= maxCells) return settled;
				const Node top = queue.Pop();
				const int i = top.i;
				if (fin[i] != Inf || top.d > wk[i]) continue; // already settled, or an outdated entry
				fin[i] = top.d;
				++settled;
				const int cx = i % W, cy = i / W;
				for (int k = 0; k < 4; ++k) // the four neighbours
				{
					int ni;
					switch (k)
					{
					case 0: if (cx + 1 >= W) continue; ni = i + 1; break;
					case 1: if (cx == 0) continue; ni = i - 1; break;
					case 2: if (cy + 1 >= H) continue; ni = i + W; break;
					default: if (cy == 0) continue; ni = i - W; break;
					}
					const float s = c[ni];
					if (s == Inf || fin[ni] != Inf) continue; // blocked, or already settled
					// First-order upwind solution of |grad T| = s from the settled neighbours on each axis
					const int nx = ni % W, ny = ni / W;
					float ax = Inf, ay = Inf;
					if (nx > 0) ax = fin[ni - 1];
					if (nx + 1 < W) ax = (std::min)(ax, fin[ni + 1]);
					if (ny > 0) ay = fin[ni - W];
					if (ny + 1 < H) ay = (std::min)(ay, fin[ni + W]);
					float nd;
					if (ax == Inf) nd = ay + s;
					else if (ay == Inf) nd = ax + s;
					else
					{
						const float diff = std::fabs(ax - ay);
						nd = diff >= s ? (std::min)(ax, ay) + s : (ax + ay + std::sqrt(2.f * s * s - diff * diff)) * 0.5f;
					}
					if (nd < wk[ni]) { wk[ni] = nd; queue.Push({ nd, ni }); }
				}
			}
			Finish(m);
			return settled;
		}

	private:
		struct Node { float d; int i; };

		// Bucket queue (Dial's algorithm): cells are sorted into narrow distance buckets, so adding and taking out cost
		// the same however many cells are waiting. Cells within one bucket come out in any order, which makes distances
		// at most one bucket width (0.02 of a cell) off: far below what steering can notice. Only a window of buckets
		// is in use at a time (one step never costs more than the most expensive cell), so they are reused in a ring.
		class BucketQueue
		{
		public:
			static constexpr float Width = 0.02f;
			void Reset(float maxStep)
			{
				ringSize = (std::size_t)std::ceil(maxStep / Width) + 3;
				if (buckets.size() < ringSize) buckets.resize(ringSize);
				for (std::size_t i = 0; i < ringSize; ++i) buckets[i].clear();
				current = 0; size = 0;
			}
			std::size_t Size() const { return size; }
			void Push(const Node& n)
			{
				std::size_t b = (std::size_t)(n.d / Width);
				if (b < current) b = current; // never behind the bucket being emptied
				buckets[b % ringSize].push_back(n);
				++size;
			}
			Node Pop()
			{
				while (buckets[current % ringSize].empty()) ++current;
				std::vector<Node>& b = buckets[current % ringSize];
				const Node n = b.back(); b.pop_back();
				--size;
				return n;
			}
		private:
			std::vector<std::vector<Node>> buckets;
			std::size_t ringSize = 1, current = 0, size = 0;
		};

		std::shared_ptr<const std::vector<float>> buildCost;
		std::uint32_t buildMapVersion = 0;
		std::vector<float> final_;   // settled costs (Inf until a cell is reached)
		std::vector<float> work;     // best costs found so far
		BucketQueue queue;

		void StartBuild(const Map& m)
		{
			building = true;
			buildMapVersion = m.version;
			buildCost = m.CostMap(radius);
			const std::vector<float>& c = *buildCost;
			const std::size_t n = m.CellCount();
			work.assign(n, Inf);
			final_.assign(n, Inf);
			float maxStep = 1.f;
			for (float v : c) if (v != Inf && v > maxStep) maxStep = v;
			queue.Reset(maxStep);
			// If the destination cell itself is blocked (the target stands in a wall), grow from the nearest free cell.
			int sx = targetCX, sy = targetCY;
			const bool found = NearestCell(m, sx, sy, (std::max)(m.width, m.height), [&c](int i) { return c[i] != Inf; });
			startCX = found ? sx : -1; startCY = found ? sy : -1;
			if (found)
			{
				work[m.Index(sx, sy)] = 0.f;
				queue.Push({ 0.f, m.Index(sx, sy) });
			}
		}

		void Finish(const Map& m)
		{
			dist.swap(final_);
			final_ = std::vector<float>(); work = std::vector<float>(); // free the build memory
			cost = buildCost;
			buildCost.reset();
			building = false;
			builtMapVersion = buildMapVersion;
			ready = true;
			ComputeDirections(m);
		}

		void ComputeDirections(const Map& m)
		{
			const int W = m.width, H = m.height;
			dir.assign(m.CellCount(), Vec2{});
			const float* const c = cost->data();
			const float* const T = dist.data();
			for (int cy = 0; cy < H; ++cy)
				for (int cx = 0; cx < W; ++cx)
				{
					const int i = cy * W + cx;
					const float d = T[i];
					if (c[i] == Inf || d == Inf || d == 0.f) continue;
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
					if (len > 1e-6f) dir[i] = { -gx / len, -gy / len };
				}
		}
	};

	// The answer to "which way from here, and how far?".
	struct Sample
	{
		Vec2 vec;             // unit direction, screen space (+y down); zero if there is none or the mover has arrived
		float distance = Inf; // approximate path length in pixels (a little longer than the real one near walls); Inf if unreachable
		bool reachable = false;
		bool atTarget = false;
		// The destination itself is not usable for this mover (it stands in a wall, or somewhere too narrow for this
		// size), so the path only leads to the nearest usable spot. The mover still gets a direction towards it.
		bool targetBlocked = false;
		// A really clear path: it exists and it leads to the destination itself.
		bool Clear() const { return reachable && !targetBlocked; }
	};

	// Nearest usable cell (free for this size, and connected to the destination) within a few cells of (cx, cy).
	inline bool NearestUsableCell(const Map& m, const Field& f, int& cx, int& cy)
	{
		const int maxRing = 3 + (int)std::ceil(2.f * f.radius / m.cellSize);
		return NearestCell(m, cx, cy, maxRing, [&f](int i) { return f.Usable(i); });
	}

	// Asks a field which way to go from position (px, py). (tx, ty) is the exact destination, for the final approach.
	// Blocked and unreachable cells get no weight in the blend, so directions never lean into walls. A position inside
	// a blocked cell is led out to the nearest usable cell, and a position outside the map is led back in.
	inline Sample SampleField(const Map& m, const Field& f, float px, float py, float tx, float ty)
	{
		Sample s;
		if (!f.ready || !f.hasTarget) return s;

		float wx, wy; // the position, moved inside the map if it is outside
		{
			const float loX = m.originX + 0.5f * m.cellSize, hiX = m.originX + (m.width - 0.5f) * m.cellSize;
			const float loY = m.originY + 0.5f * m.cellSize, hiY = m.originY + (m.height - 0.5f) * m.cellSize;
			wx = (std::min)((std::max)(px, loX), hiX);
			wy = (std::min)((std::max)(py, loY), hiY);
		}
		const float pushX = wx - px, pushY = wy - py; // non-zero only when the position was outside the map
		const bool outside = pushX != 0.f || pushY != 0.f;

		// Position in cell-centre units: the centre of cell (0, 0) is at 0.0
		const float fx = (wx - m.originX) / m.cellSize - 0.5f;
		const float fy = (wy - m.originY) / m.cellSize - 0.5f;
		const int x0 = (int)std::floor(fx), y0 = (int)std::floor(fy);
		const float tfx = fx - x0, tfy = fy - y0;

		float vx = 0.f, vy = 0.f, wsum = 0.f, dsum = 0.f;
		for (int j = 0; j < 2; ++j)
			for (int i = 0; i < 2; ++i)
			{
				const int cx = x0 + i, cy = y0 + j;
				if (!m.InBounds(cx, cy)) continue;
				const int idx = m.Index(cx, cy);
				if (!f.Usable(idx)) continue;
				const float w = (i ? tfx : 1.f - tfx) * (j ? tfy : 1.f - tfy);
				if (w <= 0.f) continue;
				vx += f.dir[idx].x * w; vy += f.dir[idx].y * w;
				dsum += f.dist[idx] * w;
				wsum += w;
			}
		if (wsum > 1e-6f) { vx /= wsum; vy /= wsum; dsum /= wsum; }

		// Is the position inside a blocked cell? Two cases:
		//  - deep inside (all four surrounding cells unusable): head straight for the nearest usable cell;
		//  - only clipping a wall edge (some neighbours usable): keep following the path and add a gentle push out,
		//    so a mover that grazes a corner is nudged away instead of being thrown back and forth.
		const bool deep = wsum <= 1e-6f;
		const bool inside = deep || f.BlockedAt(m, m.CellX(wx), m.CellY(wy));
		if (inside)
		{
			int cx = m.CellX(wx), cy = m.CellY(wy);
			if (!NearestUsableCell(m, f, cx, cy)) { if (deep) return s; }
			else
			{
				float ex = m.CenterX(cx) - wx, ey = m.CenterY(cy) - wy;
				const float el = std::sqrt(ex * ex + ey * ey);
				if (el > 1e-3f) { ex /= el; ey /= el; } else { ex = ey = 0.f; }
				if (deep)
				{
					vx = ex; vy = ey;
					dsum = f.dist[m.Index(cx, cy)] + el / m.cellSize;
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
		s.targetBlocked = f.startCX != f.targetCX || f.startCY != f.targetCY;
		s.distance = dsum * m.cellSize;
		if (outside)
		{
			const float pl = std::sqrt(pushX * pushX + pushY * pushY), vl = std::sqrt(vx * vx + vy * vy);
			if (vl > 1e-6f) { vx /= vl; vy /= vl; }
			vx += pushX / pl; vy += pushY / pl; // come back into the map first
		}
		const float len = std::sqrt(vx * vx + vy * vy);
		if (len > 1e-6f) s.vec = { vx / len, vy / len };

		// Within half a cell of the destination: report arrival and aim at the destination itself (the exact position
		// when it is on a free cell, otherwise the free cell the field grows from), never into a wall.
		s.atTarget = s.distance <= m.cellSize * 0.5f;
		if (s.atTarget && f.startCX >= 0 && !inside && !outside)
		{
			const bool exact = f.startCX == f.targetCX && f.startCY == f.targetCY;
			const float ax = (exact ? tx : m.CenterX(f.startCX)) - px, ay = (exact ? ty : m.CenterY(f.startCY)) - py;
			const float al = std::sqrt(ax * ax + ay * ay);
			s.vec = al > 1.f ? Vec2{ ax / al, ay / al } : Vec2{ 0.f, 0.f };
		}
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
