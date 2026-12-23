#pragma once
// Directional pathfinder: the pathfinding itself, in plain C++ without Fusion, so it can be tested on its own.
//
//  PathMap.hpp        the map: cells, obstacles (backdrops and objects), terrain
//  PathField.hpp      a path field: the way to a destination from everywhere, for one object size
//  Crowd.hpp          personal space: objects keeping their distance from each other
//  Unstick.hpp        freeing objects whose body is stuck against a wall
//  AnswerMemory.hpp   remembers answers, so asking the same several times per frame costs very little
//  DebugPictures.hpp  what the on-screen debug drawing shows (rectangles in frame coordinates)
//  FlowField.hpp      (this file) System: remembers path fields and answers "which way from A to B?"
//
// How it fits together:
//  - An object has a radius: the distance from its hotspot to its farthest edge. For that radius, cells closer than
//    the radius to an obstacle are blocked (the body would not fit), and cells out to twice the radius cost more to
//    cross, which keeps paths (and objects that end up there) away from walls instead of hugging corners.
//  - Radii are rounded up to size classes, so objects of mixed sizes need only a few path fields.
//  - Path fields are made when somebody first asks for a destination, remembered, and shared: every object heading
//    for the same destination cell with the same size class reads the same field. Fields nobody asks for any more
//    are forgotten after a while (the "remembered destinations").
//  - When the map changes, a field is recalculated the next time it is asked for, not before.
//  - Besides "to this destination", a field can lead to the nearest of several destinations (QueryNearest), or
//    away from threats (QueryFleeMany).
//  - Performance settings: destination precision groups nearby destination cells into blocks, so a moving target
//    needs a new field less often; "follow every N frames" keeps a moving target's field for a few frames; a chase
//    range stops fields from growing farther than needed.

#include "PathMap.hpp"
#include "PathField.hpp"
#include "Crowd.hpp"
#include "Unstick.hpp"
#include "AnswerMemory.hpp"
#include "DebugPictures.hpp"

namespace FlowPath
{
	// Identifies a remembered field: what it leads to, for which size class, and with which limits.
	struct FieldKey
	{
		FieldKind kind = FieldKind::Single;
		int cls = 0;       // size class (see System::SizeClass)
		int x = 0, y = 0;  // Single: the destination cell; Flee: the threat's cell; Nearest: the group's id, 0
		int range = 0;     // Single and Nearest: chase range in cells; Flee: safe distance in cells (0 = no limit)
		int extra = 0;     // Flee: the stretch, in hundredths
		bool operator==(const FieldKey& o) const
		{
			return kind == o.kind && cls == o.cls && x == o.x && y == o.y && range == o.range && extra == o.extra;
		}
	};
	struct FieldKeyHash
	{
		std::size_t operator()(const FieldKey& k) const
		{
			std::uint64_t h = (std::uint64_t)k.kind;
			const auto mix = [&h](int v) { h ^= (std::uint64_t)(std::uint32_t)v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2); };
			mix(k.cls); mix(k.x); mix(k.y); mix(k.range); mix(k.extra);
			return (std::size_t)h;
		}
	};

	// One of several destinations, for QueryNearest: an id (the object's Fixed value) and its position.
	struct Target { int id = 0; float x = 0.f, y = 0.f; };

	// Whether a fleeing object still gets anywhere. In a group the first ones take the best spot, and the ones behind
	// them can't get in: their neighbours push them back as hard as the flee direction pulls, so they turn back and
	// forth on the spot for ever. The same happens when others pin it into a corner. Keep one per fleeing object and
	// ask once per answer: true once it has not got at least half a cell closer to where it runs to (Sample::fleeLeft)
	// for `patience` frames. Then it is as far as it can get, like at its best spot. If the flee map changes a lot
	// (a moving threat, a new wall) it starts counting again.
	struct FleeProgress
	{
		float best = Inf;
		std::uint64_t since = 0;
		bool Stalled(const Sample& s, std::uint64_t tick, float cellSize, std::uint64_t patience = 90)
		{
			if (!(s.fleeLeft < Inf)) return false;
			if (best == Inf || s.fleeLeft < best - 0.5f * cellSize || s.fleeLeft > best + 2.f * cellSize)
			{
				best = s.fleeLeft; since = tick;
				return false;
			}
			return tick - since >= patience;
		}
	};

	// ---- The threats one object flees from ----
	// `known` are the threats it was told about before, `seen` the ones it is told about now, both sorted by id (the
	// caller's part for `seen`). Adds the new ones, never the object itself (id `self`, at (x, y)). Threats that no
	// longer exist (exists(id) is false) are kept, as the object keeps running from where they were, until there are
	// more than FewThreats; then they are forgotten, as new bullets every frame would otherwise pile up. Of more than
	// MaxThreats that exist, the nearest are kept. One it already runs from only gives way to one that is clearly nearer:
	// every change of the set means a new calculation, so the set must not change back and forth. Returns whether it changed.
	constexpr std::size_t FewThreats = 32, MaxThreats = 256;
	template<class Exists>
	inline bool AddThreats(std::vector<Target>& known, const std::vector<Target>& seen, int self, float x, float y, Exists exists)
	{
		const auto byId = [](const Target& a, const Target& b) { return a.id < b.id; };
		std::vector<Target> added;
		for (const Target& t : seen)
			if (t.id != self && !std::binary_search(known.begin(), known.end(), t, byId)) added.push_back(t);
		if (added.empty()) return false;
		if (known.size() + added.size() > FewThreats)
			known.erase(std::remove_if(known.begin(), known.end(), [&](const Target& t) { return !exists(t.id); }), known.end());
		if (known.size() + added.size() > MaxThreats)
		{
			// (squared distance, threat), those already known counting as a quarter nearer than they are
			std::vector<std::pair<float, Target>> all;
			const auto consider = [&](const Target& t, float share) {
				const float dx = t.x - x, dy = t.y - y, d = (dx * dx + dy * dy) * share * share;
				all.push_back({ std::isnan(d) ? Inf : d, t });
			};
			for (const Target& t : known) consider(t, 0.75f);
			for (const Target& t : added) consider(t, 1.f);
			std::sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.first != b.first ? a.first < b.first : a.second.id < b.second.id; });
			std::vector<Target> nearest;
			for (std::size_t i = 0; i < MaxThreats; ++i) nearest.push_back(all[i].second);
			std::sort(nearest.begin(), nearest.end(), byId);
			const bool same = nearest.size() == known.size() &&
				std::equal(nearest.begin(), nearest.end(), known.begin(), [](const Target& a, const Target& b) { return a.id == b.id; });
			known.swap(nearest);
			return !same;
		}
		known.insert(known.end(), added.begin(), added.end());
		std::sort(known.begin(), known.end(), byId);
		return true;
	}
	// A number that names this set of threats (sorted by id), so objects that flee from the same ones share one
	// calculation (System::QueryFleeMany). Never 0.
	inline int ThreatGroup(const std::vector<Target>& threats)
	{
		std::uint32_t h = 2166136261u;
		for (const Target& t : threats) { h ^= (std::uint32_t)t.id; h *= 16777619u; }
		return (int)(0x40000000u | (h & 0x3FFFFFFFu));
	}

	class System
	{
	public:
		static constexpr int NoTarget = 0;     // "no object": the target is just a position

		Map map;
		Crowd crowd;                           // objects with personal space (refreshed every frame by the extension)
		Unsticker unstick;                     // which objects on their way do not get anywhere, and helping them
		AnswerMemory answers;                  // the answers of Query, for when the same is asked again
		std::unordered_map<FieldKey, Field, FieldKeyHash> fields; // the remembered destinations
		std::uint64_t tick = 0;                // frames counted by Update()
		std::size_t maxFields = 0;             // how many fields to remember at most; 0 = up to 256
		// The most memory the remembered fields and their cost tables may use (bytes, measured: see PathMemory). When
		// a new calculation would go over it, the field used longest ago is forgotten first; see MakeRoom.
		std::size_t memoryBudget = 64u << 20;
		std::uint64_t idleTicks = 600;         // fields nobody asked for in this many frames are forgotten
		std::size_t cellsPerFrame = 0;         // 0 = calculate a field completely the moment it is asked for
		// However low cellsPerFrame is set, at least this share of the map is worked through per frame, so a path is
		// always ready within MaxBuildFrames frames (half a second); see CellsPerFrame
		static constexpr std::size_t MaxBuildFrames = 30;
		// The cells worked through per frame (0 = no limit): cellsPerFrame, or more if that is too low for the map
		std::size_t CellsPerFrame() const
		{
			if (cellsPerFrame == 0) return 0;
			return (std::max)(cellsPerFrame, (map.CellCount() + MaxBuildFrames - 1) / MaxBuildFrames);
		}

		// Performance settings (the extension's properties). The defaults change nothing.
		int precision = 1;            // "Follow targets every N cells": destinations are grouped into blocks of this many cells
		int followEvery = 1;          // a moving target is followed to a new cell at most every this many frames
		float maxChaseDistance = 0.f; // pixels: paths are only worked out this far from the destination (0 = no limit)
		// Paths round a crowd: objects that have arrived round a destination (see CrowdReached) make their cells cost
		// this much more on the way there, so the ones still coming go round them and the crowd gathers on all
		// sides instead of piling up behind. 0 = off, at most 10 (see CrowdCost()).
		float crowdCost = 6.f;

		// Rounds a radius up to a size class so objects of mixed sizes share fields. Radii larger than the map are
		// all the same (nothing fits), and a radius that is not a number counts as 0.
		void SizeClass(float radiusPx, int& cls, float& snapped) const
		{
			const float step = (std::max)(4.f, map.cellSize * 0.5f);
			const float largest = (float)(map.width + map.height) * map.cellSize;
			cls = radiusPx > 0.f ? (int)std::ceil((std::min)(radiusPx, largest) / step) : 0;
			snapped = cls * step;
		}

		// The field for the cell holding (tx, ty) and the size class of radiusPx, made if it is new. With
		// cellsPerFrame == 0 it is complete when this returns; otherwise it may still be being calculated.
		Field* Acquire(float tx, float ty, float radiusPx)
		{
			++question;
			map.Refresh();
			int cls; float snapped;
			SizeClass(radiusPx, cls, snapped);
			const FieldKey key = SingleKey(SafeCoordinate(tx), SafeCoordinate(ty), cls, NoTarget);
			Field& f = Get(key, snapped);
			Build(f);
			return &f;
		}

		// Which way (and how far) from A to B for an object of the given radius. targetId names the object at B (its
		// Fixed value), so that "update moving targets every N frames" can follow it; NoTarget for a plain position.
		// Positions that are not a number get no path. Asking the same question twice in one frame (HasPath, then
		// Direction, ...) costs only once.
		Sample Query(float ax, float ay, float bx, float by, float radiusPx, int targetId = NoTarget)
		{
			if (!MakeUsable(ax, ay, bx, by, radiusPx)) return Sample();
			map.Refresh();
			const Question q = { ax, ay, bx, by, radiusPx, targetId, tick, map.version, Settings() };
			if (hasLast && q == lastQuestion) return lastAnswer;
			++question;
			hasLast = true;
			lastQuestion = q;
			lastAnswer = AskSingle(ax, ay, bx, by, radiusPx, targetId);
			return lastAnswer;
		}

		// Whether A has a clear path to B: the same as Query(...).Clear(), but much quicker, because the direction and
		// the distance are not worked out. (If those are needed too, for the same object, ask Query for all of it.)
		bool HasClearPath(float ax, float ay, float bx, float by, float radiusPx, int targetId = NoTarget)
		{
			if (!MakeUsable(ax, ay, bx, by, radiusPx)) return false;
			map.Refresh();
			++question;
			const Field* const way = WaysTo(bx, by, radiusPx, targetId).plain;
			return way && !AimFor(*way, bx, by).blocked && HasWay(map, *way, ax, ay);
		}

		// ---- Personal space that gives way ----
		// An object with a smaller minimum personal space (Agent.rMin) keeps its full space while it gets on, and
		// squeezes towards the minimum while it is stuck: it has hardly moved for stuckTicks frames and still
		// overlaps another object (so it only gets as small as the crowd presses it). So a crowd blocking a narrow
		// way packs tighter and lets the others through, and objects arriving at a packed group can come closer. Squeezing takes squeezeTicks frames, growing back (once free
		// again) growTicks, so the spacing changes slowly instead of jumping back and forth.
		int stuckTicks = 30, squeezeTicks = 20, growTicks = 120;
		// Call every frame after crowd.Rebuild(): sets each object's personal space (Agent.r) for this frame. Calling
		// it again in the same frame (the crowd rebuilt after a change) only sets the radii again.
		void UpdateSpacing()
		{
			std::vector<Agent>& agents = crowd.agents;
			// Their current space first, so that "touching" below is measured with everybody's current space
			for (Agent& a : agents)
			{
				if (!(a.rMin < a.rMax)) { a.r = a.rMax; continue; }
				Spacing& s = spacing[a.id];
				if (s.seen + 1 < tick || s.seen == 0) { s = Spacing(); s.ax = a.x; s.ay = a.y; s.anchorTick = tick; }
				s.seen = tick;
				a.r = a.rMax - s.squeeze * (a.rMax - a.rMin);
			}
			for (Agent& a : agents)
			{
				if (!(a.rMin < a.rMax)) continue;
				Spacing& s = spacing[a.id];
				if (s.stepped == tick) continue;
				s.stepped = tick;
				// Getting on: moved more than half its space since the anchor
				const float mx = a.x - s.ax, my = a.y - s.ay;
				if (mx * mx + my * my > 0.25f * a.rMax * a.rMax) { s.ax = a.x; s.ay = a.y; s.anchorTick = tick; }
				// (Looking at its neighbours takes the most time here, so that is only done if it is not getting on)
				const bool gettingOn = tick - s.anchorTick < (std::uint64_t)(std::max)(stuckTicks, 1);
				const bool stuck = !gettingOn && crowd.Touches(a);
				s.squeeze = stuck ? (std::min)(1.f, s.squeeze + 1.f / (float)(std::max)(squeezeTicks, 1))
					: (std::max)(0.f, s.squeeze - 1.f / (float)(std::max)(growTicks, 1));
				a.r = a.rMax - s.squeeze * (a.rMax - a.rMin);
			}
		}

		// Frames without getting closer after which an object touching the clump stops pushing and counts as arrived
		int settleTicks = 60;
		// Which objects of the crowd have reached the destination (bx, by): the ones within `distance` pixels of it
		// by path, and the ones packed in around them (see Crowd::ReachedByPackedClump). One entry per crowd object,
		// in the order of crowd.agents. Call after crowd.Rebuild().
		std::vector<char> CrowdReached(float bx, float by, int targetId, float distance)
		{
			const std::size_t n = crowd.agents.size();
			std::vector<char> core(n, 0), settled(n, 0);
			std::vector<float> dist(n, Inf), joinDist(n, Inf);
			float smallest = Inf, farthest = 0.f;
			for (std::size_t i = 0; i < n; ++i)
			{
				const Agent& a = crowd.agents[i];
				const Sample s = Query(a.x, a.y, bx, by, a.pathR, targetId);
				if (!s.reachable) continue;
				dist[i] = s.distance;
				// Whether it still gets closer: at least half a cell in the last settleTicks frames (along the way
				// round the crowd, if it takes one). When the costs of the way round change, its length jumps without
				// the object moving: measure afresh from there, but keep the time. If the plain path gets longer, the
				// destination moved away: start again.
				const bool route = s.routeLeft < Inf;
				const float left = route ? s.routeLeft : s.distance;
				CrowdWait& w = crowdWait[PairKey(targetId, a.id)];
				if (w.seen + 1 < tick || s.distance > w.plain + 2.f * map.cellSize || (route == w.route && (!route || s.routeBuild == w.build) && left < w.best - 0.5f * map.cellSize))
				{
					w.since = tick;
					w.best = left; w.plain = s.distance;
				}
				else if (route != w.route || (route && s.routeBuild != w.build))
					w.best = left;
				else
					w.plain = (std::min)(w.plain, s.distance);
				// A way round the crowd has just opened up (its way crosses less than half the crowd the plain path
				// does): it can get on again, so measure afresh
				const bool otherWay = route && s.routeCrowdCost <= 3.f * 2.f * CrowdCost();
				if (otherWay && !w.other) { w.since = tick; w.best = left; }
				w.route = route; w.build = s.routeBuild; w.other = otherWay;
				// While it stood still because it had arrived, it was not trying to get closer: that time does not count
				if (w.reachedAt != 0 && w.reachedAt + 1 == tick && w.seen + 1 == tick) ++w.since;
				w.seen = tick;
				settled[i] = tick - w.since >= (std::uint64_t)(std::max)(settleTicks, 0) ? 1 : 0;
				core[i] = s.distance <= distance ? 1 : 0;
				// One that has a way round the crowd (another entrance) takes it instead of queueing behind it
				joinDist[i] = (otherWay && !settled[i] && !core[i]) ? Inf : s.distance;
				smallest = (std::min)(smallest, a.pathR);
				farthest = (std::max)(farthest, s.distance);
			}
			if (smallest == Inf || farthest <= distance) // (nobody can get there, or everybody is)
			{
				RecordCrowd(bx, by, targetId, core, dist);
				for (std::size_t i = 0; i < n; ++i)
					if (core[i]) crowdWait[PairKey(targetId, crowd.agents[i].id)].reachedAt = tick;
				return core;
			}
			// The room within a path distance: how many cells the smallest of them can stand in, per half cell of
			// distance (added up, so cells[b] counts the cells up to b half cells away)
			const float bin = map.cellSize * 0.5f;
			static const std::vector<std::uint32_t> none(1, 0u);
			const std::vector<std::uint32_t>* cells = &none;
			++question; // (a question of its own, after the ones for each object above)
			if (!std::isnan(bx) && !std::isnan(by))
			{
				int cls; float snapped;
				SizeClass(smallest, cls, snapped);
				const FieldKey key = SingleKey(SafeCoordinate(bx), SafeCoordinate(by), cls, targetId);
				Field& f = Get(key, snapped);
				// (Counted only as far as the farthest of them, and no farther than the map reaches: a destination
				// outside the map adds its distance from the map's edge to every path, which can be any length)
				if (const Field* const use = Ready(key, f)) cells = &use->CellsWithin(farthest / bin);
			}
			const float cellArea = map.cellSize * map.cellSize;
			const auto areaWithin = [&](float d) {
				const float b = d / bin;
				return b >= 0.f ? (float)(*cells)[(std::size_t)(std::min)(b, (float)(cells->size() - 1))] * cellArea : 0.f;
			};
			std::vector<char> waiting;
			std::vector<char> reached = crowd.ReachedByPackedClump(core, joinDist, areaWithin, &settled, 1.15f, &waiting);
			// Others queue behind the clump: the ones in front that could still get closer (there is room nearer the
			// destination than they are) move on into it, so they do not block a doorway, until they cannot get
			// closer any more (settled)
			bool queueing = false;
			for (char q : waiting) queueing = queueing || q;
			if (queueing)
			{
				std::vector<std::pair<float, std::size_t>> order;
				for (std::size_t i = 0; i < n; ++i)
					if (reached[i]) order.push_back({ dist[i], i });
				std::sort(order.begin(), order.end());
				float closer = 0.f;
				std::vector<std::size_t> moveOn;
				for (const auto& o : order)
				{
					const Agent& a = crowd.agents[o.second];
					const float fp = Crowd::BodyFootprint(a);
					if (core[o.second] && !settled[o.second] && closer + fp < Crowd::PackedShare * areaWithin(o.first))
						moveOn.push_back(o.second);
					closer += fp;
				}
				for (std::size_t i : moveOn) reached[i] = 0;
			}
			// The cells of the clump and of the queue cost more: the others go round them
			std::vector<char> crowded(reached);
			for (std::size_t i = 0; i < n && i < waiting.size(); ++i) crowded[i] = crowded[i] || waiting[i];
			RecordCrowd(bx, by, targetId, crowded, dist);
			for (std::size_t i = 0; i < n; ++i)
				if (reached[i]) crowdWait[PairKey(targetId, crowd.agents[i].id)].reachedAt = tick;
			return reached;
		}

		// Which way from A to the nearest of several destinations (by path) for an object of the given radius.
		// groupId names the set of destinations (the extension uses the object type): every object of the same size
		// heading for the same group shares one field. nearestId receives the id of the destination it leads to
		// (NoTarget if none can be reached).
		Sample QueryNearest(float ax, float ay, float radiusPx, int groupId, const std::vector<Target>& targets, int* nearestId = nullptr)
		{
			++question;
			if (nearestId) *nearestId = NoTarget;
			if (std::isnan(ax) || std::isnan(ay)) return Sample();
			ax = SafeCoordinate(ax); ay = SafeCoordinate(ay);
			if (!(radiusPx > 0.f)) radiusPx = 0.f;
			map.Refresh();
			int cls; float snapped;
			SizeClass(radiusPx, cls, snapped);
			FieldKey key; key.kind = FieldKind::Nearest; key.cls = cls; key.x = groupId; key.range = ChaseRange();
			Field& f = Get(key, snapped);
			f.closestStart = true;
			HandOverSeeds(f, targets);
			Build(f);
			if (!f.ready) return Sample(); // (a nearest field answers from its previous build while it is rebuilt)

			const int label = OwnerAt(f, ax, ay);
			const Aim aim = NearestAim(f, label, targets);
			const Sample s = SampleField(map, f, ax, ay, aim, Approach());
			if (nearestId && s.reachable && label >= 0) *nearestId = f.seedIds[label];
			return s;
		}

		// Which way to run from the threats (one or more) for an object of the given radius at (ax, ay), along real paths
		// (see "Flee fields" below). The threats' field is the field to the nearest of them, so an object never runs
		// from one threat into another. Once the object is safeDistance pixels from all of them by path (or none of them
		// can reach it), it is safe: the answer then has no direction and atTarget set. safeDistance <= 0 means: as far
		// away as possible. stretch (1 to 10) is how willing the object is to slip past a threat to reach better places:
		// 1 = straight away from it, even into a corner; 1.5 to 2 = breaks out sideways. The answer's distance is the
		// nearest threat's distance to the object by path. groupId names the set of threats (see ThreatGroup): every
		// object of the same size fleeing from the same group with the same settings shares one calculation.
		Sample QueryFleeMany(float ax, float ay, float radiusPx, int groupId, const std::vector<Target>& threats, float safeDistance, float stretch)
		{
			++question;
			if (std::isnan(ax) || std::isnan(ay)) return Sample();
			ax = SafeCoordinate(ax); ay = SafeCoordinate(ay);
			if (!(radiusPx > 0.f)) radiusPx = 0.f;
			map.Refresh();
			int cls; float snapped;
			SizeClass(radiusPx, cls, snapped);
			const FleeSettings fs = MakeFleeSettings(safeDistance, stretch);
			// The field to the nearest threat, out to a little beyond the safe distance
			FieldKey threatKey; threatKey.kind = FieldKind::Nearest; threatKey.cls = cls; threatKey.x = groupId;
			threatKey.y = 1; // (apart from the QueryNearest field of the same group, which has its own range)
			threatKey.range = fs.threatRange;
			Field& threat = Get(threatKey, snapped);
			HandOverSeeds(threat, threats);
			Build(threat);
			return FleeFrom(groupId, threat, ax, ay, cls, snapped, fs);
		}

		// Whether nothing on the map stands between two objects: like LineOfSight, but the cells the two positions are
		// in do not count, so an object pressed against a wall (its hotspot in a wall cell) can still see and be seen.
		bool CanSee(float x0, float y0, float x1, float y1)
		{
			map.Refresh();
			if (!std::isfinite(x0) || !std::isfinite(y0) || !std::isfinite(x1) || !std::isfinite(y1)) return false;
			const int c0 = map.InBounds(map.CellX(x0), map.CellY(y0)) ? map.Index(map.CellX(x0), map.CellY(y0)) : -1;
			const int c1 = map.InBounds(map.CellX(x1), map.CellY(y1)) ? map.Index(map.CellX(x1), map.CellY(y1)) : -1;
			return LineIsClear(map, x0, y0, x1, y1, [&](int i) { return i != c0 && i != c1 && map.obstacle[i] != 0; });
		}

		// Whether nothing on the map stands between two positions (see LineIsClear in PathMap.hpp).
		bool LineOfSight(float x0, float y0, float x1, float y1)
		{
			map.Refresh();
			return FlowPath::LineOfSight(map, x0, y0, x1, y1);
		}

		// How many fields may be remembered (memoryBudget may allow fewer).
		std::size_t FieldLimit() const { return maxFields ? maxFields : 256; }

		// ---- Memory ----
		// The memory the remembered fields use now, in bytes: what each holds (its answers, and a calculation under
		// way) and the tables of cell costs, each counted once however many fields share it.
		std::size_t PathMemory() const
		{
			std::size_t bytes = 0;
			std::vector<const void*> tables;
			const auto table = [&](const std::vector<float>* t) {
				if (std::find(tables.begin(), tables.end(), (const void*)t) != tables.end()) return;
				tables.push_back(t);
				bytes += t->capacity() * sizeof(float);
			};
			for (const auto& kv : fields)
			{
				bytes += kv.second.OwnBytes();
				kv.second.ForEachCostTable(table);
			}
			map.ForEachCostTable(table);
			return bytes;
		}
		// The last frame a field still in use had to be forgotten to stay within memoryBudget (Never if it never
		// happened). Then the same paths are worked out again and again: the budget is too small for this map and
		// these objects.
		static constexpr std::uint64_t Never = ~0ull;
		std::uint64_t memoryFullTick = Never;
		bool MemoryFull(std::uint64_t withinFrames = 60) const { return memoryFullTick != Never && tick - memoryFullTick < withinFrames; }
		// While the memory is full, calculations in one frame stop after about this many maps' worth of cells; the
		// rest wait for the next frame (their objects keep their heading meanwhile), so a too-small budget makes paths
		// react later instead of stalling the game.
		int fullMemoryBuildsPerFrame = 4;

		// How many cells were worked out since the last Update() when they are not spread over frames (cellsPerFrame 0)
		std::size_t CellsBuiltThisFrame() const { return builtThisFrame; }

		// How many finished fields stand in for others of their kind (see lastReady): at most one per field
		std::size_t StandInCount() const { return lastReady.size(); }

		// Call once per frame: forgets fields nobody asks for any more and, with a cellsPerFrame limit, continues the
		// calculations within that limit. Only fields that are still being asked for are calculated.
		void Update()
		{
			++tick;
			for (auto it = crowdWait.begin(); it != crowdWait.end();)
				it = (it->second.seen + 2 < tick) ? crowdWait.erase(it) : std::next(it);
			for (auto it = crowdRoutes.begin(); it != crowdRoutes.end();)
				it = (it->second.tick + 2 < tick) ? crowdRoutes.erase(it) : std::next(it);
			for (auto it = spacing.begin(); it != spacing.end();)
				it = (it->second.seen + 2 < tick) ? spacing.erase(it) : std::next(it);
			unstick.ForgetIdle(tick);
			answers.NextFrame();
			map.Refresh();
			for (auto it = fields.begin(); it != fields.end();)
				it = (tick - it->second.lastUsed > idleTicks) ? fields.erase(it) : std::next(it);
			lastField = nullptr;
			// Stand-ins whose field is gone (every one that is left has a field of its own)
			if (lastReady.size() > fields.size())
			{
				for (auto it = lastReady.begin(); it != lastReady.end();)
					it = fields.count(it->second) ? std::next(it) : lastReady.erase(it);
				lastRecorded = FieldKey();
			}
			builtThisFrame = 0;
			++question; // (a new frame: nothing is in use)
			for (auto it = follows.begin(); it != follows.end();)
				it = (tick - it->second.used > idleTicks) ? follows.erase(it) : std::next(it);
			if (cellsPerFrame == 0)
				return; // fields are calculated in full when they are asked for

			std::size_t left = CellsPerFrame();
			// The fields to work on (forgetting fields to make room must not disturb the walk through them)
			std::vector<std::pair<const FieldKey*, Field*>> todo;
			for (auto& kv : fields)
			{
				Field& f = kv.second;
				// A calculation under way is finished; a new one is only started for a field asked for just now.
				if (f.building || (f.NeedsBuild(map) && tick - f.lastUsed <= 1)) todo.push_back({ &kv.first, &f });
			}
			// Calculations under way first: finishing them frees their working memory
			std::stable_partition(todo.begin(), todo.end(), [](const auto& t) { return t.second->building; });
			// All of them count as in use while this runs, so making room for one never forgets another in the list
			++question;
			for (const auto& t : todo) t.second->question = question;
			bool started = false;
			for (const auto& t : todo)
			{
				Field& f = *t.second;
				started |= f.building;
				// A new calculation only starts if it fits in the memory, or if nothing else is being worked out
				// (so at least one path always gets on); otherwise it waits for a later frame
				if (!f.building && !MakeRoom(f))
				{
					memoryFullTick = tick;
					if (started) continue;
				}
				started = true;
				const std::uint32_t buildsBefore = f.builds;
				const std::size_t used = f.Step(map, left);
				left = used < left ? left - used : 0;
				if (f.builds != buildsBefore) OfferStandIn(*t.first, f);
				if (left == 0) break;
			}
		}

		void ResizeMap(int w, int h, float cell, float ox, float oy)
		{
			map.Resize(w, h, cell, ox, oy);
			ForgetPaths();
		}
		// Another cell size for the same area, keeping the terrain (see Map::SetCellSize)
		void SetCellSize(float cell)
		{
			map.SetCellSize(cell);
			ForgetPaths();
		}
		void ForgetPaths()
		{
			fields.clear();
			lastField = nullptr;
			lastReady.clear();
			lastRecorded = FieldKey();
			follows.clear();
			hasLast = false;
			answers.Clear();
		}

	private:
		// The field key with x and y left out, so the previous field of the same kind can stand in while a new one
		// is calculated over several frames
		std::unordered_map<FieldKey, FieldKey, FieldKeyHash> lastReady;
		// Two numbers as one key
		static std::uint64_t PairKey(int a, int b) { return ((std::uint64_t)(std::uint32_t)a << 32) | (std::uint32_t)b; }
		struct Spacing { float squeeze = 0.f, ax = 0.f, ay = 0.f; std::uint64_t anchorTick = 0, seen = 0, stepped = ~0ull; };
		std::unordered_map<int, Spacing> spacing; // per crowd object with a minimum personal space (UpdateSpacing)
		// Per (destination, crowd object): its best path distance lately (see CrowdReached)
		struct CrowdWait { float best = Inf, plain = Inf; std::uint64_t since = 0, seen = 0, reachedAt = 0; std::uint32_t build = 0; bool route = false, other = false; };
		std::unordered_map<std::uint64_t, CrowdWait> crowdWait;
		FieldKey lastRecorded;
		Field* lastField = nullptr;            // the field Get() returned last (forgotten whenever a field is)
		// Counts questions (each public Query..., CrowdReached, Acquire, and each frame): the fields one uses are
		// marked with its number and never forgotten while it runs (see ForgetOne)
		std::uint64_t question = 0;
		std::uint32_t lastFieldId = 0;         // the number the newest field got (Field::id)
		std::size_t builtThisFrame = 0;        // cells worked out in this frame (see Build)
		FieldKey lastFieldKey;
		// "Update moving targets every N frames": per target object and size class, the cell its path currently leads to
		struct Follow { int cx = 0, cy = 0; std::uint64_t switched = 0, used = 0; };
		std::unordered_map<std::uint64_t, Follow> follows;

		// Makes sure the numbers of a question can be worked with. False if a position is not a number.
		static bool MakeUsable(float& ax, float& ay, float& bx, float& by, float& radiusPx)
		{
			if (std::isnan(ax) || std::isnan(ay) || std::isnan(bx) || std::isnan(by)) return false;
			ax = SafeCoordinate(ax); ay = SafeCoordinate(ay); bx = SafeCoordinate(bx); by = SafeCoordinate(by);
			if (!(radiusPx > 0.f)) radiusPx = 0.f;
			return true;
		}

		struct SettingValues
		{
			std::size_t cellsPerFrame; int precision, followEvery; float maxChase;
			bool operator==(const SettingValues& o) const
			{
				return cellsPerFrame == o.cellsPerFrame && precision == o.precision && followEvery == o.followEvery && maxChase == o.maxChase;
			}
		};
		SettingValues Settings() const { return { cellsPerFrame, precision, followEvery, maxChaseDistance }; }
		// The question Query was asked last, and its answer
		struct Question
		{
			float ax, ay, bx, by, radius;
			int targetId;
			std::uint64_t tick;
			std::uint32_t mapVersion;
			SettingValues settings;
			bool operator==(const Question& q) const
			{
				return tick == q.tick && mapVersion == q.mapVersion && settings == q.settings &&
					ax == q.ax && ay == q.ay && bx == q.bx && by == q.by && radius == q.radius && targetId == q.targetId;
			}
		};
		bool hasLast = false;
		Question lastQuestion = {};
		Sample lastAnswer;

		int Precision() const { return (std::min)((std::max)(precision, 1), 64); }
		// Chase range in cells (0 = no limit). With destination precision, fields grow from the middle of a block,
		// so the range is a block longer.
		int ChaseRange() const
		{
			if (!(maxChaseDistance > 0.f)) return 0;
			const int p = Precision();
			return (int)(std::min)(std::ceil(maxChaseDistance / map.cellSize), 1.0e7f) + (p > 1 ? p : 0);
		}
		// With destination precision: how close to the destination a mover goes straight for it (pixels; 0 = off)
		float Approach() const { const int p = Precision(); return p > 1 ? (p + 1) * map.cellSize : 0.f; }

		int ClampX(int cx) const { return (std::min)((std::max)(cx, 0), map.width - 1); }
		int ClampY(int cy) const { return (std::min)((std::max)(cy, 0), map.height - 1); }
		// Destination precision: the middle cell of the block of cells holding c
		int Snap(int c, int size) const { const int p = Precision(); return p > 1 ? (std::min)(c / p * p + p / 2, size - 1) : c; }
		// The cell a destination in cell (cx, cy) is grouped into (see Snap), for a mover of this radius: the middle of
		// its block, unless a wall is in the way. Next to a wall the middle of the block can be in the wall, or on its
		// other side, and the path would then lead round to that side: there the destination keeps its own cell.
		void SnapCell(int& cx, int& cy, float radius) const
		{
			const int sx = Snap(cx, map.width), sy = Snap(cy, map.height);
			if (sx == cx && sy == cy) return;
			const auto blocked = [&](int i) { return map.BlockedFor(i, radius); };
			if (blocked(map.Index(cx, cy)) || blocked(map.Index(sx, sy)) ||
				!LineIsClear(map, map.CenterX(cx), map.CenterY(cy), map.CenterX(sx), map.CenterY(sy), blocked))
				return;
			cx = sx; cy = sy;
		}
		// The radius a size class stands for (see SizeClass)
		float ClassRadius(int cls) const { return (float)cls * (std::max)(4.f, map.cellSize * 0.5f); }

		// The cell a field for a destination at (x, y) grows from: the destination's cell, grouped into blocks by
		// destination precision, and (for a target object with "update every N frames") the cell it was in up to N
		// frames ago.
		FieldKey SingleKey(float x, float y, int cls, int targetId)
		{
			int cx = ClampX(map.CellX(x)), cy = ClampY(map.CellY(y));
			SnapCell(cx, cy, ClassRadius(cls));
			if (targetId != NoTarget && followEvery > 1)
			{
				const std::uint64_t id = PairKey(targetId, cls);
				const auto found = follows.find(id);
				if (found == follows.end()) follows[id] = { cx, cy, tick, tick };
				else
				{
					Follow& fl = found->second;
					if ((fl.cx != cx || fl.cy != cy) && tick - fl.switched >= (std::uint64_t)followEvery)
					{
						fl.cx = cx; fl.cy = cy; fl.switched = tick;
					}
					fl.used = tick;
					cx = fl.cx; cy = fl.cy;
				}
			}
			FieldKey key; key.kind = FieldKind::Single; key.cls = cls; key.x = cx; key.y = cy; key.range = ChaseRange();
			return key;
		}

		// The remembered field for a key, made if it is new. Fields used by the current question are never forgotten
		// to make room (see MakeRoom), so references to them stay good until the question is answered.
		Field& Get(const FieldKey& key, float snappedRadius)
		{
			if (lastField && key == lastFieldKey) // (the same field is usually asked many times in a row)
			{
				lastField->lastUsed = tick;
				lastField->question = question;
				return *lastField;
			}
			auto it = fields.find(key);
			if (it == fields.end())
			{
				while (fields.size() >= FieldLimit() && ForgetOne()) {}
				it = fields.emplace(key, Field()).first;
				Field& f = it->second;
				f.id = ++lastFieldId;
				f.radius = snappedRadius;
				switch (key.kind)
				{
				case FieldKind::Single: f.SetTarget(key.x, key.y); f.range = (float)key.range; break;
				case FieldKind::Nearest: f.kind = FieldKind::Nearest; f.range = (float)key.range; break;
				case FieldKind::Flee: f.kind = FieldKind::Flee; break;
				}
			}
			it->second.lastUsed = tick;
			it->second.question = question;
			lastField = &it->second;
			lastFieldKey = key;
			return it->second;
		}

		// Works the field out now (unless the calculations are spread over frames: then Update() does).
		void Build(Field& f)
		{
			if (cellsPerFrame != 0) return;
			if (!f.building && f.NeedsBuild(map))
			{
				// While the memory is full, only a few calculations per frame: the others wait for the next one
				if (memoryFullTick == tick && builtThisFrame >= (std::size_t)fullMemoryBuildsPerFrame * map.CellCount()) return;
				MakeRoom(f);
			}
			builtThisFrame += f.Step(map, 0);
		}

		// Before a calculation of f starts: forgets other fields until what it will take (and `extra` bytes more) fits
		// in memoryBudget. Never one used by the current question (f among them); so one question may still need more
		// than the budget, e.g. a single path larger than it, and then gets it. Returns whether it fits.
		bool MakeRoom(const Field& f, std::size_t extra = 0)
		{
			const std::size_t cells = map.CellCount();
			std::size_t need = extra + cells * f.BuildBytesPerCell() + (f.ready ? 0 : cells * f.KeptBytesPerCell());
			if (!map.HasCostMap(f.radius)) need += cells * sizeof(float);
			while (PathMemory() + need > memoryBudget)
				if (!ForgetOne()) return false;
			return true;
		}

		// Forgets one field to make room. Fields used by the current question are never forgotten. Of the others,
		// first the ones nobody asked for in this frame or the last (the longest unused first), then the ones being
		// worked out or standing in for one that is, and only then ones in use: that means the memory is full
		// (memoryFullTick). Returns false if there was nothing to forget.
		bool ForgetOne()
		{
			std::vector<FieldKey> standIns;
			for (const auto& kv : lastReady) standIns.push_back(kv.second);
			auto best = fields.end();
			int bestTier = 3;
			for (auto it = fields.begin(); it != fields.end(); ++it)
			{
				const Field& f = it->second;
				if (f.question == question) continue;
				const bool recent = f.lastUsed + 1 >= tick;
				const bool needed = f.building || std::find(standIns.begin(), standIns.end(), it->first) != standIns.end();
				const int tier = recent ? 2 : (needed ? 1 : 0);
				if (tier < bestTier || (tier == bestTier && f.lastUsed < best->second.lastUsed)) { best = it; bestTier = tier; }
			}
			if (best == fields.end()) return false;
			if (bestTier == 2) memoryFullTick = tick;
			fields.erase(best);
			lastField = nullptr;
			return true;
		}

		// A field just finished in Update stands in for the others of its kind from now on, unless the one standing in
		// was asked for more recently. Without this, a target that moves to another cell before its path is ready
		// would never have one: the finished path is for a cell nobody asks about any more, so it would never be
		// asked for, and only a field asked for while ready becomes the stand-in (Ready).
		void OfferStandIn(const FieldKey& key, const Field& f)
		{
			if (key.kind == FieldKind::Nearest || !f.ready) return;
			FieldKey family = key;
			family.x = family.y = 0;
			const auto prev = lastReady.find(family);
			if (prev != lastReady.end())
			{
				const auto old = fields.find(prev->second);
				if (old != fields.end() && old->second.ready && old->second.lastUsed > f.lastUsed) return;
			}
			lastReady[family] = key;
			lastRecorded = FieldKey(); // (Ready records the next field asked for again)
		}

		// The field to answer from: this one once it is ready, otherwise the previous one of the same kind (being
		// calculated over several frames: steering a few cells out of date beats leaving everybody without a
		// direction). Null if neither is ready.
		const Field* Ready(const FieldKey& key, const Field& f)
		{
			FieldKey family = key;
			family.x = family.y = 0;
			if (f.ready)
			{
				if (key.kind != FieldKind::Nearest && !(key == lastRecorded))
				{
					lastReady[family] = key;
					lastRecorded = key; // (the same field is usually asked many times in a row)
				}
				return &f;
			}
			const auto prev = lastReady.find(family);
			if (prev == lastReady.end()) return nullptr;
			const auto old = fields.find(prev->second);
			if (old == fields.end() || !old->second.ready) return nullptr;
			old->second.question = question; // (not to be forgotten while this question still reads it)
			return &old->second;
		}

		// The fields that lead to B for this size, worked out if needed. Null while there is none that is ready.
		struct Ways
		{
			const Field* plain = nullptr;      // the way there
			const Field* roundCrowd = nullptr; // the way there round the crowd that stands at B, if there is one
		};
		// Every question about a way to B comes through here, also one that needs only the plain way: the moment the way
		// round the crowd is brought up to date decides how the crowd moves, so it must not depend on what is asked.
		Ways WaysTo(float bx, float by, float radiusPx, int targetId)
		{
			int cls; float snapped;
			SizeClass(radiusPx, cls, snapped);
			const FieldKey key = SingleKey(bx, by, cls, targetId);
			Ways ways;
			if (const CrowdRoute* const crowdAtB = CrowdAt(bx, by, targetId))
				ways.roundCrowd = WayRoundCrowd(*crowdAtB, key, snapped);
			Field& f = Get(key, snapped);
			Build(f);
			ways.plain = Ready(key, f);
			return ways;
		}

		Sample AskSingle(float ax, float ay, float bx, float by, float radiusPx, int targetId)
		{
			const Ways ways = WaysTo(bx, by, radiusPx, targetId);
			if (!ways.plain) return Sample();
			AnswerSource source;
			source.ax = ax; source.ay = ay; source.bx = bx; source.by = by;
			source.approach = Approach();
			source.mapVersion = map.version;
			source.field = ways.plain->id; source.builds = ways.plain->builds;
			if (ways.roundCrowd) { source.crowdField = ways.roundCrowd->id; source.crowdBuilds = ways.roundCrowd->builds; }
			return answers.Get(source, [&]() { return WorkOut(ways, ax, ay, bx, by); });
		}

		// The answer the fields give for the way from A to B. With a crowd round B, the way there goes round it (only the
		// direction: distances, and whether it has arrived, stay those of the plain path).
		Sample WorkOut(const Ways& ways, float ax, float ay, float bx, float by) const
		{
			Sample s = SampleField(map, *ways.plain, ax, ay, AimFor(*ways.plain, bx, by), Approach());
			if (!ways.roundCrowd || !s.reachable || s.atTarget) return s;
			const Field& round = *ways.roundCrowd;
			const Sample around = SampleField(map, round, ax, ay, AimFor(round, bx, by), Approach());
			if (!around.reachable || (around.vec.x == 0.f && around.vec.y == 0.f)) return s;
			s.vec = around.vec;
			s.routeLeft = around.distance;
			s.routeBuild = round.builds;
			const int here = map.Index(ClampX(map.CellX(ax)), ClampY(map.CellY(ay)));
			s.routeCrowdCost = round.viaExtra.empty() ? 0.f : round.viaExtra[(std::size_t)here];
			return s;
		}

		// ---- Paths round a crowd ----
		// Per destination: the cells where the crowd that has arrived, or queues, stands (cell index, extra cost), recorded by
		// CrowdReached every frame it is asked.
		struct CrowdRoute { std::vector<std::pair<int, float>> cells; std::uint64_t hash = 0, tick = 0; int rangeCells = 0; };
		std::unordered_map<std::int64_t, CrowdRoute> crowdRoutes;
		std::int64_t RouteKey(float bx, float by, int targetId) const
		{
			if (targetId != NoTarget) return targetId;
			return -2 - (std::int64_t)map.Index(ClampX(map.CellX(SafeCoordinate(bx))), ClampY(map.CellY(SafeCoordinate(by))));
		}
		// The crowd standing round a destination, if there is one now (and paths go round crowds)
		const CrowdRoute* CrowdAt(float bx, float by, int targetId) const
		{
			if (CrowdCost() <= 0.f) return nullptr;
			const auto r = crowdRoutes.find(RouteKey(bx, by, targetId));
			return r != crowdRoutes.end() && tick - r->second.tick <= 1 && !r->second.cells.empty() ? &r->second : nullptr;
		}
		// The field that goes round a crowd to the destination `plain` leads to (null if it is not ready)
		const Field* WayRoundCrowd(const CrowdRoute& crowdAtB, const FieldKey& plain, float snappedRadius)
		{
			FieldKey key = plain;
			key.extra = 1;
			Field& f = Get(key, snappedRadius);
			// Worked out only as far as the crowd needs (see RecordCrowd), and a quarter farther: so a crowd that
			// spreads out a little stays within it
			const float need = (float)(plain.range > 0 ? (std::min)(plain.range, crowdAtB.rangeCells) : crowdAtB.rangeCells);
			// New costs, or a longer way, at most every few frames: each one means working the path out again
			if ((f.extraHash != crowdAtB.hash || need > f.range) && (f.extraTick == 0 || tick - f.extraTick >= CrowdEvery()))
			{
				f.range = plain.range > 0 ? (std::min)((float)plain.range, need * 1.25f) : need * 1.25f;
				f.SetExtraCost(crowdAtB.cells);
				f.extraHash = crowdAtB.hash; f.extraTick = tick;
			}
			Build(f);
			return Ready(key, f);
		}
		// crowdCost as used: 0 to 10 (not a number counts as 0, off)
		float CrowdCost() const { return crowdCost > 0.f ? (std::min)(crowdCost, 10.f) : 0.f; }
		// The crowd's costs change at most this often (frames): never more often than moving targets are followed
		std::uint64_t CrowdEvery() const { return (std::uint64_t)(std::max)(10, followEvery); }
		void RecordCrowd(float bx, float by, int targetId, const std::vector<char>& reached, const std::vector<float>& dist)
		{
			const float extra = CrowdCost();
			if (extra <= 0.f) return;
			std::unordered_map<int, float> add;
			float farthest = 0.f;
			for (std::size_t i = 0; i < reached.size() && i < crowd.agents.size(); ++i)
			{
				if (!reached[i]) continue;
				const Agent& a = crowd.agents[i];
				if (i < dist.size() && dist[i] < Inf) farthest = (std::max)(farthest, dist[i]);
				// the cells its personal space covers (at least the one it stands in)
				const float r = (std::max)(a.rMax, a.pathR);
				const int cx0 = ClampX(map.CellX(a.x - r)), cx1 = ClampX(map.CellX(a.x + r));
				const int cy0 = ClampY(map.CellY(a.y - r)), cy1 = ClampY(map.CellY(a.y + r));
				const int own = map.Index(ClampX(map.CellX(a.x)), ClampY(map.CellY(a.y)));
				for (int cy = cy0; cy <= cy1; ++cy)
					for (int cx = cx0; cx <= cx1; ++cx)
					{
						const float dx = map.CenterX(cx) - a.x, dy = map.CenterY(cy) - a.y;
						const int idx = map.Index(cx, cy);
						if (idx != own && dx * dx + dy * dy > r * r) continue;
						float& v = add[idx];
						v = (std::min)(v + extra, 2.f * extra); // (crowded cells: a little more, not without limit)
					}
			}
			CrowdRoute& route = crowdRoutes[RouteKey(bx, by, targetId)];
			route.cells.assign(add.begin(), add.end());
			std::sort(route.cells.begin(), route.cells.end());
			std::uint64_t h = 1469598103934665603ull;
			for (const auto& c : route.cells)
			{
				h ^= (std::uint64_t)(std::uint32_t)c.first; h *= 1099511628211ull;
				h ^= (std::uint64_t)(std::uint32_t)(c.second * 4.f); h *= 1099511628211ull;
			}
			route.hash = h == 0 ? 1 : h;
			route.tick = tick;
			// How far the way round is worked out (beyond that, the plain path is used): far enough to find a way
			// round that is no longer than going through the crowd with its extra costs
			route.rangeCells = (int)(std::min)((1.f + 2.f * extra) * farthest / map.cellSize + 8.f, 1.0e7f);
		}

		// Where a mover on its way to (x, y) finally heads in a field that leads there (see AimAt).
		Aim AimFor(const Field& f, float x, float y) const { return AimAt(f, x, y, f.startCX, f.startCY); }
		// Where to aim for a destination at (x, y): the exact position when its cell is usable in this field,
		// otherwise the nearest usable cell (or the cell the field grows from, (fallbackCX, fallbackCY)).
		// A destination whose own cell is not usable still counts as reachable (not `blocked`) when the mover can
		// touch it from the nearest usable cell: within its radius and a cell of that cell, with nothing in the way. A big mover
		// keeps its middle off the walls, so a target standing against a wall is out of reach of its middle, but
		// not of its body.
		Aim AimAt(const Field& f, float x, float y, int fallbackCX, int fallbackCY) const
		{
			Aim aim;
			int cx = ClampX(map.CellX(x)), cy = ClampY(map.CellY(y));
			if (f.Usable(map.Index(cx, cy)))
			{
				aim.valid = true; aim.x = x; aim.y = y;
				return aim;
			}
			aim.blocked = true;
			if (NearestUsableCell(map, f, cx, cy, f.kind == FieldKind::Single || f.closestStart))
			{
				// (NearestUsableCell only gives a cell with a straight line to the destination's cell.) Measured to the
				// nearest point of that cell, as the mover can stand anywhere in it: a destination just above a wall
				// whose cell the wall only clips is still within reach of the free cells above.
				const float h = 0.5f * map.cellSize;
				const float nx = (std::min)((std::max)(x, map.CenterX(cx) - h), map.CenterX(cx) + h);
				const float ny = (std::min)((std::max)(y, map.CenterY(cy) - h), map.CenterY(cy) + h);
				const float dx = nx - x, dy = ny - y, reach = f.radius + map.cellSize;
				if (dx * dx + dy * dy <= reach * reach && map.InBounds(map.CellX(x), map.CellY(y))) aim.blocked = false;
			}
			else
			{
				if (fallbackCX < 0) return aim; // nowhere to go
				cx = fallbackCX; cy = fallbackCY;
			}
			aim.valid = true; aim.x = map.CenterX(cx); aim.y = map.CenterY(cy);
			return aim;
		}

		// ---- Nearest of several destinations ----
		// Hands the destinations' current cells to the field (once per frame) when they changed: at once when one was
		// added or removed or the map changed, and at most every followEvery frames when they only moved.
		void HandOverSeeds(Field& f, const std::vector<Target>& targets)
		{
			if (f.seedsChecked == tick && f.hasTarget) return;
			f.seedsChecked = tick;
			std::vector<Seed> seeds;
			seeds.reserve(targets.size());
			for (const Target& t : targets)
			{
				if (std::isnan(t.x) || std::isnan(t.y)) continue;
				Seed sd;
				sd.cx = ClampX(map.CellX(t.x));
				sd.cy = ClampY(map.CellY(t.y));
				SnapCell(sd.cx, sd.cy, f.radius);
				sd.id = t.id;
				seeds.push_back(sd);
			}
			const std::vector<Seed>& old = f.appliedSeeds;
			bool sameIds = seeds.size() == old.size(), sameCells = sameIds;
			for (std::size_t i = 0; sameIds && i < seeds.size(); ++i)
			{
				sameIds = seeds[i].id == old[i].id;
				sameCells = sameCells && sameIds && seeds[i].cx == old[i].cx && seeds[i].cy == old[i].cy;
			}
			const bool due = !f.hasTarget || !sameIds || f.seedsMapVersion != map.version ||
				(!sameCells && tick - f.seedsTick >= (std::uint64_t)(std::max)(followEvery, 1));
			if (!due) return;
			// Room for the lists themselves (kept twice until the field is worked out, which can be some frames later)
			while (PathMemory() + 2 * seeds.size() * sizeof(Seed) > memoryBudget && ForgetOne()) {}
			f.appliedSeeds = seeds;
			f.seedsTick = tick;
			f.seedsMapVersion = map.version;
			f.SetSeeds(std::move(seeds));
		}

		// Which destination the position leads to (an index into the field's lists, -1 if none).
		int OwnerAt(const Field& f, float x, float y) const
		{
			int cx, cy;
			if (!StartCell(map, f, x, y, cx, cy)) return -1;
			return f.owner[map.Index(cx, cy)];
		}

		Aim NearestAim(const Field& f, int label, const std::vector<Target>& targets) const
		{
			if (label < 0 || label >= (int)f.seedIds.size() || f.seedStart[label] < 0) return Aim();
			const int id = f.seedIds[label];
			const int startCX = f.seedStart[label] % map.width, startCY = f.seedStart[label] / map.width;
			// its current position (usually at the same place in the list as when the field was built)
			const Target* t = (label < (int)targets.size() && targets[label].id == id) ? &targets[label] : nullptr;
			for (std::size_t i = 0; !t && i < targets.size(); ++i)
				if (targets[i].id == id) t = &targets[i];
			if (!t || std::isnan(t->x) || std::isnan(t->y))
			{
				// gone since: head for where it was
				Aim aim; aim.valid = true; aim.blocked = !f.seedFree[label];
				aim.x = map.CenterX(startCX); aim.y = map.CenterY(startCY);
				return aim;
			}
			return AimAt(f, SafeCoordinate(t->x), SafeCoordinate(t->y), startCX, startCY);
		}

		// ---- Flee fields ----
		struct FleeSettings { float safe; float stretch; int safeCells; int threatRange; };
		FleeSettings MakeFleeSettings(float safeDistance, float stretch) const
		{
			FleeSettings fs;
			fs.safe = (std::isfinite(safeDistance) && safeDistance > 0.f) ? safeDistance : 0.f;
			fs.stretch = std::isfinite(stretch) ? (std::min)((std::max)(stretch, 1.f), 10.f) : 1.f;
			fs.safeCells = fs.safe > 0.f ? (int)(std::min)(std::ceil(fs.safe / map.cellSize), 1.0e7f) : 0;
			fs.threatRange = fs.safeCells > 0 ? fs.safeCells + 2 + (Precision() > 1 ? Precision() : 0) : 0;
			return fs;
		}

		// The answer for an object at (ax, ay) fleeing from the threats of the field `threat` (see QueryFleeMany).
		Sample FleeFrom(int groupId, Field& threat, float ax, float ay, int cls, float snapped, const FleeSettings& fs)
		{
			FieldKey fleeKey; fleeKey.kind = FieldKind::Flee; fleeKey.cls = cls; fleeKey.range = fs.safeCells;
			fleeKey.extra = (int)std::lround(fs.stretch * 100.f);
			fleeKey.x = groupId;
			Field& flee = Get(fleeKey, snapped);
			// Its starting values are one per cell, made from the threat's field: room for them first (a flee field
			// for every safe distance and stretch asked for would otherwise pile up while waiting to be worked out)
			if (FleeNeedsSeeds(flee, threat))
				MakeRoom(flee, map.CellCount() * sizeof(Seed));
			PrepareFlee(flee, threat, (float)fs.safeCells, fs.stretch);
			Build(flee);

			// Safe already? Judged on the threat's own field, by path cost like the flee map (slow terrain counts as
			// farther, fast terrain as nearer)
			if (!threat.ready) return Sample();
			const Sample fromThreat = SampleField(map, threat, ax, ay, Aim(), 0.f, true);
			if (!fromThreat.reachable || (fs.safe > 0.f && fromThreat.distance >= fs.safe))
			{
				Sample s;
				s.reachable = true; s.atTarget = true; s.safe = true; s.distance = fromThreat.distance;
				return s;
			}
			const Field* const fl = Ready(fleeKey, flee);
			if (!fl) return Sample();
			Sample s = SampleField(map, *fl, ax, ay, Aim());
			s.fleeLeft = s.distance;
			s.distance = fromThreat.distance;
			if (!s.reachable) return s;
			if ((s.vec.x == 0.f && s.vec.y == 0.f) || AtBestSpot(*fl, ax, ay))
			{
				// Nowhere better to go (the farthest spot it can reach, or cornered): arrived. Without this the object
				// would keep pushing into the edge of the map or a wall there, or turn back and forth around the spot.
				s.vec = Vec2(); s.atTarget = true;
				return s;
			}
			// A flee route often turns sharply around the end of a wall; keep the object from cutting into it.
			ApplyWallGuard(map, snapped, ax, ay, s);
			return s;
		}

		// Whether the flee field's starting values are to be made (again) from the threat's field, which is ready.
		bool FleeNeedsSeeds(const Field& flee, const Field& threat) const
		{
			if (flee.hasTarget && flee.sourceBuilds == threat.builds) return false; // already made from this
			return threat.ready && threat.builtMapVersion == map.version;          // (else wait for the threat's field)
		}
		// Known from roguelike games as a "flee map". Start from the threat's field, where each cell holds its distance
		// from the threat, D. Turn it upside down and stretch it: every cell starts at stretch * (safe - D), so the
		// cells farthest from the threat start lowest, and every cell at the safe distance or beyond (or out of the
		// threat's reach) starts at 0. Then the same calculation as for any path runs from all these starting values
		// at once: each cell ends up with "how cheaply can I get from here to somewhere far from the threat". Going
		// downhill on that leads away from the threat, around walls and out of dead ends: a dead end only scores well
		// if it really is far away, and with a larger stretch a route past the threat to open space beats backing into
		// a corner.
		void PrepareFlee(Field& flee, const Field& threat, float safeCells, float k) const
		{
			if (!FleeNeedsSeeds(flee, threat)) return;
			const std::vector<float>& D = threat.dist;
			const std::vector<float>& c = *threat.cost;
			// Beyond the farthest cell the threat reaches, a larger safe distance only adds the same amount to every
			// cell, which changes nothing: so it is capped there (that keeps the starting costs, and the work, small).
			float farthest = 0.f;
			for (float d : D) if (d != Inf && d > farthest) farthest = d;
			const float cap = safeCells > 0.f ? (std::min)(safeCells, farthest) : farthest;
			// A slope of exactly 1 would make the result just "cap - D" again, the plain distance, whose dead ends and
			// pockets (any spot next to a wall that is a little farther than its neighbours) would stop the object
			// there. A little more than 1 lets really far places pull from a distance, so stretch 1 still means "straight
			// away" but not "into the nearest pocket".
			const float slope = k + 0.25f;
			std::vector<Seed> seeds;
			seeds.reserve(D.size());
			for (std::size_t i = 0; i < D.size(); ++i)
			{
				if (c[i] == Inf) continue; // blocked for this size
				const float d = (D[i] == Inf || D[i] > cap) ? cap : D[i];
				Seed sd;
				sd.cx = (int)(i % (std::size_t)map.width); sd.cy = (int)(i / (std::size_t)map.width);
				sd.cost = slope * (cap - d);
				seeds.push_back(sd);
			}
			flee.SetSeeds(std::move(seeds));
			flee.sourceBuilds = threat.builds;
		}

		// Whether no cell within two cells of (x, y), reachable in a straight line, leads lower on the flee field.
		bool AtBestSpot(const Field& f, float x, float y) const
		{
			int cx, cy;
			if (!StartCell(map, f, x, y, cx, cy)) return false;
			const float here = f.dist[map.Index(cx, cy)];
			const auto blocked = [&f](int i) { return f.BlockedAt(i); };
			for (int dy = -2; dy <= 2; ++dy)
				for (int dx = -2; dx <= 2; ++dx)
				{
					const int nx = cx + dx, ny = cy + dy;
					if ((dx == 0 && dy == 0) || !map.InBounds(nx, ny)) continue;
					const int j = map.Index(nx, ny);
					if (f.Usable(j) && f.dist[j] < here - 0.05f &&
						LineIsClear(map, map.CenterX(cx), map.CenterY(cy), map.CenterX(nx), map.CenterY(ny), blocked))
						return false;
				}
			return true;
		}

	};

	// The status lines at the top left of the on-screen debug drawing (frame coordinates x, y): how many paths are
	// remembered and how much memory they use (red while it is full), and what the pathfinder had to change.
	inline void CollectDebugStatus(const System& s, int x, int y, std::vector<DebugFill>& out, const char* problem = nullptr)
	{
		const Rgba white{ 255, 255, 255, 255 }, red{ 255, 70, 70, 255 }, yellow{ 255, 210, 0, 255 };
		const bool full = s.MemoryFull();
		char line[128];
		std::snprintf(line, sizeof line, "PATHS %zu  MEMORY %.1f/%.0f MB", s.fields.size(), s.PathMemory() / 1048576.0, s.memoryBudget / 1048576.0);
		CollectDebugText(x, y, line, full ? red : white, out);
		const int step = DebugCharHeight + 4;
		if (full)
			CollectDebugText(x, y += step, "PATH MEMORY LIMIT REACHED: PATHS RECALCULATED EVERY FRAME", red, out);
		if (s.map.cellSize != s.map.requestedCellSize)
		{
			std::snprintf(line, sizeof line, "CELL SIZE RAISED FROM %.0f TO %.0f (MAP TOO BIG)", s.map.requestedCellSize, s.map.cellSize);
			CollectDebugText(x, y += step, line, yellow, out);
		}
		if (problem)
			CollectDebugText(x, y += step, problem, red, out);
	}
}
