#pragma once
// Directional pathfinder: the pathfinding itself, in plain C++ without Fusion, so it can be tested on its own.
//
//  PathMap.hpp        the map: cells, obstacles (backdrops and objects), areas to avoid
//  PathField.hpp      a path field: the way to one destination from everywhere, for one object size
//  Crowd.hpp          personal space: objects keeping their distance from each other
//  DebugPictures.hpp  pictures of the map for the debug actions and the on-screen drawing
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

#include "PathMap.hpp"
#include "PathField.hpp"
#include "Crowd.hpp"
#include "DebugPictures.hpp"

namespace FlowPath
{
	class System
	{
	public:
		Map map;
		Crowd crowd;                           // objects with personal space (refreshed every frame by the extension)
		std::unordered_map<std::uint64_t, Field> fields; // remembered destinations: one field per destination cell and size class
		std::uint64_t tick = 0;                // frames counted by Update()
		std::size_t maxFields = 0;             // how many fields to remember; 0 = as many as fit in memoryBudget. The least recently used go first
		std::size_t memoryBudget = 64u << 20;  // bytes the remembered fields may use when maxFields is 0
		std::uint64_t idleTicks = 600;         // fields nobody asked for in this many frames are forgotten
		std::size_t cellsPerFrame = 0;         // 0 = calculate a field completely the moment it is asked for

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
			std::uint64_t key; int cls;
			return Find(SafeCoordinate(tx), SafeCoordinate(ty), radiusPx, key, cls);
		}

		// Which way (and how far) from A to B for an object of the given radius. Positions that are not a number get
		// no path. Asking the same question twice in one frame (HasPath, then Direction, ...) costs only once.
		Sample Query(float ax, float ay, float bx, float by, float radiusPx)
		{
			if (std::isnan(ax) || std::isnan(ay) || std::isnan(bx) || std::isnan(by)) return Sample();
			ax = SafeCoordinate(ax); ay = SafeCoordinate(ay); bx = SafeCoordinate(bx); by = SafeCoordinate(by);
			if (!(radiusPx > 0.f)) radiusPx = 0.f;
			map.Refresh();
			if (last.valid && last.tick == tick && last.mapVersion == map.version && last.cellsPerFrame == cellsPerFrame &&
				last.ax == ax && last.ay == ay && last.bx == bx && last.by == by && last.radius == radiusPx)
				return last.answer;

			const Sample answer = Ask(ax, ay, bx, by, radiusPx);
			last = { true, ax, ay, bx, by, radiusPx, tick, map.version, cellsPerFrame, answer };
			return answer;
		}

		// How many fields may be remembered for the current map.
		std::size_t FieldLimit() const
		{
			if (maxFields) return maxFields;
			const std::size_t perField = map.CellCount() * 12; // cost (4 bytes) + direction (8 bytes) per cell
			return (std::min)((std::size_t)256, (std::max)((std::size_t)4, perField ? memoryBudget / perField : (std::size_t)256));
		}

		// Call once per frame: forgets fields nobody asks for any more and, with a cellsPerFrame limit, continues the
		// calculations within that limit. Only fields that are still being asked for are calculated.
		void Update()
		{
			++tick;
			map.Refresh();
			for (auto it = fields.begin(); it != fields.end();)
				it = (tick - it->second.lastUsed > idleTicks) ? fields.erase(it) : std::next(it);
			if (cellsPerFrame == 0)
				return; // fields are calculated in full when they are asked for

			std::size_t left = cellsPerFrame;
			for (auto& kv : fields)
			{
				Field& f = kv.second;
				// A calculation under way is finished; a new one is only started for a field asked for just now.
				if (!f.building && (!f.NeedsBuild(map) || tick - f.lastUsed > 1)) continue;
				const std::size_t used = f.Step(map, left);
				left = used < left ? left - used : 0;
				if (left == 0) break;
			}
		}

		void ResizeMap(int w, int h, float cell, float ox, float oy)
		{
			map.Resize(w, h, cell, ox, oy);
			fields.clear();
			lastReady.clear();
			last.valid = false;
		}

	private:
		std::unordered_map<int, std::uint64_t> lastReady; // size class -> key of the field last answered from
		struct LastQuestion
		{
			bool valid = false;
			float ax = 0.f, ay = 0.f, bx = 0.f, by = 0.f, radius = 0.f;
			std::uint64_t tick = 0;
			std::uint32_t mapVersion = 0;
			std::size_t cellsPerFrame = 0;
			Sample answer;
		} last;

		Sample Ask(float ax, float ay, float bx, float by, float radiusPx)
		{
			std::uint64_t key; int cls;
			Field* const f = Find(bx, by, radiusPx, key, cls);
			if (f->ready)
			{
				lastReady[cls] = key;
				return SampleField(map, *f, ax, ay, bx, by);
			}
			// Still being calculated over several frames (cellsPerFrame): keep steering with the previous field of this
			// size, a few cells out of date, rather than leaving everybody without a direction.
			const auto prev = lastReady.find(cls);
			if (prev != lastReady.end())
			{
				const auto old = fields.find(prev->second);
				if (old != fields.end() && old->second.ready)
					return SampleField(map, old->second, ax, ay, bx, by);
			}
			return Sample();
		}

		Field* Find(float tx, float ty, float radiusPx, std::uint64_t& key, int& cls)
		{
			map.Refresh();
			float snapped;
			SizeClass(radiusPx, cls, snapped);
			const int cx = (std::min)((std::max)(map.CellX(tx), 0), map.width - 1);
			const int cy = (std::min)((std::max)(map.CellY(ty), 0), map.height - 1);
			// cx and cy are below 2^16 (Map::MaxSide), the size class below 2^20
			key = ((std::uint64_t)cls << 44) | ((std::uint64_t)cy << 22) | (std::uint64_t)cx;
			auto it = fields.find(key);
			if (it == fields.end())
			{
				while (fields.size() >= FieldLimit() && !fields.empty()) EvictOldest();
				it = fields.emplace(key, Field()).first;
				it->second.SetTarget(cx, cy);
				it->second.radius = snapped;
			}
			Field& f = it->second;
			f.lastUsed = tick;
			if (cellsPerFrame == 0) f.Step(map, 0);
			return &f;
		}

		void EvictOldest()
		{
			auto oldest = fields.begin();
			for (auto it = fields.begin(); it != fields.end(); ++it)
				if (it->second.lastUsed < oldest->second.lastUsed) oldest = it;
			if (oldest != fields.end()) fields.erase(oldest);
		}
	};
}
