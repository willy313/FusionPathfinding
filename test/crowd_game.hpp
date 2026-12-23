#pragma once
// A small game for tests and measurements: many objects in a map of rooms walk to one target. In every frame it asks
// the pathfinding what the extension asks it for this event, in the same order (see Handle, PickObjects,
// ReachedDestination and SteerDirection in src):
//    Enemy has a clear path to Player  +  Enemy has NOT reached Player  ->  move in Direction(Enemy, Player, 360)
// Include FlowField.hpp first: which one decides which version of the pathfinding plays.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <random>
#include <vector>

enum class Space { None, Fixed, Range }; // personal space: none, one size, or a size that gives way when it is crowded

struct GameSettings
{
	int objects = 200;
	Space space = Space::None;
	std::size_t cellsPerFrame = 0; // "Limit path calculations per frame"
	std::size_t maxFields = 0;     // how many paths are remembered (0 = as many as the extension remembers)
	bool targetWalks = true;
	bool reachedFirst = false;     // the two conditions of the event the other way round
	int roomsX = 6, roomsY = 4;
};

// How the game asks for a clear path: with HasClearPath, as the extension does, or as versions before it did
struct AskAsExtension
{
	template<class S> static auto Clear(S& s, float ax, float ay, float bx, float by, float r, int target, int) -> decltype(s.HasClearPath(ax, ay, bx, by, r, target))
	{
		return s.HasClearPath(ax, ay, bx, by, r, target);
	}
	template<class S> static bool Clear(S& s, float ax, float ay, float bx, float by, float r, int target, long)
	{
		return s.Query(ax, ay, bx, by, r, target).Clear();
	}
	static void BeforeQuestion(FlowPath::System&) {}
};

template<class Ask = AskAsExtension> class CrowdGame
{
public:
	FlowPath::System sys;
	std::uint64_t fingerprint = 1469598103934665603ull; // of everything that was answered and where everybody went
	// Time spent on pathfinding so far (milliseconds)
	struct Times { double frameStart = 0.0, clearPath = 0.0, reached = 0.0, direction = 0.0; } ms;

	explicit CrowdGame(const GameSettings& settings) : set(settings), random(7)
	{
		MakeRooms();
		sys.cellsPerFrame = set.cellsPerFrame;
		sys.maxFields = set.maxFields;
		objects.resize((std::size_t)set.objects);
		for (std::size_t i = 0; i < objects.size(); ++i)
		{
			objects[i].id = 1000 + (int)i * 65537;
			RandomSpot(objects[i].x, objects[i].y);
		}
		RandomSpot(targetX, targetY);
		RandomSpot(goalX, goalY);
	}

	void Frame()
	{
		if (set.targetWalks) WalkTarget();
		const float bx = std::floor(targetX), by = std::floor(targetY); // (Fusion gives whole positions)
		Measure(ms.frameStart, [&]() { StartFrame(); });
		for (Object& o : objects) o.picked = true;
		const auto keepClear = [&]() { for (Object& o : objects) if (o.picked) o.picked = ClearPath(o, bx, by); };
		const auto dropReached = [&]() { for (Object& o : objects) if (o.picked) o.picked = !Reached(o, bx, by); };
		if (set.reachedFirst) Measure(ms.reached, dropReached);
		Measure(ms.clearPath, keepClear);
		if (!set.reachedFirst) Measure(ms.reached, dropReached);
		Measure(ms.direction, [&]() { for (Object& o : objects) if (o.picked) o.direction = Direction(o, bx, by); });
		for (Object& o : objects)
		{
			Note(o.picked ? 1.f : 0.f);
			if (!o.picked) continue;
			Note(o.direction);
			if (o.direction >= 0.f) Move(o);
			Note(o.x); Note(o.y);
		}
	}

private:
	struct Object { int id = 0; float x = 0.f, y = 0.f, direction = 0.f; bool picked = false; };
	static constexpr float Cell = 16.f, Half = 8.f, PathRadius = 5.6568542f; // (a body of 16 x 16 px, pathfinding size 50%)
	static constexpr int Room = 20, TargetId = 77;                           // cells per room
	GameSettings set;
	std::mt19937 random;
	std::vector<Object> objects;
	float targetX = 0.f, targetY = 0.f, goalX = 0.f, goalY = 0.f;
	std::vector<char> reachedSet;
	bool haveReached = false;

	template<class Work> static void Measure(double& total, Work work)
	{
		const auto start = std::chrono::steady_clock::now();
		work();
		total += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
	}

	// Rooms next to each other, with a door in every wall between two and a few pillars
	void MakeRooms()
	{
		const int w = set.roomsX * Room + 1, h = set.roomsY * Room + 1;
		sys.ResizeMap(w, h, Cell, 0.f, 0.f);
		const auto wall = [&](int x, int y) { FlowPath::CellRect r; r.cx0 = r.cx1 = x; r.cy0 = r.cy1 = y; sys.map.AddObjectCells(r, 1); };
		for (int ry = 0; ry <= set.roomsY; ++ry)
			for (int rx = 0; rx <= set.roomsX; ++rx)
			{
				const int doorX = 2 + (int)(random() % (Room - 7)), doorY = 2 + (int)(random() % (Room - 7));
				const auto isDoor = [](int at, int door) { return at >= door && at < door + 4; };
				for (int i = 0; i < Room; ++i)
				{
					if (rx < set.roomsX && (ry == 0 || ry == set.roomsY || !isDoor(i, doorX))) wall(rx * Room + i, ry * Room);
					if (ry < set.roomsY && i > 0 && (rx == 0 || rx == set.roomsX || !isDoor(i, doorY))) wall(rx * Room, ry * Room + i);
				}
				if (rx < set.roomsX && ry < set.roomsY)
					for (int k = 0; k < 5; ++k) wall(rx * Room + 3 + (int)(random() % (Room - 5)), ry * Room + 3 + (int)(random() % (Room - 5)));
			}
		wall(w - 1, h - 1);
		sys.map.Refresh();
	}
	bool HitsWall(float x, float y) const
	{
		for (const float dy : { 1.f - Half, 0.f, Half - 1.f })
			for (const float dx : { 1.f - Half, 0.f, Half - 1.f })
			{
				const int cx = sys.map.CellX(x + dx), cy = sys.map.CellY(y + dy);
				if (!sys.map.InBounds(cx, cy) || sys.map.obstacle[(std::size_t)sys.map.Index(cx, cy)]) return true;
			}
		return false;
	}
	void RandomSpot(float& x, float& y)
	{
		do
		{
			x = (float)(random() % (unsigned)(sys.map.width * 16));
			y = (float)(random() % (unsigned)(sys.map.height * 16));
		}
		while (HitsWall(x, y));
	}
	void WalkTarget()
	{
		if (std::hypot(goalX - targetX, goalY - targetY) < 24.f) RandomSpot(goalX, goalY);
		const FlowPath::Sample way = sys.Query(targetX, targetY, goalX, goalY, PathRadius);
		targetX += way.vec.x * 3.f; targetY += way.vec.y * 3.f;
	}

	// As Extension::Handle
	void StartFrame()
	{
		if (set.space != Space::None)
		{
			sys.crowd.Clear();
			for (const Object& o : objects)
			{
				FlowPath::Agent a;
				a.id = o.id; a.x = std::floor(o.x); a.y = std::floor(o.y); a.pathR = PathRadius;
				a.r = set.space == Space::Range ? 10.f : Half;
				a.rMin = set.space == Space::Range ? 3.f : -1.f;
				sys.crowd.Add(a);
			}
			sys.crowd.Rebuild();
			sys.UpdateSpacing();
		}
		sys.Update();
		haveReached = false;
	}
	bool ClearPath(const Object& o, float bx, float by)
	{
		Ask::BeforeQuestion(sys);
		return Ask::Clear(sys, std::floor(o.x), std::floor(o.y), bx, by, PathRadius, TargetId, 0);
	}
	bool Reached(const Object& o, float bx, float by)
	{
		const float distance = 16.f;
		if (const FlowPath::Agent* const self = sys.crowd.Find(o.id))
		{
			if (!haveReached) reachedSet = sys.CrowdReached(bx, by, TargetId, distance);
			haveReached = true;
			return reachedSet[(std::size_t)(self - sys.crowd.agents.data())] != 0;
		}
		Ask::BeforeQuestion(sys);
		const FlowPath::Sample s = sys.Query(std::floor(o.x), std::floor(o.y), bx, by, PathRadius, TargetId);
		return s.reachable && s.distance <= distance;
	}
	float Direction(const Object& o, float bx, float by)
	{
		const float x = std::floor(o.x), y = std::floor(o.y);
		Ask::BeforeQuestion(sys);
		FlowPath::Sample s = sys.Query(x, y, bx, by, PathRadius, TargetId);
		if (const FlowPath::Agent* const self = sys.crowd.Find(o.id))
		{
			const FlowPath::Vec2 push = sys.crowd.Separation(*self);
			if (!FlowPath::SeparateWithoutPath(s, push)) FlowPath::ApplyCrowd(sys.map, PathRadius, x, y, s, push);
		}
		const bool onItsWay = s.reachable && !s.atTarget && (s.vec.x != 0.f || s.vec.y != 0.f);
		if (onItsWay && sys.unstick.Note(o.id, x, y, sys.tick))
			sys.unstick.Help(sys.map, o.id, { x - Half, y - Half, x + Half, y + Half }, 360, sys.tick, s);
		return FlowPath::FormatDirection(s, 360);
	}

	// 2 px a frame, sliding along walls
	void Move(Object& o) const
	{
		const float angle = o.direction * 3.14159265f / 180.f;
		const float x = o.x + std::cos(angle) * 2.f, y = o.y - std::sin(angle) * 2.f;
		if (!HitsWall(x, y)) { o.x = x; o.y = y; }
		else if (!HitsWall(x, o.y)) o.x = x;
		else if (!HitsWall(o.x, y)) o.y = y;
	}
	void Note(float v)
	{
		std::uint32_t bits;
		std::memcpy(&bits, &v, sizeof bits);
		fingerprint = (fingerprint ^ bits) * 1099511628211ull;
	}
};
