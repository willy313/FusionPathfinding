#include "Common.hpp"

// The expressions, in the order of the expression menu (which is also the order of their IDs).
//
// Objects are passed as Fixed values (Fixed("Enemy") in the expression editor), so an expression is worked out for
// one instance at a time. The helpers they share (Resolve, SteerDirection, AskNearest, ...) are in Extension.cpp.
// Every expression is wrapped in FP_TRY / FP_CATCH: a C++ exception becomes a warning and the expression gives its
// "nothing" value (-1, 0 or "").

///
/// OBSTACLES
///

// 1 if the cell at this position holds an obstacle (outside the map counts as one), else 0.
int Extension::IsObstacle(float x, float y)
{
	FP_TRY
	sys.map.Refresh();
	return sys.map.IsObstacle(sys.map.CellX(x), sys.map.CellY(y)) ? 1 : 0;
	FP_CATCH("IsObstacle", 0)
}

// How many cells hold an obstacle (a backdrop or an object).
int Extension::ObstacleCells()
{
	FP_TRY
	sys.map.Refresh();
	return sys.map.ObstacleCount();
	FP_CATCH("ObstacleCells", 0)
}

///
/// TERRAIN
///

// The name of the terrain at a position ("" where there is none, or outside the map).
const TCHAR* Extension::TerrainAt(float x, float y)
{
	std::string name;
	FP_TRY
	sys.map.Refresh();
	const int cx = sys.map.CellX(x), cy = sys.map.CellY(y);
	if (sys.map.InBounds(cx, cy))
		name = sys.map.TerrainName(sys.map.TerrainTypeFor(sys.map.Index(cx, cy)));
	FP_CATCH("TerrainAt", Runtime.CopyString(_T("")))
	return Runtime.CopyString(DarkEdif::UTF8ToTString(name).c_str());
}

// The terrain's cost multiplier at a position (1 where there is none, or outside the map).
float Extension::TerrainCostAt(float x, float y)
{
	FP_TRY
	sys.map.Refresh();
	const int cx = sys.map.CellX(x), cy = sys.map.CellY(y);
	return sys.map.InBounds(cx, cy) ? sys.map.TerrainCostFor(sys.map.Index(cx, cy)) : 1.f;
	FP_CATCH("TerrainCostAt", 1.f)
}

///
/// PATHFINDER: DIRECTION
///
/// Every question goes to the path field of the target's cell (made on first use and shared by everyone heading
/// there), so the cost per call stays the same however many objects ask. Asking HasPath, PathDistance and Direction
/// for the same two objects in one frame works the path out once (see System::Query in FlowField.hpp).
///
/// The object versions give the object's own current direction when there is no direction to give (no path, or
/// arrived), so it keeps its heading; the position versions give -1 then.

float Extension::Direction(int fixedA, int fixedB, int directions)
{
	FP_TRY
	float ax, ay, ar, bx, by, br;
	int currentDir = -1;
	if (!Resolve(fixedA, ax, ay, ar, &currentDir) || !Resolve(fixedB, bx, by, br))
		return -1.f;
	return SteerDirection(fixedA, ax, ay, ar, currentDir, sys.Query(ax, ay, bx, by, ar, fixedB), directions);
	FP_CATCH("Direction", -1.f)
}

float Extension::DirectionAt(float ax, float ay, float bx, float by, float radius, int directions)
{
	FP_TRY
	return FlowPath::FormatDirection(sys.Query(ax, ay, bx, by, radius), directions);
	FP_CATCH("DirectionAt", -1.f)
}

// Towards whichever instance of the target object is nearest by path (any instance's Fixed value stands for all).
float Extension::DirectionToNearest(int fixedA, int fixedAnyTarget, int directions)
{
	FP_TRY
	float ax, ay, ar;
	int currentDir = -1;
	const FlowPath::Sample s = AskNearest(fixedA, fixedAnyTarget, ax, ay, ar, &currentDir, nullptr);
	if (!s.reachable && currentDir < 0)
		return -1.f;
	return SteerDirection(fixedA, ax, ay, ar, currentDir, s, directions);
	FP_CATCH("DirectionToNearest", -1.f)
}

///
/// PATHFINDER: DIRECTION WHEN FLEEING
///

// The direction for an object that was told to flee ("Make object flee from object"); once it is safe (or was never
// told to flee), its own current direction, like Direction once arrived. The "is fleeing" condition tells which.
float Extension::FleeingDirection(int fixedA, int directions)
{
	FP_TRY
	float ax, ay, ar;
	int currentDir = -1;
	if (!Resolve(fixedA, ax, ay, ar, &currentDir))
		return -1.f;
	FlowPath::Sample s;
	StillFleeing(fixedA, ax, ay, ar, &s);
	return SteerDirection(fixedA, ax, ay, ar, currentDir, s, directions);
	FP_CATCH("FleeingDirection", -1.f)
}

///
/// PATHFINDER: DISTANCE
///

// The length of the path in pixels, or -1 if there is none.
float Extension::PathDistance(int fixedA, int fixedB)
{
	FP_TRY
	float ax, ay, ar, bx, by, br;
	if (!Resolve(fixedA, ax, ay, ar) || !Resolve(fixedB, bx, by, br))
		return -1.f;
	const FlowPath::Sample s = sys.Query(ax, ay, bx, by, ar, fixedB);
	return s.reachable ? s.distance : -1.f;
	FP_CATCH("PathDistance", -1.f)
}

float Extension::PathDistanceAt(float ax, float ay, float bx, float by, float radius)
{
	FP_TRY
	const FlowPath::Sample s = sys.Query(ax, ay, bx, by, radius);
	return s.reachable ? s.distance : -1.f;
	FP_CATCH("PathDistanceAt", -1.f)
}

// The path length to the nearest instance, or -1 if none can be reached.
float Extension::DistanceToNearest(int fixedA, int fixedAnyTarget)
{
	FP_TRY
	float ax, ay, ar;
	const FlowPath::Sample s = AskNearest(fixedA, fixedAnyTarget, ax, ay, ar, nullptr, nullptr);
	return s.reachable ? s.distance : -1.f;
	FP_CATCH("DistanceToNearest", -1.f)
}

// The Fixed value of the nearest instance (by path), or -1 if none can be reached.
int Extension::NearestTarget(int fixedA, int fixedAnyTarget)
{
	FP_TRY
	float ax, ay, ar;
	int id = FlowPath::System::NoTarget;
	AskNearest(fixedA, fixedAnyTarget, ax, ay, ar, nullptr, &id);
	return id != FlowPath::System::NoTarget ? id : -1;
	FP_CATCH("NearestTarget", -1)
}

// 1 if the object has reached its destination (see ReachedDestination in Extension.cpp), otherwise 0.
int Extension::HasReached(int fixedA, int fixedB, int distance)
{
	FP_TRY
	float ax, ay, ar, bx, by, br;
	if (!Resolve(fixedA, ax, ay, ar) || !Resolve(fixedB, bx, by, br))
		return 0;
	return ReachedDestination(fixedA, ax, ay, ar, fixedB, bx, by, distance) ? 1 : 0;
	FP_CATCH("HasReached", 0)
}

///
/// PATHFINDER: IS PATH CLEAR
///

// 1 only for a clear path: one that exists and leads to the target itself (not just to the nearest spot the object
// can reach when the target stands in a wall or somewhere too narrow for it).
int Extension::HasPath(int fixedA, int fixedB)
{
	FP_TRY
	float ax, ay, ar, bx, by, br;
	if (!Resolve(fixedA, ax, ay, ar) || !Resolve(fixedB, bx, by, br))
		return 0;
	return sys.Query(ax, ay, bx, by, ar, fixedB).Clear() ? 1 : 0;
	FP_CATCH("HasPath", 0)
}

int Extension::HasPathAt(float ax, float ay, float bx, float by, float radius)
{
	FP_TRY
	return sys.Query(ax, ay, bx, by, radius).Clear() ? 1 : 0;
	FP_CATCH("HasPathAt", 0)
}

///
/// MAP
///

int Extension::MapWidth() { return sys.map.width; }
int Extension::MapHeight() { return sys.map.height; }
int Extension::CellSize() { return (int)sys.map.cellSize; } // the size used: raised if the map would be too big

///
/// PERFORMANCE
///

// The memory the remembered paths and their cell costs use, in MB (at most 64, except for a moment while one path
// that needs more is worked out)
float Extension::PathMemory()
{
	FP_TRY
	return (float)(sys.PathMemory() / 1048576.0);
	FP_CATCH("PathMemory", 0.f)
}
int Extension::RememberedPaths() { return (int)sys.fields.size(); }

///
/// PATHFINDER DEBUG
///

// In "On warning": the warning that triggered it. Elsewhere: the latest warning ("" if there was none).
const TCHAR* Extension::LastWarning()
{
	std::string text;
	FP_TRY
	text = currentWarning.empty() ? FlowLog::Log::Get().Last() : currentWarning;
	FP_CATCH("LastWarning", Runtime.CopyString(_T("")))
	return Runtime.CopyString(DarkEdif::UTF8ToTString(text).c_str());
}
