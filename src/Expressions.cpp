#include "Common.hpp"

// Looks up an object by its Fixed value (Fixed("Enemy") in the expression editor).
// Gives its hotspot position, the radius pathfinding should use for it (its own size, scaled by the size percent)
// and, optionally, its current Fusion direction (0-31, -1 if unknown).
bool Extension::Resolve(int fixedValue, float& x, float& y, float& radius, int* currentDirection)
{
#ifdef _WIN32
	if (fixedValue == 0 || fixedValue == -1)
	{
		FlowLog::Warn("ResolveInvalid", "Fixed value %d is not an object: the object may not exist (yet), or Fixed(\"...\") was used on an object type without instances", fixedValue);
		return false;
	}
	auto ro = Runtime.RunObjPtrFromFixed(fixedValue);
	if (!ro)
	{
		FlowLog::Warn("ResolveGone", "Fixed value %d could not be turned into an object: it has been destroyed, or does not exist yet", fixedValue);
		return false;
	}
	HeaderObject* const ho = ro->get_rHo();
	x = (float)ho->get_X();
	y = (float)ho->get_Y();
	radius = PathRadius(ho, sizePercent);

	if (currentDirection)
	{
		// Fusion's own direction number for this object (0-31); the roc structure is null for objects without movement
		rCom* const roc = ro->get_roc();
		*currentDirection = roc ? (((roc->rcDir % 32) + 32) % 32) : -1;
	}
	return true;
#else
	(void)fixedValue; (void)x; (void)y; (void)radius; (void)currentDirection;
	return false;
#endif
}

// Collects every instance of the objects that keep their distance from each other (all instances, whatever is
// currently picked, including ones created since) into the crowd.
void Extension::RefreshAgents()
{
	FlowLog::Mark(FlowLog::C_RefreshAgents, (int)avoidGroups.size());
	sys.crowd.Clear();
#ifdef _WIN32
	for (const AvoidGroup& g : avoidGroups)
		for (auto pObj : DarkEdif::ObjectIterator(rhPtr, g.oil, DarkEdif::Selection::All))
		{
			if (!pObj)
				continue;
			HeaderObject* const ho = pObj->get_rHo();
			if (!ho)
				continue;
			FlowPath::Agent a;
			a.id = ho->GetFixedValue();
			a.x = (float)ho->get_X();
			a.y = (float)ho->get_Y();
			a.r = g.radius > 0.f ? g.radius : InscribedRadius(ho); // personal space around the hotspot
			a.pathR = PathRadius(ho, sizePercent);                 // what pathfinding uses for this object
			sys.crowd.Add(a); // Crowd ignores unusable values (not finite, absurd sizes)
		}
#endif
	sys.crowd.Rebuild();
}

// ---- Reaching the destination ----------------------------------------------------------------------------------
// A crowd can never all stand on the target: it clumps up around it. So "reached" means: within `distance` pixels of
// the target by path, or touching (with the personal-space circle) a chain of crowd members that leads to one that
// is. The answer for the whole crowd is worked out once per tick and target.
const std::vector<char>& Extension::ReachedSet(int fixedB, float bx, float by, int distance)
{
	const std::size_t count = sys.crowd.agents.size();
	if (reachCache.tick != sys.tick || reachCache.fixedB != fixedB || reachCache.distance != distance || reachCache.agents != count)
	{
		std::vector<char> core(count, 0);
		for (std::size_t i = 0; i < count; ++i)
		{
			const FlowPath::Agent& a = sys.crowd.agents[i];
			const FlowPath::Sample s = sys.Query(a.x, a.y, bx, by, a.pathR);
			core[i] = (s.reachable && s.distance <= (float)distance) ? 1 : 0;
		}
		reachCache.reached = sys.crowd.ReachedByClump(core);
		reachCache.tick = sys.tick; reachCache.fixedB = fixedB; reachCache.distance = distance; reachCache.agents = count;
	}
	return reachCache.reached;
}

bool Extension::ReachedDestination(int fixedA, float ax, float ay, float aRadius, int fixedB, float bx, float by, int distance)
{
	distance = (std::max)(distance, 0);
	if (const FlowPath::Agent* self = sys.crowd.Find(fixedA))
	{
		const std::vector<char>& set = ReachedSet(fixedB, bx, by, distance);
		const std::size_t idx = (std::size_t)(self - sys.crowd.agents.data());
		if (idx < set.size())
			return set[idx] != 0;
	}
	// Not part of a crowd: judged on its own
	const FlowPath::Sample s = sys.Query(ax, ay, bx, by, aRadius);
	return s.reachable && s.distance <= (float)distance;
}

// 1 if the object has reached its destination (see above), otherwise 0. Evaluated per instance inside an action.
int Extension::HasReached(int fixedA, int fixedB, int distance)
{
	FlowLog::Mark(FlowLog::C_HasReached, fixedA, fixedB, (float)distance);
	FP_TRY
	float ax, ay, ar, bx, by, br;
	if (!Resolve(fixedA, ax, ay, ar) || !Resolve(fixedB, bx, by, br))
		return 0;
	return ReachedDestination(fixedA, ax, ay, ar, fixedB, bx, by, distance) ? 1 : 0;
	FP_CATCH("HasReached", 0)
}

// ---- Direction -------------------------------------------------------------------------------------------------
// Every question goes to the path field of the target's cell (made on first use and shared by everyone heading
// there), so the cost per call stays the same however many objects ask. Asking HasPath, PathDistance and Direction
// for the same two objects in one frame works the path out once (see System::Query).

float Extension::Direction(int fixedA, int fixedB, int directions)
{
	FlowLog::Mark(FlowLog::C_Direction, fixedA, fixedB, (float)directions);
	FP_TRY
	float ax, ay, ar, bx, by, br;
	int currentDir = -1;
	if (!Resolve(fixedA, ax, ay, ar, &currentDir) || !Resolve(fixedB, bx, by, br))
		return -1.f;

	FlowPath::Sample sample = sys.Query(ax, ay, bx, by, ar);
	// Keep distance from the other objects of the crowd (the object asking is excluded), without being pushed into
	// walls. A mover that has no path at all is still pushed apart from its neighbours, so they don't stack up.
	if (const FlowPath::Agent* self = sys.crowd.Find(fixedA))
	{
		const FlowPath::Vec2 push = sys.crowd.Separation(*self);
		if (!FlowPath::SeparateWithoutPath(sample, push))
			FlowPath::ApplyCrowd(sys.map, ar, ax, ay, sample, push);
	}
	const float result = FlowPath::FormatDirection(sample, directions);
	if (result >= 0.f || currentDir < 0)
		return result;

	// No path, or already arrived: hand back the object's own current direction, so it keeps its heading
	// instead of receiving an invalid value. (Use HasPath / PathDistance if you need to react to these cases.)
	return (directions <= 1 || directions >= 360) ? (float)currentDir * 11.25f : (float)currentDir;
	FP_CATCH("Direction", -1.f)
}

float Extension::DirectionAt(float ax, float ay, float bx, float by, float radius, int directions)
{
	FlowLog::Mark(FlowLog::C_DirectionAt, (int)ax, (int)ay, bx, by);
	FP_TRY
	return FlowPath::FormatDirection(sys.Query(ax, ay, bx, by, radius), directions);
	FP_CATCH("DirectionAt", -1.f)
}

// ---- Distance and reachability -----------------------------------------------------------------------------------

float Extension::PathDistance(int fixedA, int fixedB)
{
	FlowLog::Mark(FlowLog::C_PathDistance, fixedA, fixedB);
	FP_TRY
	float ax, ay, ar, bx, by, br;
	if (!Resolve(fixedA, ax, ay, ar) || !Resolve(fixedB, bx, by, br))
		return -1.f;
	const FlowPath::Sample s = sys.Query(ax, ay, bx, by, ar);
	return s.reachable ? s.distance : -1.f;
	FP_CATCH("PathDistance", -1.f)
}

float Extension::PathDistanceAt(float ax, float ay, float bx, float by, float radius)
{
	FlowLog::Mark(FlowLog::C_PathDistanceAt, (int)ax, (int)ay, bx, by);
	FP_TRY
	const FlowPath::Sample s = sys.Query(ax, ay, bx, by, radius);
	return s.reachable ? s.distance : -1.f;
	FP_CATCH("PathDistanceAt", -1.f)
}

// 1 only for a clear path: one that exists and leads to the target itself (not just to the nearest spot the
// object can reach when the target stands in a wall or somewhere too narrow for it).
int Extension::HasPath(int fixedA, int fixedB)
{
	FlowLog::Mark(FlowLog::C_HasPath, fixedA, fixedB);
	FP_TRY
	float ax, ay, ar, bx, by, br;
	if (!Resolve(fixedA, ax, ay, ar) || !Resolve(fixedB, bx, by, br))
		return 0;
	return sys.Query(ax, ay, bx, by, ar).Clear() ? 1 : 0;
	FP_CATCH("HasPath", 0)
}

int Extension::HasPathAt(float ax, float ay, float bx, float by, float radius)
{
	FlowLog::Mark(FlowLog::C_HasPathAt, (int)ax, (int)ay, bx, by);
	FP_TRY
	return sys.Query(ax, ay, bx, by, radius).Clear() ? 1 : 0;
	FP_CATCH("HasPathAt", 0)
}

// ---- Map information (handy for checking that the map looks the way you expect) ----------------------------------

int Extension::IsObstacle(float x, float y)
{
	FlowLog::Mark(FlowLog::C_IsObstacle, (int)x, (int)y);
	FP_TRY
	sys.map.Refresh();
	return sys.map.IsObstacle(sys.map.CellX(x), sys.map.CellY(y)) ? 1 : 0;
	FP_CATCH("IsObstacle", 0)
}

int Extension::MapWidth() { return sys.map.width; }
int Extension::MapHeight() { return sys.map.height; }
int Extension::CellSize() { return (int)sys.map.cellSize; }

// How many cells hold an obstacle (a backdrop or an object).
int Extension::ObstacleCells()
{
	FP_TRY
	sys.map.Refresh();
	return (int)std::count_if(sys.map.obstacle.begin(), sys.map.obstacle.end(), [](std::uint8_t o) { return o != 0; });
	FP_CATCH("ObstacleCells", 0)
}

int Extension::RememberedDestinations() { return (int)sys.fields.size(); }

// ---- Text ---------------------------------------------------------------------------------------------------------

// The last error the extension logged (empty if there was none).
const TCHAR* Extension::LastError()
{
	return Runtime.CopyString(DarkEdif::UTF8ToTString(FlowLog::Logger::Get().LastError()).c_str());
}

// The current state in a few lines, then the most recent log messages (oldest first). For a String object.
const TCHAR* Extension::Diagnostics()
{
	FlowLog::Mark(FlowLog::C_Text);
	std::string text;
	FP_TRY
	const BackdropRead& b = lastBackdropRead;
	char backdrops[160];
	if (b.count == 0)
		std::snprintf(backdrops, sizeof backdrops, "not read yet");
	else
		std::snprintf(backdrops, sizeof backdrops, "read %d times; last time %d of %d cells held an obstacle (%s)",
			b.count, b.obstacles, b.cells, b.layer < 0 ? "all layers" : ("layer " + std::to_string(b.layer + 1)).c_str());
	const std::string& logPath = FlowLog::Logger::Get().Path();
	char line[1600];
	std::snprintf(line, sizeof line,
		"Map: %d x %d cells of %.0f px, %d cells hold obstacles, %d objects added as obstacles, %d areas to avoid\r\n"
		"Backdrops: %s\r\n"
		"Pathfinders: size %d%%, %d object types with personal space, %d remembered destinations\r\n"
		"Debug drawing: map %s, %d object types shown, drawing with: %s\r\n"
		"Log file: %s\r\n----\r\n",
		sys.map.width, sys.map.height, sys.map.cellSize, ObstacleCells(), (int)objectObstacles.size(), (int)sys.map.areas.size(),
		backdrops,
		sizePercent, (int)avoidGroups.size(), (int)sys.fields.size(),
		debugShowMap ? "on" : "off", (int)debugObjects.size(), debugMethodName,
		logPath.empty() ? "none (kept in memory only)" : logPath.c_str());
	text = line + FlowLog::Logger::Get().Text(40);
	FP_CATCH("Diagnostics", Runtime.CopyString(_T("")))
	return Runtime.CopyString(DarkEdif::UTF8ToTString(text).c_str());
}

// Where the log file is (empty: no file is written).
const TCHAR* Extension::LogPath()
{
	return Runtime.CopyString(DarkEdif::UTF8ToTString(FlowLog::Logger::Get().Path()).c_str());
}
