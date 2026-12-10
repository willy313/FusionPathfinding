#include "Common.hpp"

bool Extension::PositionIsObstacle(int x, int y)
{
	FlowLog::Mark(FlowLog::C_CondObstacle, x, y);
	FP_TRY
	sys.map.Refresh();
	return sys.map.IsObstacle(sys.map.CellX((float)x), sys.map.CellY((float)y));
	FP_CATCH("PositionIsObstacle", false)
}

#ifdef _WIN32
// Whether the condition being evaluated is negated (shown with a red X in the event editor). The condition's event
// header sits just before its first parameter.
static bool ConditionIsNegated(const Edif::Runtime& runtime)
{
	const event2* const ev = (const event2*)((const char*)runtime.ParamZero - CND_SIZE);
	return (ev->evtFlags2 & EVFLAG2_NOT) != 0;
}

// The first selected instance of an object (an object parameter reaches a condition as an object-list number).
static HeaderObject* FirstSelected(RunHeader* rh, int objectList)
{
	for (auto p : PickedInstances(rh, (short)objectList))
		if (p && p->get_rHo())
			return p->get_rHo();
	return nullptr;
}
#endif

// The four object conditions share this. For every picked instance of the first object it asks either "has a clear
// path to the target" (a path exists and leads to the target itself, not just to the nearest spot the object can
// reach) or, with reachedMode, "has reached its destination" (within `distance` px of the target, or part of a crowd
// clump that has; see Expressions.cpp, ReachedSet). The target is the first picked instance of the second object.
// Each instance is judged with its own size. With `any` one instance is enough, otherwise every instance must pass.
// Stops at the first instance that decides the answer. The picked objects are left as they are.
bool Extension::EvaluateObjects(int objectListA, int objectListB, int distance, bool reachedMode, bool any)
{
#ifdef _WIN32
	HeaderObject* const target = FirstSelected(rhPtr, objectListB);
	if (!target)
		return false;
	const float bx = (float)target->get_X(), by = (float)target->get_Y();
	const int fixedB = target->GetFixedValue();

	bool seen = false;
	for (auto pA : PickedInstances(rhPtr, (short)objectListA))
	{
		HeaderObject* const ho = pA ? pA->get_rHo() : nullptr;
		if (!ho)
			continue;
		seen = true;
		const float ax = (float)ho->get_X(), ay = (float)ho->get_Y(), radius = PathRadius(ho, sizePercent);
		const bool ok = reachedMode ? ReachedDestination(ho->GetFixedValue(), ax, ay, radius, fixedB, bx, by, distance)
		                            : sys.Query(ax, ay, bx, by, radius, fixedB).Clear();
		if (any && ok) return true;   // one is enough
		if (!any && !ok) return false; // one failure is enough
	}
	return seen && !any;              // all passed (and there was at least one), or nobody passed
#else
	(void)objectListA; (void)objectListB; (void)distance; (void)reachedMode; (void)any;
	return false;
#endif
}

// ---- Conditions that pick ----------------------------------------------------------------------------------------
// Like Fusion's own object conditions, these keep only the instances of the first object that pass, so the actions
// of the event apply to those alone; negated, they keep the ones that fail. The event goes on if any instance is
// kept. Instances of other objects are not affected.

// Keeps the picked instances of objectList for which `passes` says yes (or no, when the condition is negated).
// Returns what Fusion expects: Fusion itself flips the result of a negated condition.
template<class Test> bool Extension::PickObjects(int objectList, Test passes)
{
#ifdef _WIN32
	const bool negated = ConditionIsNegated(Runtime);
	// The instances to keep, per object type (a qualifier such as "Group.Enemies" holds several types)
	PickedList kept;
	for (auto pObj : PickedInstances(rhPtr, (short)objectList))
	{
		HeaderObject* const ho = pObj ? pObj->get_rHo() : nullptr;
		if (!ho)
			continue;
		objInfoList* const type = ho->get_OiList();
		auto it = std::find_if(kept.begin(), kept.end(), [type](const auto& k) { return k.first == type; });
		if (it == kept.end())
			it = kept.insert(kept.end(), { type, {} });
		if (passes(ho) != negated)
			it->second.push_back(ho);
	}
	return SetPicked(kept) != negated;
#else
	(void)objectList; (void)passes;
	return false;
#endif
}

bool Extension::SetPicked(const PickedList& kept)
{
	bool any = false;
#ifdef _WIN32
	// Fusion's list of picked instances: the type points at the first, each instance at the next.
	for (const auto& k : kept)
	{
		objInfoList* const type = k.first;
		const std::vector<HeaderObject*>& keep = k.second;
		type->set_EventCount(rhPtr->GetRH2EventCount());
		type->set_NumOfSelected((int)keep.size());
		type->set_ListSelected(keep.empty() ? (short)-1 : keep.front()->get_Number());
		for (std::size_t i = 0; i < keep.size(); ++i)
			keep[i]->set_NextSelected(i + 1 < keep.size() ? keep[i + 1]->get_Number() : (short)-1);
		any |= !keep.empty();
	}
#else
	(void)kept;
#endif
	return any;
}

// Picks the instances that have a clear path to the target (the first picked instance of the second object).
bool Extension::ObjectHasClearPath(int objectListA, int objectListB)
{
	FlowLog::Mark(FlowLog::C_CondPickPath, objectListA, objectListB);
	FP_TRY
#ifdef _WIN32
	HeaderObject* const target = FirstSelected(rhPtr, objectListB);
	if (!target)
		return PickObjects(objectListA, [](HeaderObject*) { return false; });
	const float bx = (float)target->get_X(), by = (float)target->get_Y();
	const int fixedB = target->GetFixedValue();
	return PickObjects(objectListA, [&](HeaderObject* ho) {
		return sys.Query((float)ho->get_X(), (float)ho->get_Y(), bx, by, PathRadius(ho, sizePercent), fixedB).Clear();
	});
#else
	(void)objectListA; (void)objectListB;
	return false;
#endif
	FP_CATCH("ObjectHasClearPath", false)
}

// Picks the instances that have reached the target (within `distance` px, or part of a crowd clump that has).
bool Extension::ObjectHasReached(int objectListA, int objectListB, int distance)
{
	FlowLog::Mark(FlowLog::C_CondPickReached, objectListA, objectListB, (float)distance);
	FP_TRY
#ifdef _WIN32
	HeaderObject* const target = FirstSelected(rhPtr, objectListB);
	if (!target)
		return PickObjects(objectListA, [](HeaderObject*) { return false; });
	const float bx = (float)target->get_X(), by = (float)target->get_Y();
	const int fixedB = target->GetFixedValue();
	return PickObjects(objectListA, [&](HeaderObject* ho) {
		return ReachedDestination(ho->GetFixedValue(), (float)ho->get_X(), (float)ho->get_Y(), PathRadius(ho, sizePercent), fixedB, bx, by, distance);
	});
#else
	(void)objectListA; (void)objectListB; (void)distance;
	return false;
#endif
	FP_CATCH("ObjectHasReached", false)
}

// ---- Conditions about a whole group (they do not pick) -----------------------------------------------------------

// Every picked instance has a clear path to the target.
bool Extension::PathBetweenObjectsIsClear(int objectListA, int objectListB)
{
	FlowLog::Mark(FlowLog::C_CondPathObjects, objectListA, objectListB, 0.f);
	FP_TRY
	return EvaluateObjects(objectListA, objectListB, 0, false, false);
	FP_CATCH("PathBetweenObjectsIsClear", false)
}

// At least one picked instance has a clear path to the target. (Out of the menus: "has a clear path" does this.)
bool Extension::AnyPathBetweenObjectsIsClear(int objectListA, int objectListB)
{
	FlowLog::Mark(FlowLog::C_CondPathObjects, objectListA, objectListB, 1.f);
	FP_TRY
	return EvaluateObjects(objectListA, objectListB, 0, false, true);
	FP_CATCH("AnyPathBetweenObjectsIsClear", false)
}

// Every picked instance has reached the target.
bool Extension::ObjectReachedDestination(int objectListA, int objectListB, int distance)
{
	FlowLog::Mark(FlowLog::C_CondReached, objectListA, objectListB, 0.f);
	FP_TRY
	return EvaluateObjects(objectListA, objectListB, distance, true, false);
	FP_CATCH("ObjectReachedDestination", false)
}

// At least one picked instance has reached the target. (Out of the menus: "has reached" does this.)
bool Extension::AnyObjectReachedDestination(int objectListA, int objectListB, int distance)
{
	FlowLog::Mark(FlowLog::C_CondReached, objectListA, objectListB, 1.f);
	FP_TRY
	return EvaluateObjects(objectListA, objectListB, distance, true, true);
	FP_CATCH("AnyObjectReachedDestination", false)
}

bool Extension::PathBetweenPositionsIsClear(int ax, int ay, int bx, int by, int radius)
{
	FlowLog::Mark(FlowLog::C_CondPathPositions, ax, ay, (float)bx, (float)by);
	FP_TRY
	return sys.Query((float)ax, (float)ay, (float)bx, (float)by, (float)(std::max)(radius, 0)).Clear();
	FP_CATCH("PathBetweenPositionsIsClear", false)
}

// Nothing on the map stands between the two positions: no obstacle cell on the straight line between them. Checked
// on the map's cells, so it is as fine as the cell size. Positions outside the map are never in sight.
bool Extension::LineOfSightBetweenPositions(int x1, int y1, int x2, int y2)
{
	FlowLog::Mark(FlowLog::C_CondLineOfSight, x1, y1, (float)x2, (float)y2);
	FP_TRY
	return sys.LineOfSight((float)x1, (float)y1, (float)x2, (float)y2);
	FP_CATCH("LineOfSightBetweenPositions", false)
}

// Picks the instances of the first object that can see at least one instance of the second (picked ones, or all when
// none were picked in this event) within `distance` pixels (0 = any distance): no obstacle on the straight line
// between their hotspots. The cells the two hotspots are in do not count, so a grenade lying against a wall is seen.
bool Extension::ObjectCanSeeObject(int objectListA, int objectListB, int distance)
{
	FlowLog::Mark(FlowLog::C_CondCanSee, objectListA, objectListB, (float)distance);
	FP_TRY
#ifdef _WIN32
	struct Seen { HeaderObject* ho; float x, y; bool seen; };
	std::vector<Seen> others;
	for (auto pB : PickedInstances(rhPtr, (short)objectListB))
		if (HeaderObject* const ho = pB ? pB->get_rHo() : nullptr)
			others.push_back({ ho, (float)ho->get_X(), (float)ho->get_Y(), false });
	const float maxD2 = distance > 0 ? (float)distance * (float)distance : -1.f;
	std::vector<objInfoList*> typesA;
	const bool result = PickObjects(objectListA, [&](HeaderObject* ho) {
		if (std::find(typesA.begin(), typesA.end(), ho->get_OiList()) == typesA.end())
			typesA.push_back(ho->get_OiList());
		const float ax = (float)ho->get_X(), ay = (float)ho->get_Y();
		bool sees = false;
		for (Seen& b : others)
		{
			if (b.ho == ho)
				continue; // (the same instance, when both are the same object)
			const float dx = b.x - ax, dy = b.y - ay;
			if (maxD2 >= 0.f && dx * dx + dy * dy > maxD2)
				continue;
			if ((!b.seen || !sees) && sys.CanSee(ax, ay, b.x, b.y))
				b.seen = sees = true; // (each one is checked until seen, so that all the seen ones get picked)
		}
		return sees;
	});
	// Like Fusion's collision conditions, the second object's instances that are seen are picked too, so "Make Enemy
	// flee from Grenade" in the same event makes them flee from the grenades they saw, not from every grenade. (Not
	// when negated, or when both are the same object: then only the first object's instances are picked.)
	if (result && !ConditionIsNegated(Runtime))
	{
		PickedList keptB;
		for (const Seen& b : others)
		{
			objInfoList* const type = b.ho->get_OiList();
			if (std::find(typesA.begin(), typesA.end(), type) != typesA.end())
				continue;
			auto it = std::find_if(keptB.begin(), keptB.end(), [type](const auto& k) { return k.first == type; });
			if (it == keptB.end())
				it = keptB.insert(keptB.end(), { type, {} });
			if (b.seen)
				it->second.push_back(b.ho);
		}
		SetPicked(keptB);
	}
	return result;
#else
	(void)objectListA; (void)objectListB; (void)distance;
	return false;
#endif
	FP_CATCH("ObjectCanSeeObject", false)
}

// Picks the instances that are fleeing ("Make object flee from object") and not yet safe. Ones that have become safe
// stop fleeing here.
bool Extension::ObjectIsFleeing(int objectList)
{
	FlowLog::Mark(FlowLog::C_CondFleeing, objectList);
	FP_TRY
#ifdef _WIN32
	return PickObjects(objectList, [&](HeaderObject* ho) {
		return StillFleeing(ho->GetFixedValue(), (float)ho->get_X(), (float)ho->get_Y(), PathRadius(ho, sizePercent), nullptr);
	});
#else
	(void)objectList;
	return false;
#endif
	FP_CATCH("ObjectIsFleeing", false)
}

// Picks the instances whose fleeing has ended by itself: far enough away, or at the best spot they could reach. It
// stays true while they stay there (within two cells), until they are made to flee again or "Stop fleeing" is used,
// so they can wait there instead of going straight back.
bool Extension::ObjectReachedFleeDestination(int objectList)
{
	FlowLog::Mark(FlowLog::C_CondFleeReached, objectList);
	FP_TRY
#ifdef _WIN32
	return PickObjects(objectList, [&](HeaderObject* ho) {
		const int fixed = ho->GetFixedValue();
		const float x = (float)ho->get_X(), y = (float)ho->get_Y();
		if (fleeing.count(fixed) && StillFleeing(fixed, x, y, PathRadius(ho, sizePercent), nullptr))
			return false; // still on its way
		const auto it = fleeReached.find(fixed);
		if (it == fleeReached.end())
			return false;
		const float reach = 2.f * sys.map.cellSize;
		return std::hypot(x - it->second.x, y - it->second.y) <= reach;
	});
#else
	(void)objectList;
	return false;
#endif
	FP_CATCH("ObjectReachedFleeDestination", false)
}

// Picks the instances whose hotspot is on terrain with this name (any upper or lower case).
bool Extension::ObjectIsOverTerrain(int objectList, const TCHAR* name)
{
	FlowLog::Mark(FlowLog::C_CondTerrain, objectList);
	FP_TRY
#ifdef _WIN32
	sys.map.Refresh();
	const int type = sys.map.FindTerrainType(name ? DarkEdif::TStringToUTF8(name) : std::string());
	return PickObjects(objectList, [&](HeaderObject* ho) {
		const int cx = sys.map.CellX((float)ho->get_X()), cy = sys.map.CellY((float)ho->get_Y());
		return type != 0 && sys.map.InBounds(cx, cy) && sys.map.TerrainTypeFor(sys.map.Index(cx, cy)) == type;
	});
#else
	(void)objectList; (void)name;
	return false;
#endif
	FP_CATCH("ObjectIsOverTerrain", false)
}

// Picks the instances whose hotspot is on any terrain.
bool Extension::ObjectIsOverAnyTerrain(int objectList)
{
	FlowLog::Mark(FlowLog::C_CondAnyTerrain, objectList);
	FP_TRY
#ifdef _WIN32
	sys.map.Refresh();
	return PickObjects(objectList, [&](HeaderObject* ho) {
		const int cx = sys.map.CellX((float)ho->get_X()), cy = sys.map.CellY((float)ho->get_Y());
		return sys.map.InBounds(cx, cy) && sys.map.TerrainTypeFor(sys.map.Index(cx, cy)) != 0;
	});
#else
	(void)objectList;
	return false;
#endif
	FP_CATCH("ObjectIsOverAnyTerrain", false)
}
