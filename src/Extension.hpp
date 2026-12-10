#pragma once
#include "DarkEdif.hpp"
#include "FlowField.hpp" // must be here, not only in Common.hpp: DarkEdif library files include Extension.hpp directly

#ifdef _WIN32
// The instances of an object (or of every object in a qualifier) that the event's actions apply to: the ones its
// conditions picked, or all of them if no condition picked that object. Used instead of DarkEdif's
// ObjectIterator(..., Selection::Implicit), which after the last picked instance goes on along the chain of all
// instances, so every instance created after it would count as picked too.
inline std::vector<RunObject*> PickedInstances(RunHeader* rh, short objectList)
{
	std::vector<RunObject*> out;
	if (objectList == -1)
		return out;
	for (objInfoList* const type : DarkEdif::QualifierOIListIterator(rh, objectList, DarkEdif::Selection::All))
	{
		if (!type)
			continue;
		const bool picked = type->get_EventCount() == rh->GetRH2EventCount();
		short n = picked ? type->get_ListSelected() : type->get_Object();
		for (int guard = 0; n >= 0 && guard < 1000000; ++guard)
		{
			RunObject* const obj = rh->GetObjectListOblOffsetByIndex((std::size_t)n);
			HeaderObject* const ho = obj ? obj->get_rHo() : nullptr;
			if (!ho)
				break;
			if ((ho->get_Flags() & HeaderObjectFlags::Destroyed) == HeaderObjectFlags::None)
				out.push_back(obj);
			n = picked ? ho->get_NextSelected() : ho->get_NumNext();
		}
	}
	return out;
}
#endif

class Extension final
{
public:
	// ======================================
	// Required variables + functions
	// Variables here must not be moved or swapped around or it can cause future issues
	// ======================================
	RunHeader* rhPtr;
	RunObjectMultiPlatPtr rdPtr;
#ifdef __ANDROID__
	global<jobject> javaExtPtr;
#elif defined(__APPLE__)
	void* const objCExtPtr;
#endif

	Edif::Runtime Runtime;

	static const int MinimumBuild = 254;
	static const int Version = 1;

	// Warning: OEFLAGS/OEPREFS cannot be freely modified when you have used them in MFAs.
	// SPRITES + MANUAL_DISPLAY_EXT: the object can draw itself, used for the on-screen debug drawing.
	// BACK_SAVE: in Standard display mode the runtime restores what was under the drawing.
	static constexpr OEFLAGS OEFLAGS = OEFLAGS::NEVER_KILL | OEFLAGS::NEVER_SLEEP | OEFLAGS::SPRITES | OEFLAGS::BACK_SAVE | OEFLAGS::MANUAL_DISPLAY_EXT;
	static constexpr OEPREFS OEPREFS = OEPREFS::BACK_SAVE;
	// If OEFLAGS::WINDOW_PROC (otherwise you can delete)
	// static constexpr int WindowProcPriority = 100;
	// If OEFLAGS::TEXT (otherwise you can delete)
	// static constexpr TextCapacity TextCapacity = TextCapacity::None;

#ifdef _WIN32
	Extension(RunObject* const rdPtr, const EDITDATA* const edPtr, const CreateObjectInfo* const cobPtr);
#elif defined(__ANDROID__)
	Extension(const EDITDATA* const edPtr, const jobject javaExtPtr, const CreateObjectInfo* const cobPtr);
#else
	Extension(const EDITDATA* const edPtr, void* const objCExtPtr, const CreateObjectInfo* const cobPtr);
#endif
	~Extension();

	// ======================================
	// Extension data
	// ======================================

	DarkEdif::FusionDebugger FusionDebugger;

	// ======================================
	// Pathfinding data
	// ======================================
	FlowPath::System sys;               // the map, the remembered path fields and personal space (FlowField.hpp)
	bool readBackdropsOnStart = false;  // property: read the backdrops on the first frame (Handle)
	int backdropPrecision = 0;          // 0 = a cell is an obstacle if any part of it touches one; 1 = only if its middle half does
	int sizePercent = 100;              // pathfinding size of objects as a percentage of their own size
	// Objects added as obstacles: Fixed value -> the cells they cover, so they can be moved or removed exactly.
	std::unordered_map<int, FlowPath::CellRect> objectObstacles;
	// Object types whose instances keep their distance from each other (see Crowd.hpp)
	struct AvoidGroup { short oil; float radius, minRadius; }; // personal space around the hotspot (radius 0 = automatic; minRadius 0 = same)
	std::vector<AvoidGroup> avoidGroups;
	// The last time backdrops were read (shown by Diagnostics$)
	struct BackdropRead { int count = 0, cells = 0, obstacles = 0, layer = -1; };
	BackdropRead lastBackdropRead;
	bool watchingCrashes = false;       // this object installed the crash handlers (only once a log file is set)

	// ======================================
	// On-screen debug drawing (the end of Extension.cpp): the map and the outlines of chosen object types
	// ======================================
	bool debugShowMap = false;
	std::vector<short> debugObjects;    // object types whose outline is shown
	bool debugShowAll = false;          // show the outline of every object type the pathfinder works with
	std::vector<short> debugSeenTypes;  //   those seen so far (asked for a path, or a target), while debugShowAll is on
	void DebugNoteType(HeaderObject* ho);
	bool debugWasShown = false;         // so turning it off triggers one last redraw that clears the screen
	int debugFramesWithoutDisplay = 0;  // frames the drawing was on without Fusion asking the object to draw
	std::vector<FlowPath::DebugFill> debugFills; // this frame's rectangles (kept, so the memory is reused)
	// RGB -> 1x1 images of that colour: { image for the game window (a texture in Direct3D), the same in memory }
	std::unordered_map<std::uint32_t, std::pair<void*, void*>> debugBrushes;
	int debugMethod = 0;                // how rectangles are drawn: 0 = not chosen yet, else one of DebugMethod in Extension.cpp
	const char* debugMethodName = "not chosen yet"; // shown by Diagnostics$
	bool DebugDrawingOn() const { return debugShowMap || debugShowAll || !debugObjects.empty(); }
	void DebugCoverWindow();
	void DebugDraw();
	void DebugFreeBrushes();

	// ======================================
	// Helpers
	// ======================================
	void NewMap(int width, int height, int cellSize, int originX, int originY, const char* action);
	void FrameSizeInCells(int cellSize, int& width, int& height) const;
	void ApplyObjectObstacles(bool add);
	void ForgetObjectObstacle(int fixedValue);
	void ForgetDestroyedObjects();      // objects destroyed while they were obstacles or terrain
	void ReadBackdrops(int fusionLayer, const FlowPath::CellRect& area, bool clearFirst);
	void ApplyObjectTerrain(bool add, const std::string& name, float multiplier);
	void RefreshAgents();               // collects the objects with personal space at their current positions
	void WatchForCrashes();             // installs the crash handlers once a log file is set
	// object -> hotspot position, pathfinding radius and (optionally) its current direction 0-31 (-1 if unknown)
	bool Resolve(int fixedValue, float& x, float& y, float& radius, int* currentDirection = nullptr);
	// Shared by the four object conditions: reachedMode asks "reached its destination" instead of "clear path"; any asks for at least one instead of all.
	bool EvaluateObjects(int objectListA, int objectListB, int distance, bool reachedMode, bool any);
	// Shared by the conditions that pick: keeps the instances that pass (or fail, when negated).
	template<class Test> bool PickObjects(int objectList, Test passes);
	// Makes these Fusion's picked instances, per object type (an empty list picks none of that type). Returns whether any are.
	using PickedList = std::vector<std::pair<objInfoList*, std::vector<HeaderObject*>>>;
	bool SetPicked(const PickedList& kept);
	// "Has this object reached its destination?" The answer for the whole crowd, worked out once per frame and target.
	struct ReachCache { std::uint64_t tick = ~0ull; int fixedB = 0; int distance = -1; std::size_t agents = 0; std::vector<char> reached; };
	ReachCache reachCache;
	const std::vector<char>& ReachedSet(int fixedB, float bx, float by, int distance);
	bool ReachedDestination(int fixedA, float ax, float ay, float aRadius, int fixedB, float bx, float by, int distance);
	// The direction an object should take: the answer adjusted for personal space, in the requested format, or the
	// object's own current direction when there is none (no path, arrived, safe).
	float SteerDirection(int fixedA, float ax, float ay, float aRadius, int currentDirection, FlowPath::Sample sample, int directions);
	// All instances of the object type that one instance (by Fixed value) belongs to, as destinations for the "nearest"
	// expressions; collected once per frame and type. Null if the Fixed value is not an object.
	const std::vector<FlowPath::Target>* InstancesOf(int fixedValue, int& groupId);
	struct InstanceList { int key; std::vector<FlowPath::Target> targets; }; // key: the type's oi
	std::vector<InstanceList> instanceLists; // this frame's lists
	std::uint64_t instanceListsTick = ~0ull;
	// Objects told to flee ("Make object flee from object"): Fixed value -> what from, and how
	// The threats are the instances it was told to flee from (by Fixed value, id), with where they were last seen, so
	// it keeps fleeing from that spot after one is gone (a mine that disappeared, a grenade that exploded). Other
	// instances of the same object, such as a mine dropped later somewhere else, don't count until the action is
	// done again for them.
	struct FleeState { std::vector<FlowPath::Target> threats; int group = 0; float safeDistance = 0.f, stretch = 1.f; FlowPath::FleeProgress progress; };
	std::unordered_map<int, FleeState> fleeing;
	// Objects whose fleeing ended by itself (safe, or as far as they can get): Fixed value -> where it ended. Kept
	// until they flee again or "Stop fleeing" is used; "has reached its fleeing destination" is true while they stay there.
	struct FleeEnd { float x, y; };
	std::unordered_map<int, FleeEnd> fleeReached;
	// Whether the object is still fleeing (it stops once safe), with the answer for it.
	bool StillFleeing(int fixedValue, float x, float y, float radius, FlowPath::Sample* answer);
	FlowPath::Sample AskNearest(int fixedA, int fixedAnyTarget, float& ax, float& ay, float& aRadius, int* currentDirection, int* nearestId);

	// Actions
	void RebuildMap(int width, int height, int cellSize, int originX, int originY);
	void RebuildMapToFitFrame(int cellSize);
	void RemoveAllObstacles();
	void AddBackdropObstacles(int layer);
	void AddBackdropObstaclesOldAction(int layer);
	void AddObjectsAsObstacles(RunObject* obj);
	void RemoveObjectsAsObstacles(RunObject* obj);
	void AddObjectsToAvoid(RunObject* obj, int padding);
	void AddPositionToAvoid(int x, int y, int radius);
	void RemoveObjectsToAvoid(RunObject* obj);
	void RemoveAllAreasToAvoid();
	void GivePersonalSpace(RunObject* obj, int minRadius, int maxRadius);
	void RemoveAllPersonalSpace();
	void LimitCellsPerFrame(int cells);
	void RefreshBackdropsInArea(int x, int y, int width, int height, int layer);
	void RefreshBackdrops(int layer);
	void SetBackdropPrecision(int precision);
	void SetPathfinderSizePercent(int percent);
	void SetLogFile(const TCHAR* path);
	void DebugSaveMapImage(const TCHAR* path);
	void DebugSaveOutlineImage(RunObject* obj, const TCHAR* path);
	void RemoveBackdropObstacles();
	void RemovePersonalSpace(RunObject* obj);
	void DebugShowMap(int on);
	void DebugShowObject(RunObject* obj, int on);
	void DebugShowAllObjects(int on);
	void ClearDiagnostics();
	void SetDestinationPrecision(int cells);
	void SetMovingTargetUpdate(int frames);
	void SetMaxChaseDistance(int pixels);
	void SetCrowdSpreading(int strength);
	void MakeObjectsFlee(RunObject* obj, RunObject* threat, int safeDistance, float stretch);
	void StopObjectsFleeing(RunObject* obj);
	void AddObjectsAsTerrain(RunObject* obj, const TCHAR* name, float multiplier);
	void AddAreaAsTerrain(int x, int y, int width, int height, const TCHAR* name, float multiplier);
	void RemoveObjectsFromTerrain(RunObject* obj);
	void RemoveAllTerrain();

	// Conditions
	bool PositionIsObstacle(int x, int y);
	bool PathBetweenObjectsIsClear(int objectListA, int objectListB);
	bool ObjectReachedDestination(int objectListA, int objectListB, int distance);
	bool AnyPathBetweenObjectsIsClear(int objectListA, int objectListB);
	bool AnyObjectReachedDestination(int objectListA, int objectListB, int distance);
	bool PathBetweenPositionsIsClear(int ax, int ay, int bx, int by, int radius);
	bool ObjectHasClearPath(int objectListA, int objectListB);
	bool ObjectHasReached(int objectListA, int objectListB, int distance);
	bool LineOfSightBetweenPositions(int x1, int y1, int x2, int y2);
	bool ObjectCanSeeObject(int objectListA, int objectListB, int distance);
	bool ObjectIsFleeing(int objectList);
	bool ObjectReachedFleeDestination(int objectList);
	bool ObjectIsOverTerrain(int objectList, const TCHAR* name);
	bool ObjectIsOverAnyTerrain(int objectList);

	// Expressions
	float Direction(int fixedA, int fixedB, int directions);
	float DirectionAt(float ax, float ay, float bx, float by, float radius, int directions);
	float PathDistance(int fixedA, int fixedB);
	float PathDistanceAt(float ax, float ay, float bx, float by, float radius);
	int HasPath(int fixedA, int fixedB);
	int HasPathAt(float ax, float ay, float bx, float by, float radius);
	int IsObstacle(float x, float y);
	int MapWidth();
	int MapHeight();
	int CellSize();
	int ObstacleCells();
	int RememberedDestinations();
	int HasReached(int fixedA, int fixedB, int distance);
	const TCHAR* LastError();
	const TCHAR* LogPath();
	const TCHAR* Diagnostics();
	float DirectionToNearest(int fixedA, int fixedAnyTarget, int directions);
	float DistanceToNearest(int fixedA, int fixedAnyTarget);
	int NearestTarget(int fixedA, int fixedAnyTarget);
	float FleeDirection(int fixedA, int fixedThreat, int safeDistance, float stretch, int directions);
	float FleeDirectionAt(float x, float y, float threatX, float threatY, float radius, int safeDistance, float stretch, int directions);
	float FleeingDirection(int fixedA, int directions);
	const TCHAR* TerrainAt(float x, float y);
	float TerrainCostAt(float x, float y);

	// Runs every tick of Fusion's runtime, can be toggled off and back on
	REFLAG Handle();

#if TEXT_OEFLAG_EXTENSION
	// Extension text struct. Required for text exts.
	DarkEdif::FontInfoMultiPlat font;
	void OnFontChanged(bool colorEdit, DarkEdif::Rect* rc);
#endif
#if DARKEDIF_DISPLAY_TYPE == DARKEDIF_DISPLAY_SIMPLE
	// Extension display surface ptr. Required for simple display exts.
	DarkEdif::Surface * surf = nullptr;
#elif DARKEDIF_DISPLAY_TYPE == DARKEDIF_DISPLAY_MANUAL
	void Display();
	void GetZoneInfos();
	DarkEdif::Surface * GetDisplaySurface();
	DarkEdif::CollisionMask * GetCollisionMask(std::uint32_t flags);
#endif

	// These are called if there's no function linked to an ID
	void UnlinkedAction(int ID);
	long UnlinkedCondition(int ID);
	long UnlinkedExpression(int ID);

#if PAUSABLE_EXTENSION
	// Called when Fusion runtime is pausing - not just the F3 pause dialog
	void FusionRuntimePaused();
	// Called when Fusion runtime is resuming after a pause
	void FusionRuntimeContinued();
#endif // PAUSABLE_EXTENSION
};
