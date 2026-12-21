#pragma once
#include "DarkEdif.hpp"
#include "FlowField.hpp" // must be here, not only in Common.hpp: DarkEdif library files include Extension.hpp directly
#include "MaskObstacle.hpp"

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
	// Pathfinding state
	// ======================================
	FlowPath::System sys;               // the map, the remembered path fields and personal space (FlowField.hpp)
	bool readBackdropsOnStart = false;  // property: read the backdrops on the first frame (Handle)
	int backdropPrecision = 0;          // 0 = a cell is an obstacle if any part of it touches one; 1 = only if its middle half does
	int sizePercent = 50;               // pathfinding size of objects as a percentage of their own size (see PathRadius)
	// Objects added as obstacles: Fixed value -> the cells they cover, so they can be moved or removed exactly, and
	// their rectangle when added (frame pixels), so they can be added again at another cell size.
	struct ObjectObstacle { FlowPath::CellRect cells; float left, top, right, bottom; };
	std::unordered_map<int, ObjectObstacle> objectObstacles;
	// Objects added as obstacles that give their own collision mask (other extensions, such as tile maps): Fixed value
	// -> the cells their solid pixels are in, and the mask those were worked out from. Checked for changes every
	// maskUpdateEvery frames (property and action); see UpdateMaskObstacles.
	std::unordered_map<int, FlowPath::MaskObstacle> maskObstacles;
	int maskUpdateEvery = 6;
	int maskFramesLeft = 0;
	// Bytes from one extension to the next in Fusion's table of extension functions, found by looking for this
	// extension's own entry: -1 = not looked yet, 0 = not found, so masks are not used (rectangles are)
	int maskTableStride = -1;
	bool UpdateMaskObstacles();         // all of them, now; true if the map changed
	// Backdrop refreshes to do again on the next frames: Fusion adds an image pasted into the background to its
	// obstacles only after the events have run, so a refresh in the same event as the paste would miss it (see Handle)
	struct LaterRefresh { int fusionLayer; bool all; float x0, y0, x1, y1; int framesLeft; };
	std::vector<LaterRefresh> laterRefreshes;
	void RefreshAgain(int fusionLayer, bool all, float x0, float y0, float x1, float y1);
	// The Fusion layers backdrops were read from (-1 = all), so they can be read again at another cell size (a layer
	// only refreshed in an area counts too: at another cell size it is read in full)
	std::vector<int> backdropLayers;
	// Object types whose instances keep their distance from each other (see Crowd.hpp): personal space around the
	// hotspot (radius 0 = automatic; minRadius 0 = the same as radius)
	struct AvoidGroup { short oil; float radius, minRadius; };
	std::vector<AvoidGroup> avoidGroups;
	// Objects told to flee ("Make object flee from object"): Fixed value -> what from, and how. The threats are the
	// instances it was told to flee from (Fixed value), with where they were last seen, so it keeps fleeing from that
	// spot after one is gone (a mine that disappeared, a grenade that exploded). Other instances of the same object,
	// such as a mine dropped later somewhere else, don't count until the action is done again for them.
	struct FleeState { std::vector<FlowPath::Target> threats; int group = 0; float safeDistance = 0.f, stretch = 1.f; FlowPath::FleeProgress progress; };
	std::unordered_map<int, FleeState> fleeing;
	// Objects whose fleeing ended by itself (safe, or as far as they can get): Fixed value -> where it ended. Kept
	// until they flee again or "Stop fleeing" is used; "has reached its fleeing destination" is true while they stay there.
	struct FleeEnd { float x, y; };
	std::unordered_map<int, FleeEnd> fleeReached;
	// "On warning": how many of the warnings (FlowLog) this object has triggered it for, and the one being triggered
	int warningsSeen = 0;
	std::uint64_t nextMemoryWarning = 0; // (frame)
	std::string currentWarning;
	void ReportWarnings();

	// ======================================
	// Shared by actions, conditions and expressions (Extension.cpp)
	// ======================================
	// Object (Fixed value) -> hotspot position, pathfinding radius and (optionally) its current direction 0-31 (-1 if
	// unknown). False, with a warning, if it is not an object.
	bool Resolve(int fixedValue, float& x, float& y, float& radius, int* currentDirection = nullptr);
	void RefreshAgents();               // collects the objects with personal space at their current positions
	void ForgetDestroyedObjects();      // objects destroyed while they were obstacles, terrain or fleeing
	// "Has this object reached its destination?" The answer for the whole crowd is worked out once per frame for
	// each target and distance asked about (this frame's answers; usually one or two).
	struct ReachAnswer { int fixedB; int distance; std::vector<char> reached; };
	std::vector<ReachAnswer> reachAnswers;
	std::uint64_t reachAnswersTick = ~0ull;
	std::size_t reachAnswersAgents = 0;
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
	FlowPath::Sample AskNearest(int fixedA, int fixedAnyTarget, float& ax, float& ay, float& aRadius, int* currentDirection, int* nearestId);
	// Whether the object is still fleeing (it stops once safe), with the answer for it.
	bool StillFleeing(int fixedValue, float x, float y, float radius, FlowPath::Sample* answer);

	// ======================================
	// Helpers of the actions (Actions.cpp)
	// ======================================
	void NewMap(int width, int height, int cellSize, int originX, int originY, const char* action);
	void WarnMapSize(int width, int height, int cellSize, const char* action);
	void WarnCellsPerFrame(const char* action);
	void FrameSizeInCells(int cellSize, int& width, int& height) const;
	void ApplyObjectObstacles(bool add);
	void ForgetObjectObstacle(int fixedValue);
#ifdef _WIN32
	// The collision mask an object gives (other extensions that have one), and its top-left in frame pixels
	bool ReadObjectMask(HeaderObject* ho, FlowPath::MaskView& mask, float& left, float& top);
#endif
	void ReadBackdrops(int fusionLayer, const FlowPath::CellRect& area, bool clearFirst);
	void ApplyObjectTerrain(bool add, const std::string& name, float multiplier);

	// ======================================
	// Helpers of the conditions (Conditions.cpp)
	// ======================================
	// Whether every picked instance of the first object passes (has a clear path to / has reached the target).
	bool AllObjects(int objectListA, int objectListB, int distance, bool reachedMode);
	// Keeps the picked instances that pass (or fail, when the condition is negated).
	template<class Test> bool PickObjects(int objectList, Test passes);
	// Makes these Fusion's picked instances, per object type (an empty list picks none of that type). Returns whether any are.
	using PickedList = std::vector<std::pair<objInfoList*, std::vector<HeaderObject*>>>;
	bool SetPicked(const PickedList& kept);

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
	bool DebugDrawingOn() const { return debugShowMap || debugShowAll || !debugObjects.empty(); }
	void DebugCoverWindow();
	void DebugDraw();
	void DebugFreeBrushes();

	// ======================================
	// Actions, conditions and expressions: in the order of their menus, which is also the order of their IDs
	// (see the Link calls in Extension.cpp)
	// ======================================

	// Actions (Actions.cpp)
	// Obstacles
	void AddObjectsAsObstacles(RunObject* obj);
	void AddBackdropObstacles(int layer);
	void RemoveObjectsAsObstacles(RunObject* obj);
	void RemoveBackdropObstacles();
	void RemoveAllObstacles();
	void RefreshBackdrops(int layer);
	void RefreshBackdropsInArea(int x, int y, int width, int height, int layer);
	void SetBackdropPrecision(int precision);
	// Terrain
	void AddObjectsAsTerrain(RunObject* obj, const TCHAR* name, float multiplier);
	void AddAreaAsTerrain(int x, int y, int width, int height, const TCHAR* name, float multiplier);
	void RemoveObjectsFromTerrain(RunObject* obj);
	void RemoveAllTerrain();
	// Pathfinder
	void SetPathfinderSizePercent(int percent);
	void GivePersonalSpace(RunObject* obj, int minRadius, int maxRadius);
	void RemovePersonalSpace(RunObject* obj);
	void RemoveAllPersonalSpace();
	void MakeObjectsFlee(RunObject* obj, RunObject* threat, int safeDistance, float stretch);
	void StopObjectsFleeing(RunObject* obj);
	// Map
	void SetPathfindingResolution(int cellSize);
	void RebuildMap(int width, int height, int cellSize, int originX, int originY);
	void RebuildMapToFitFrame(int cellSize);
	// Performance
	void LimitCellsPerFrame(int cells);
	void SetDestinationPrecision(int cells);
	void SetMovingTargetUpdate(int frames);
	void SetMaxChaseDistance(int pixels);
	void SetCrowdSpreading(int strength);
	void SetMaskObstacleUpdate(int frames);
	// Pathfinder debug
	void DebugShowMap(int on);
	void DebugShowObject(RunObject* obj, int on);
	void DebugShowAllObjects(int on);

	// Conditions (Conditions.cpp)
	// Obstacles
	bool PositionIsObstacle(int x, int y);
	// Terrain
	bool ObjectIsOverTerrain(int objectList, const TCHAR* name);
	bool ObjectIsOverAnyTerrain(int objectList);
	// Pathfinder: path is clear
	bool ObjectHasClearPath(int objectListA, int objectListB);
	bool AllObjectsHaveClearPath(int objectListA, int objectListB);
	bool PathBetweenPositionsIsClear(int ax, int ay, int bx, int by, int radius);
	// Pathfinder: destination reached
	bool ObjectHasReached(int objectListA, int objectListB, int distance);
	bool AllObjectsHaveReached(int objectListA, int objectListB, int distance);
	// Pathfinder: fleeing
	bool ObjectIsFleeing(int objectList);
	bool ObjectReachedFleeDestination(int objectList);
	// Pathfinder: line of sight
	bool ObjectCanSeeObject(int objectListA, int objectListB, int distance);
	bool LineOfSightBetweenPositions(int x1, int y1, int x2, int y2);
	// Pathfinder debug
	bool OnWarning();

	// Expressions (Expressions.cpp)
	// Obstacles
	int IsObstacle(float x, float y);
	int ObstacleCells();
	// Terrain
	const TCHAR* TerrainAt(float x, float y);
	float TerrainCostAt(float x, float y);
	// Pathfinder: direction
	float Direction(int fixedA, int fixedB, int directions);
	float DirectionAt(float ax, float ay, float bx, float by, float radius, int directions);
	float DirectionToNearest(int fixedA, int fixedAnyTarget, int directions);
	// Pathfinder: direction when fleeing
	float FleeingDirection(int fixedA, int directions);
	// Pathfinder: distance
	float PathDistance(int fixedA, int fixedB);
	float PathDistanceAt(float ax, float ay, float bx, float by, float radius);
	float DistanceToNearest(int fixedA, int fixedAnyTarget);
	int NearestTarget(int fixedA, int fixedAnyTarget);
	int HasReached(int fixedA, int fixedB, int distance);
	// Pathfinder: is path clear
	int HasPath(int fixedA, int fixedB);
	int HasPathAt(float ax, float ay, float bx, float by, float radius);
	// Map
	int MapWidth();
	int MapHeight();
	int CellSize();
	// Performance
	float PathMemory();
	int RememberedPaths();
	// Pathfinder debug
	const TCHAR* LastWarning();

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
