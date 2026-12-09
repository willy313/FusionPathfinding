#pragma once
#include "DarkEdif.hpp"
#include "FlowField.hpp" // must be here, not only in Common.hpp: DarkEdif library files include Extension.hpp directly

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
	FlowPath::System sys;
	bool pendingStartImport = false;   // import Fusion obstacles on the first Handle()
	int importPrecision = 0;           // 0 = a cell is blocked if any part of it touches an obstacle; 1 = only if its central half does
	int sizePercent = 100;             // pathfinding size of objects as a percentage of their own size
	// Objects added as obstacles: Fixed value -> the cells they cover, so they can be moved or removed exactly.
	std::unordered_map<int, FlowPath::CellRect> objectObstacles;
	// Object types whose instances keep their distance from each other (see Crowd in FlowField.hpp)
	struct AvoidGroup { short oil; float radius; }; // radius = personal space around the hotspot (0 = the object's own size)
	std::vector<AvoidGroup> avoidGroups;

	// On-screen debug drawing (see the end of Extension.cpp): the map, and the size of chosen object types, can be shown together.
	bool debugShowMap = false;
	std::vector<short> debugObjects;   // object types whose pathfinding size is shown
	bool debugWasShown = false;        // so turning it off triggers one last redraw that clears the screen
	int debugFramesWithoutDisplay = 0; // frames the drawing was on without Fusion asking the object to draw
	// RGB -> 1x1 images of that colour: { image for the game window (a texture in Direct3D), the same in memory }
	std::unordered_map<std::uint32_t, std::pair<void*, void*>> debugBrushes;
	const char* debugMethodName = "not chosen yet"; // shown by Diagnostics$
	int debugMethod = 0;               // how rectangles are drawn: 0 = not chosen yet, else one of DebugMethod in Extension.cpp
	bool DebugDrawingOn() const { return debugShowMap || !debugObjects.empty(); }
	void DebugCoverWindow();
	void DebugDraw();
	void DebugFreeBrushes();

	// Helpers
	// object -> hotspot position, pathfinding radius and (optionally) its current direction 0-31 (-1 if unknown)
	bool Resolve(int fixedValue, float& x, float& y, float& radius, int* currentDirection = nullptr);
	void ApplyObjectObstacles(bool add);
	void ImportFusionObstacles(int layer);
	void ImportCells(int layer, const FlowPath::CellRect& cells, bool clearFirst);
	void ApplyObjectZones(bool add, int padding);
	// Shared by the four object conditions: reachedMode asks "reached its destination" instead of "clear path"; any asks for at least one instead of all.
	bool EvaluateObjects(int objectListA, int objectListB, int distance, bool reachedMode, bool any);
	// "Has this object reached its destination?" Crowd-wide answer for one target and distance, kept for the tick.
	struct ReachCache { std::uint64_t tick = ~0ull; int fixedB = 0; int distance = -1; std::size_t agents = 0; std::vector<char> reached; };
	ReachCache reachCache;
	const std::vector<char>& ReachedSet(int fixedB, float bx, float by, int distance);
	bool ReachedDestination(int fixedA, float ax, float ay, float aRadius, int fixedB, float bx, float by, int distance);
	void RefreshAgents(); // rebuilds the crowd from the current positions of all avoiding objects

	// Actions
	void CreateGrid(int width, int height, int cellSize, int originX, int originY);
	void CreateGridFitFrame(int cellSize);
	void ClearObstacles();
	void AddFusionObstacles(int layer);
	void AddFusionObstaclesAtLayer(int layer);
	void AddObjectsAsObstacles(RunObject* obj);
	void RemoveObjectsAsObstacles(RunObject* obj);
	void AddObjectsToAvoid(RunObject* obj, int padding);
	void AddPositionToAvoid(int x, int y, int padding);
	void RemoveObjectsToAvoid(RunObject* obj);
	void ClearAreasToAvoid();
	void MakeObjectsAvoidEachOther(RunObject* obj, int space);
	void StopObjectsAvoidingEachOther();
	void SetCellsPerFrame(int cells);
	void RescanFusionObstaclesInArea(int x, int y, int width, int height, int layer);
	void RescanAllFusionObstacles(int layer);
	void SetFusionObstaclePrecision(int precision);
	void SetPathfindingSizePercent(int percent);
	void SetLogFile(const TCHAR* path);
	void DebugSaveGridImage(const TCHAR* path);
	void DebugSaveBoundaryImage(RunObject* obj, const TCHAR* path);
	void RemoveBackdropObstacles();
	void RemovePersonalSpace(RunObject* obj);
	void DebugShowMap(int on);
	void DebugShowObject(RunObject* obj, int on);
	void ClearDiagnostics();

	// Conditions
	bool PositionIsBlocked(int x, int y);
	bool PathBetweenObjectsIsClear(int objectListA, int objectListB);
	bool ObjectReachedDestination(int objectListA, int objectListB, int distance);
	bool AnyPathBetweenObjectsIsClear(int objectListA, int objectListB);
	bool AnyObjectReachedDestination(int objectListA, int objectListB, int distance);
	bool PathBetweenPositionsIsClear(int ax, int ay, int bx, int by, int radius);

	// Expressions
	float Direction(int fixedA, int fixedB, int directions);
	float DirectionAt(float ax, float ay, float bx, float by, float radius, int directions);
	float PathDistance(int fixedA, int fixedB);
	float PathDistanceAt(float ax, float ay, float bx, float by, float radius);
	int HasPath(int fixedA, int fixedB);
	int HasPathAt(float ax, float ay, float bx, float by, float radius);
	int IsBlocked(float x, float y);
	int GridWidth();
	int GridHeight();
	int CellSize();
	int BlockedCells();
	int CachedTargets();
	int HasReached(int fixedA, int fixedB, int distance);
	const TCHAR* LastError();
	const TCHAR* LogPath();
	const TCHAR* Diagnostics();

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
