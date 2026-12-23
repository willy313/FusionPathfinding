# Directional pathfinder for Clickteam Fusion
NOTE: This is an AI coded extension. Made with Claude.

Top-down pathfinding for many objects at once. You add your walls, then ask **which direction an object should move to reach another object**. Everything heading for the same spot shares one calculation, so it stays fast with many instances. The answer is a smooth direction, not a jump between a few fixed angles.

## Get the extension
Actions tab -> latest "Build MFX" run -> Artifacts -> `DirectionalPathfinder`. `INSTALL.txt` inside says where the two `.mfx` files go (close Fusion first).

## Quick start (Ball and other built-in movements)
Add one **Directional pathfinder** object to the frame, then:

```
* Start of Frame
    Directional pathfinder : Add backdrops on layer -1 as obstacles   <- -1 = all layers
    Directional pathfinder : Add Wall as obstacles            <- only for walls that are active objects

* Always
    Enemy : Set direction to Direction("Directional pathfinder", Fixed("Enemy"), Fixed("Player"), 32)
```

That is all. (Or tick **Add backdrops as obstacles on start** in the properties instead of the first line.) The extension reads each enemy's position and size by itself, so there is no padding to type in and no target ID. Put each moving object's **hotspot at its centre**.

`Direction(..., 32)` returns Fusion's own direction number (0-31), so it goes straight into **Set direction**. If there is no path, or the object has already arrived, it returns the object's own current direction, so the object keeps its heading.

### Directions argument
| Last argument | Returns |
|---|---|
| `4`, `8`, `16`, `32` | Fusion direction number on the 0-31 scale, snapped to that many directions (4 gives 0/8/16/24) |
| `360` | smooth angle in degrees, 0 = right, 90 = up, counter-clockwise |

For custom movements (Mover with an angle, physics, your own speed code) use `360`, or `DirectionAt` with positions.

## How it works
- **Map and cells:** pathfinding sees the frame as cells (16 px by default), like pixels in a low-resolution image. Obstacles mark cells as blocked. The cell size is the pathfinding resolution: smaller cells follow walls more precisely but are slower. Set it in the properties, or while the game runs with **Set pathfinding resolution** (menu: Map), which keeps the obstacles and terrain: objects added as obstacles stay where they were added, and backdrops are read again from the layers they came from. The two **Rebuild map** actions make a new, empty map instead.
- **Fields on demand:** the first time somebody asks for a path to a spot, the extension builds one field for that spot and keeps it. Every object heading for the same cell with the same size reuses it. A target that moves to a new cell gets a new field. Fields are remembered (at most 256) and forgotten when nobody has asked for them for 600 frames. All remembered fields and their cell costs share **64 MB**: when that is full, the one used least recently is dropped (see **Memory** under Performance).
- **Object size:** the radius comes from the moving object itself: the distance from its hotspot to the farthest corner of its image. Cells closer to a wall than that radius are blocked, and the area out to twice the radius costs more to cross, which keeps paths off walls and corners. Objects of different sizes get slightly different fields automatically. Gaps too narrow for an object are closed to it, but one that ends up in such a spot anyway (pushed there by others or by the Physics movement) is led out again, round corners if needed.
- **Cost:** a direction lookup is a constant-time read, however many objects ask. Asking `HasPath`, `PathDistance` and `Direction` for the same two objects in one frame works the path out only once.
- **Changes:** when obstacles change, a field is recalculated the next time it is asked for, not before. Changes that leave the map as it was (an object added again on the same spot, a refresh that finds the same backdrops) cost nothing.

## Obstacles
| Action (menu: Obstacles) | Use |
|---|---|
| Add backdrops as obstacles (layer) | Backdrops whose obstacle type is Obstacle. Layer 1 is the first layer, -1 = all layers. Also available as the property "Add backdrops as obstacles on start" (all layers) |
| Add objects as obstacles | Active objects, by their current position and size. Add them again after they move. Removing is exact, even where objects overlap. Destroyed objects are removed from the obstacles automatically. Objects of other extensions that give a collision mask (a tile map, for example) are added by that mask instead: only the cells with solid pixels become obstacles, and the extension follows changes to the mask and the object's moves by itself (see **Update obstacles from other extensions every N frames** under Performance). Other extensions without a mask are added by their rectangle; if one gives a mask later (its collision is turned on, or its map is loaded), the mask replaces the rectangle by itself |
| Remove object obstacles / Remove backdrop obstacles / Remove all obstacles | Take them away again. Removing backdrop obstacles leaves object obstacles in place, and the other way round |
| Refresh all backdrops (layer) / Refresh backdrops in an area | Only needed when backdrops change while the game runs (pasted backdrops, destructible walls): reads them again. Fusion only turns an image pasted into the background into an obstacle after the events have run, so the extension reads the area again on the next two frames as well: the refresh may come before or after the paste in the same event, and the new wall is there from the next frame. Whichever layer you give, all layers you have read backdrops from are read again, so walls on the others stay. On a big map, prefer **Refresh backdrops in an area**: **Refresh all backdrops** reads the whole map on three frames in a row |
| Set backdrop obstacle precision | 0 (default) = careful: a cell touching a backdrop at all is blocked, so narrow gaps may get blocked. 1 = exact: only the middle of the cell counts, so gaps keep closer to their real width. Use it **before** adding or refreshing backdrops |

Layers are counted from 1, as in Fusion's layer list. Layer numbers are untested in this version: if the wrong layer is used, please report it.

## Terrain (menu: Terrain)
Obstacles block. Terrain makes ground **quicker or slower to cross**: paths go round slow terrain when that is quicker, cross it when there is no reasonable way round, and take fast terrain (a road, a river current) when the detour pays. Use it for swamps, mud, hazards, a boss's corner, roads.

| Action | Use |
|---|---|
| Add objects as terrain (name, cost multiplier) | The objects' rectangles. Add them again after they move. E.g. every *Swamp* object as terrain "Swamp", multiplier 3 |
| Add area as terrain (x, y, width, height, name, cost multiplier) | A rectangle in frame coordinates. Adding the same rectangle again changes it rather than adding another, so it may be done every frame. A rectangle at a new position is a new area; there can be 1,000 of them, after which each new one replaces the oldest (with a warning) |
| Remove objects from terrain / Remove all terrain | Take it away again |

- **Cost multiplier:** 1 = normal, 2 = twice as slow, 3 = three times as slow, 0.5 = twice as fast, 0.25 = four times as fast. Anything from 0.1 to 100 (100 is nearly a wall; outside that range the nearest allowed value is used).
- **Name:** anything, e.g. "Swamp". The conditions **Object is over terrain "Swamp"** and **Object is over any terrain**, and `TerrainAt$(x, y)`, tell where an object is, so you can slow it down there. Upper and lower case do not matter. Several areas may share a name.
- **The pathfinder only chooses the way.** Objects move at whatever speed your events give them, so lower an enemy's speed while it is over the swamp, and raise it on the road, or the detour will not pay off for real.
- **Overlapping terrain:** the area added last wins, e.g. add the swamp first and then the road across it. Adding an object again makes it the newest.
- **Distances stay in pixels:** `PathDistance`, "has reached (within N px)" and the other distances are the real length of the way the path takes. Terrain changes which way that is, not how it is measured. (Fleeing is the exception: its safe distance counts slow terrain as farther, see Fleeing.)
- Terrain is part of the shared paths, so it suits things that do not move much: every change means working the paths out again. **Do not add the objects you are steering as terrain** (the enemies themselves): use personal space (below) for that.

## Personal space (crowds)
`Give all Enemy personal space, radius 8 to 14 px` (menu: Pathfinder > Add personal space to object) is set once. From then on every enemy instance (also ones created later) pushes its neighbours apart whenever `Direction(...)` is asked for it, and never pushes itself.

**Personal space is a circle around the object's centre (its hotspot)**, not an extra margin around its whole body. Two objects start pushing each other when their circles touch, and may overlap a little (about a third of the circle) when something pulls them together, such as chasing the same target. With a radius of `0` the largest circle that fits inside the object's image is used. A circle smaller than the object lets bodies overlap more; a larger one keeps them further apart.

**Minimum and maximum.** Objects keep the maximum radius when there is room. One that is stuck, pressed against others without getting anywhere for half a second, squeezes towards the minimum (over a third of a second, only as far as the crowd presses it), and grows back to the maximum over two seconds once it is free. So a group blocking a narrow way packs tighter and lets the others through, and a crowd gathering at a target packs in closer around it instead of forming a long tail. A minimum of `0` (or the same as the maximum) means it never squeezes. The green circle of **Show object outline on screen** shows the current radius.

The push never drives a unit into a wall: near walls the part of the direction that points at the wall is removed. All objects with personal space keep away from each other, also across object types. An object that has it twice, for its own type and through a qualifier, uses its own type's. `Remove personal space from object` switches it off for one object type, `Remove all personal space` for all of them. Only `Direction` (the Fixed-value version) includes the push.

Crowded corridors can still jam: avoidance nudges units apart, it does not plan routes for a queue.

## Pathfinder size
`Set size of all pathfinder objects` (menu: Pathfinder) scales the size every object is given, in percent of its own size: 100 = a circle that reaches the farthest corner of its image, so its whole image fits. The default is **50**: for a square sprite with its hotspot in the middle, a circle a little smaller than its body (about 70% of its half width), so objects fit through gaps about as wide as they are; paths still keep away from walls where there is room. Lower it if objects should fit through narrower gaps, raise it (up to 100 or more) to keep them further from walls, for example if their corners catch on walls.

At less than 100 the path can lead an object along a way on which its body touches a wall, and most movements then cancel the whole step. So an object that has not moved for 8 frames although it asks for its direction is helped: `Direction`, `DirectionToNearest` and `FleeingDirection` give it the direction closest to its path in which its real body does not run into an obstacle, until it is past the wall. Objects that get on are never changed.

A target standing against a wall, where a big object's middle cannot go, still counts as reachable when the object can touch it from the nearest spot it can reach (within its size and a cell, with no wall in between): **has a clear path** is true and `HasPath` is 1, and the object goes right up to it. A target behind a wall, or deep in a gap too narrow for the object, still has no clear path.

## Debug drawing (menu: Pathfinder debug)
Shows how the extension sees your scene, **drawn over the game while it runs**. The parts below can be shown on their own or together:

| Action | Shows |
|---|---|
| Show map on screen (also the property "Debug: show the map on screen") | Obstacles in solid red; each terrain area outlined in green with its name and multiplier written inside (for example `MUD 2x`; just `2x` if there is no room for the name, nothing if there is no room at all); and the cell lines |
| Show object outline on screen (object, 1/0) | Each object type shown gets a colour of its own (the first cyan, then yellow, purple, white, ...). A **line in that colour** runs along the edge of the space its hotspot can reach for its size: a gap with no line going through it is too narrow for that object. For each instance: a **circle in the same colour** for its pathfinding size, a **green circle** for its personal space (if it has one), its bounding box in dark red and its hotspot as a magenta cross. Several object types can be shown at once; where their lines would fall on the same spot they are drawn side by side |
| Show all object outlines on screen (1/0) (also the property "Debug: show all object outlines on screen") | The same for every object type the pathfinder works with: objects that ask for a path, their targets, and objects with personal space. A type appears once the extension has worked with it |

While any of it is shown, status lines at the top left of the window say how many paths are remembered and how much memory they use (`PATHS 12  MEMORY 38.0/64 MB`, red when the memory is full, with `PATH MEMORY LIMIT REACHED: PATHS RECALCULATED EVERY FRAME` below it), and whether the cell size had to be raised (`CELL SIZE RAISED FROM 2 TO 34 (MAP TOO BIG)`, see **Memory** under Performance).

The drawing is made when Fusion draws the extension object, so objects drawn in front of it (a higher layer, or in front on the same layer) can cover it. If that happens, put the extension object on the top layer or bring it to the front.

## Conditions
| Condition (menu) | Use |
|---|---|
| **Object has a clear path** (Path is clear) | Picks the instances of the first object that have a clear path to the target, like Fusion's own object conditions: the actions of the event apply to those alone. Negated, it picks the ones without a path. The event runs if at least one instance passes |
| **Object has reached its destination** (Destination reached) | Picks the instances that are within the given distance of the target, or touch a clump of objects with personal space that is, as long as that clump is packed around the target. A queue of objects that only touch each other, with free room left near the target, keeps moving and fills that room first; in a narrow corridor the queue counts as arrived. One touching the clump that has not got any closer for a second (60 frames) has arrived too, so nobody stands pushing and turning back and forth. With a minimum personal space the crowd counts as packed only at that spacing, so it packs in closer. While others queue behind, the ones in front that could still get closer move on into the free room near the target, so they don't block a doorway; they count as arrived again once they can't get closer. The ones that have arrived, and the ones queueing, also make the paths of the others go round them (see **Crowd spreading** under Performance): a crowd wraps around the target instead of piling up on the side it came from, and when the way in is jammed, the ones behind take another way in (another entrance) instead of joining the queue |
| **All objects have a clear path / have reached their destination** | One yes or no for the whole group, e.g. *when all enemies have arrived, open the door*. Does not change which instances are picked |
| **Path between positions is clear** | The same with positions and a radius you choose |
| **Position is inside an obstacle** | Checks one position |
| **Object is over terrain** (name) / **Object is over any terrain** | Picks the instances whose hotspot is on terrain with that name (any upper or lower case), or on any terrain. Negated, the ones that are not |
| **Object is fleeing** (Fleeing) | Picks the instances that were told to flee and are not safe yet (see Fleeing). Negated, the ones that are not fleeing |
| **Object has reached its fleeing destination** (Fleeing) | Picks the instances whose fleeing ended by itself: safe, or at the best spot they could reach. Stays true while they stay there (within two cells), until they flee again or **Stop object fleeing** is used |
| **Object can see object** (Line of sight) | Picks the instances of the first object that see at least one instance of the second within the given distance (0 = any distance): no obstacle on the straight line between their hotspots. The instances of the second object that are seen are picked too (unless negated, or both are the same object), like Fusion's collision conditions. The cells the hotspots are in do not count, so a grenade lying against a wall is still seen |
| **There is a line of sight between two positions** (Line of sight) | No obstacle on the straight line between them. Checked on the map's cells, so it is as fine as the cell size; the line is infinitely thin, so it sees through gaps too narrow to walk through. Positions outside the map are never in sight |
| **On warning** (Pathfinder debug) | Triggered once for every warning the extension gives (see Troubleshooting), at the start of the next frame. `LastWarning$` gives its text, e.g. to show it in a String object while you test |

**Don't use the conditions that pick objects in an event with OR.** In an OR event, Fusion works out the picked instances again from its own records, and it ignores the instances an extension picks, so the actions apply to every instance. If one condition already covers the case, use it on its own: "has reached its fleeing destination" is only true for instances that are not fleeing, so **NOT Object is fleeing → Stop** stops both. Otherwise use two events with the same actions. The extension gives a warning when a condition that picks objects is used in an event with OR.

A chasing enemy without flags or an Always event:

```
* Directional pathfinder: Enemy has a clear path to Player
+ X Directional pathfinder: Enemy has reached Player (within 25 px)      <- negated
    Enemy : Set direction to Direction("Directional pathfinder", Fixed("Enemy"), Fixed("Player"), 32)
```

## Expressions
| Expression | Meaning |
|---|---|
| `Direction(fixedA, fixedB, directions)` | Direction for object A to reach object B. `directions` is 4, 8, 16, 32 or 360 |
| `DirectionAt(ax, ay, bx, by, radius, directions)` | Same with positions and a radius you choose (no crowd avoidance); -1 when there is no path or it has arrived |
| `PathDistance(fixedA, fixedB)` / `PathDistanceAt(...)` | Path length in pixels: the real length of the way the path takes (a decimal number); -1 if there is no path |
| `HasPath(fixedA, fixedB)` / `HasPathAt(...)` | 1 if a path exists, otherwise 0 |
| `IsObstacle(x, y)` | 1 if the position is inside an obstacle |
| `TerrainAt$(x, y)` | The name of the terrain at a position ("" if none) |
| `TerrainCostAt(x, y)` | The terrain's cost multiplier at a position (1 if none) |
| `HasReached(fixedA, fixedB, distance)` | 1 if object A has reached object B |
| `DirectionToNearest(fixedA, fixedAny, directions)` | Direction for object A to whichever instance of another object is nearest *by path* (around walls, not in a straight line) |
| `DistanceToNearest(fixedA, fixedAny)` | Path length to that nearest instance; -1 if none can be reached |
| `NearestTarget(fixedA, fixedAny)` | The Fixed value of that nearest instance (-1 if none), so you can pick it, e.g. to destroy a health pack when it is collected |
| `FleeingDirection(fixedA, directions)` | Direction for an object that was told to flee (see Fleeing); its own direction once it is safe |
| `MapWidth`, `MapHeight` (in cells), `CellSize` (pixels), `ObstacleCells` (cells that hold an obstacle) | Information for checking your setup. `CellSize` is the size in use: bigger than the one asked for if the map would have been too big |
| `PathMemory` (MB, a decimal number), `RememberedPaths` | How much memory the remembered paths use, and how many there are (see **Memory** under Performance) |
| `LastWarning$` | In **On warning**: the warning that triggered it. Anywhere else: the latest warning ("" if there was none) |

`Fixed("Enemy")` is Fusion's expression for an object's unique id, found under the Enemy object's expressions.

### Nearest of several objects
`DirectionToNearest(Fixed("Enemy"), Fixed("HealthPack"), 360)` sends each enemy to the health pack nearest to it by path. `Fixed("HealthPack")` is one instance, but it stands for **all** instances of HealthPack, picked or not. One path is worked out to all of them together and shared by every object of the same size, so it costs about the same as a path to one object. It is worked out again when a health pack is created, destroyed or moves to another cell. The list of health packs is made once per frame, the first time it is needed: one created or destroyed after that counts from the next frame on. If object A is itself one of the objects looked for, its own instance counts too (distance 0), so use two different objects.

### Fleeing
Fleeing leads away from a threat along real paths. The technique is known from roguelike games as a "flee map": it prefers places that are really far from the threat, so a fleeing object does not run into a dead end that only *looks* far away.

The easy way is the action **Make object flee from object** (menu: Pathfinder) with the condition **Object is fleeing**. For example, enemies that see a grenade run from it, and chase the player otherwise:

```
* Directional pathfinder : Enemy can see Grenade (within 200 px)
	Directional pathfinder : Make Enemy flee from Grenade (safe distance 300 px, stretch 1.2)

* Directional pathfinder : Enemy is fleeing
	Enemy : Set direction to FleeingDirection( "Directional pathfinder", Fixed( "Enemy" ), 32 )
	Enemy : Start

* NOT Directional pathfinder : Enemy is fleeing
+ Directional pathfinder : Enemy has a clear path to Player
	Enemy : Set direction to Direction( "Directional pathfinder", Fixed( "Enemy" ), Fixed( "Player" ), 32 )
	Enemy : Start

* NOT Directional pathfinder : Enemy is fleeing
+ NOT Directional pathfinder : Enemy has a clear path to Player
	Enemy : Stop

* NOT Directional pathfinder : Enemy is fleeing
+ Directional pathfinder : Enemy has reached Player (within 64 px)
	Enemy : Stop
```

To make them wait where they fled to for a while instead of coming straight back, stop them there and only end it after a few seconds (put this event above the chase events, and add **NOT Enemy has reached its fleeing destination** to those):

```
* Directional pathfinder : Enemy has reached its fleeing destination
	Enemy : Stop
	Enemy : Add 1 to Alterable Value A

* Enemy : Alterable Value A > 180
	Enemy : Set Alterable Value A to 0
	Directional pathfinder : Stop Enemy fleeing
```

- **Which threats:** an enemy runs from the instances of the threat that are picked when the action runs, all at once, so it never runs from one into another. After **can see**, those are the grenades that were seen; with no condition on the threat, every grenade (of more than 256, the nearest). A grenade thrown later only counts once the action is done again for it (for example when the enemy sees it), so enemies far away don't start running from a grenade they never saw.
- **Fleeing ends by itself** once the object is the safe distance away from all of them by path, or has reached the best spot it can get to (the farthest place, or a corner it cannot leave), so it never stands pushing into a wall. In a group, the ones that cannot get any closer to that spot because the others are already there (about one and a half seconds without getting anywhere) have arrived too, so they don't stand jostling for ever. When a threat is gone (a mine that disappeared, a grenade that exploded), it keeps fleeing from where it last was, until it is that far from there too. **Stop object fleeing** ends it at once. A safe distance larger than the map means fleeing only ends with Stop. Doing the action again while the object flees updates the settings and adds threats it did not know yet.
- **Safe distance** (pixels, by path): 0 = keep running as far away as possible, until Stop is used. Places the threat cannot reach at all count as safe. It is measured by how long the way takes, so slow terrain counts as farther and fast terrain as nearer (and squeezing along walls a little farther).
- **Stretch** (1 to 10): how willing the object is to slip past the threat to reach better escape routes. 1 = away from it, around walls to the places that are really far, but not past the threat, so it can end up cornered; 1.5 to 2 = breaks out sideways, past the threat if that leads somewhere much better. Different enemies can use different values, for example an alterable value.
- Personal space applies to fleeing objects too.
- Cost: about one and a half to three normal paths, shared by every object of the same size fleeing from the same threat with the same settings. The fleeing state is forgotten when the object is destroyed or the frame ends.

**Fleeing from a position** (an explosion, a noise): create an invisible object there and make the enemies flee from it.

## Performance (menu: Performance, or the properties)
The expensive moment is when a target moves into another cell, because the path to it has to be worked out again. These settings make that happen less often or cost less. Apart from Crowd spreading, the defaults change nothing.

| Setting | What it does |
|---|---|
| **Limit path calculations per frame** (cells, 0 = no limit) | Only needed on big maps. Working out a path goes through every cell of the map once (less with **Maximum chase distance**), and each target and each object size needs a path of its own. This sets how many cells may be worked through per frame, all paths together, so a long calculation is spread over a few frames instead of causing a stutter. Objects keep their previous path until the new one is ready. A 1920 x 1080 frame with 16 px cells has only about 8,000 cells, which takes well under a millisecond, so it needs no limit. On a big map, start with about a quarter of its cells (`MapWidth` x `MapHeight` is the number of cells, e.g. 625 x 625 = 390,000; a quarter is about 100,000): a new path then takes up to 4 frames. Lower numbers mean less work per frame but paths that react later. A limit too low for the map is raised (with a warning) so that a path is always ready within half a second (30 frames): at least a thirtieth of the map's cells per frame. Without a limit, the extension warns once when paths on a big map take so much work in one frame that the game may stutter |
| **Follow targets every N cells** (1 = exact) | The distance, in cells, a target can move before paths change. Higher numbers group nearby spots together, so a moving target needs new paths less often. Objects still go to the target's exact position when they get close. A target next to a wall is not grouped across it: there its exact spot is used, so paths never lead round to the wall's other side. Try 2-4 on large maps |
| **Update moving targets every N frames** (1 = every frame) | How often paths follow a target that is moving. Higher numbers save work, but objects head for where the target was a moment ago. Try 2-5 for fast targets |
| **Maximum chase distance** (0 = no limit) | Objects farther than this from their target, by path, get no path: `HasPath` is 0 and `Direction` gives their own direction, so they keep going the way they were heading. Paths are only worked out this far, which saves a lot of work on large maps. For games where enemies only react when the target is near |
| **Crowd spreading** (0 = off, 1 to 10; default 6) | For objects with personal space. When objects crowd round their target (see **Object has reached its destination**), the ones still coming walk round the crowd to a free side instead of queueing behind it, so the crowd gathers on all sides of the target instead of forming a tail. If the way in is jammed they take another entrance, if there is one, even a longer one. The number is how much they avoid the crowd: crossing a cell where the crowd stands counts as walking that many extra cells (up to twice that where it is packed). **1-3**: they only step round a small crowd. **4-6**: they spread round the target and use a second entrance when the first is jammed. **7-10**: they take a long way round rather than push through. **0**: off; they queue behind each other. It costs one extra path calculation per target with a crowd, around the crowd only, redone at most every 10 frames (or every N frames if "Update moving targets every N frames" is higher). Also the action **Set crowd spreading** |
| **Update obstacles from other extensions every N frames** (1 = every frame; default 6) | For objects added as obstacles that give their own collision mask (other extensions, such as tile maps). The pathfinder checks their masks for changes this often; when the solid parts changed or moved, the cells that changed are updated and the paths are worked out again (spread over frames by **Limit path calculations per frame**). An unchanged mask costs only a comparison. Higher numbers save work, but paths take a moment longer to notice a change |

**Memory.** The remembered paths and the cell costs they are worked out with share 64 MB; you don't need to set anything. A path holds 8 bytes per cell of the map, and the cell costs for each object size 4 more, so a 1920 x 1080 frame in 16 px cells (8,000 cells) takes well under 0.1 MB a path and all 256 fit, while a map of a million cells takes 8 MB a path and only a handful fit. When the memory is full, the path used least recently is dropped and worked out again when it is asked for. If the paths in use this frame do not all fit, a few are worked out per frame and the others wait (objects keep their heading, or follow the previous path, meanwhile); the extension then warns "Path memory limit reached" and the debug drawing shows it in red. Fewer different destinations, a bigger cell size or **Follow targets every N cells** help. A map of more than about a million cells (1024 x 1024) gets bigger cells automatically, so it still covers the whole area, with a warning; `CellSize` gives the size used. (That limit leaves room for a few paths at once within the 64 MB: a path being worked out needs about twice its size for a moment, and a fleeing object needs two.)

## Tips
- **Cell size:** 16 is a good start. Use 8 for tight spaces. With tiles, pick a size that divides the tile size (8, 16 or 32 for 32 px tiles): other sizes make the walls thicker than they are, which can close one-tile gaps. Larger cells are faster on huge frames and use far less memory (twice the cell size is a quarter of the memory).
- **Many targets:** up to 256 destinations are remembered, as many as fit in 64 MB (see **Memory** above). Beyond that the least recently used is recalculated when asked for again; "Limit path calculations per frame" spreads that work over frames.
- **Stutters:** see Performance above. "Follow targets every N cells" and "Update moving targets every N frames" make new calculations rarer; "Limit path calculations per frame" spreads them over several frames on big maps.
- **Walls from backdrops set to Obstacle do not need to be added again** unless the frame changes.

## Troubleshooting
**Fusion's debugger:** run the frame with the debugger and open the Directional pathfinder object. It shows the map size, how many cells hold obstacles, how many paths are remembered and the memory they use, how many objects have personal space, and the **Last warning**: the extension warns there when it is given something it cannot use (an object with no instances, a layer that does not exist, a value out of range). Each warning is shown at most 5 times (counted afresh when the frame starts again), so one that happens every frame does not flood anything; warnings also go to the debug output (Visual Studio or DebugView). The condition **On warning** is triggered for each of them, with the text in `LastWarning$`, so you can show warnings in the game while you test, without the debugger. The extension never writes files.

Show these in a String or Counter object for the object you are testing:
- `HasPath("Directional pathfinder", Fixed("Enemy"), Fixed("Player"))`: 0 means the extension sees no route (walls, or a gap too narrow for the object).
- `ObstacleCells("Directional pathfinder")`: roughly the number of cells your walls cover. Far too many or too few points at the obstacle import.
- `IsObstacle("Directional pathfinder", X("Enemy"), Y("Enemy"))`: 1 means the enemy's hotspot is inside an obstacle.
- After Fusion's **Load frame position** (or loading a saved game), set the pathfinder up again: add the obstacles and terrain, give personal space, and make fleeing objects flee again. Fusion does not save what an extension like this one remembers. (Not tested yet; please report what you see.)
- The whole map is an obstacle after **Add objects as obstacles** with a tile map or another extension's object, and the on-screen debug drawing says `NO COLLISION MASK: A WHOLE OBJECT IS AN OBSTACLE`: that extension gives no collision mask, so all of its rectangle counts. Turn on its own collision (for a tile map, choose the collision layer); the walls appear a few frames later without adding it again.
- Actions apply to every instance instead of the picked ones: the event probably uses OR (see Conditions); split it into separate events.
- Enemy still touches walls: show its outline on screen (see Debug drawing) and check that its circle (cyan for the first object type shown) covers the whole body. If not, the hotspot is probably off-centre or the image size does not match the object. Use `DirectionAt` with a larger radius for a bigger margin.

## For developers
- The core is plain C++ without Fusion: `src/PathMap.hpp` (the map), `src/PathField.hpp` (a path field: to one destination, to the nearest of several, or away from a threat), `src/Crowd.hpp` (personal space), `src/Unstick.hpp` (freeing objects whose body is stuck against a wall), `src/AnswerMemory.hpp` (remembers answers, so asking the same several times per frame costs very little), `src/DebugPictures.hpp` (on-screen drawing data), `src/MaskObstacle.hpp` (obstacles from other extensions' collision masks) and `src/FlowField.hpp` (ties them together). The Fusion side is `Extension.cpp` (set-up, per-frame update, on-screen drawing), `Actions.cpp`, `Conditions.cpp` and `Expressions.cpp`; `Logger.hpp` keeps the warnings shown in Fusion's debugger.
- Everything that needs more of the Fusion runtime than DarkEdif offers on all platforms (reading backdrops and other extensions' collision masks, the frame and window size, filling rectangles on screen) is in `src/Runtime.cpp`, behind the small interface in `src/FusionRuntime.hpp`. Only Windows has it today; the other runtimes get stand-ins there that warn once (no backdrops, no masks, no debug drawing). A port to Android or iOS fills in those functions; the rest compiles as it is. Fusion's HTML5 runtime takes JavaScript extensions, so there the core headers would be translated (they use nothing from Fusion).
- Tests (run in the "core-tests" CI job, or locally with `g++ -std=c++17 test/<name>.cpp`): `test_flowfield.cpp` (behaviour), `test_body.cpp` (a round-bodied unit that stops when it touches a wall, like a Fusion sprite, must always reach its target), `test_stress.cpp` (odd input: numbers that are not numbers, huge or blocked maps, maps that change every frame, crowds on one spot), `test_features.cpp` (line of sight, the performance settings, nearest and fleeing, getting out of tight spots, bodies stuck against walls), `test_flee.cpp` (a group of enemies with personal space fleeing from a mine on a real level: nobody may get stuck on a wall, stop in a pocket, or keep fleeing for ever), `test_same.cpp` (the quick ways to answer give exactly the same as working everything out), `test_fuzz.cpp` (thousands of frames of random actions and questions with random and hostile values: every answer must be finite and in range, no frame slow, memory bounded) and `test_logger.cpp`.
- `python test/compare_versions.py <commit>` compares this version with an earlier one: the time per frame for 4,000 objects, and whether every direction, every yes or no and every position is exactly the same. The "Compare with an earlier version" workflow does it with the Windows compiler.
- `python test/check_signatures.py` compares `DarkExt.json` with the C++ declarations; it runs first in the build.
- Renaming an editor property keeps its saved value only if the old name is given as `OldTitle` in `DarkExt.json`. Properties are grouped under headings (`Group` entries in the JSON, always open); saved values are found by title, so moving a property under another heading keeps its value.
- `tools/MenuEditor.html` is an editor for the menus and texts; `python tools/update_menu_editor.py` refreshes it from `DarkExt.json`.
- Keep the identifier (`FLWF`) stable. Events in a Fusion project remember the ID of each action, condition and expression, and the types of its parameters. Until the first release, the IDs are the positions in the menu, top to bottom (headings and separators do not count). **When you release**, run `python test/check_signatures.py --release` and commit the file it writes (`test/released_ids.json`): from then on the check in the build fails if anything released gets another ID, function, parameter type or return type. New ones are added at the end of the lists in `DarkExt.json` (they get the next free ID), and may stand anywhere in the menu.
