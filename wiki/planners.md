# Planner classes

The planner interfaces are declared in
[`include/sol_pc8_feleves`](../include/sol_pc8_feleves), and implementations
are in `src/`. Each planner receives an `rclcpp::Clock::SharedPtr` so it can
timestamp visualization markers.

## Shared interface

All three classes provide the following operations:

1. Construct the planner with a ROS clock.
2. Call `setMap()` with the occupancy grid.
3. Call `initialize(start, goal)` to reset planner state for a query.
4. Call `planStep()` repeatedly until it returns `false`.
5. Use `isPathFound()`, `getPathLength()`, and
   `getVisualizationMarkers()` to inspect the result.

`Point`, declared in [`point.hpp`](../include/sol_pc8_feleves/point.hpp), is a
2D world-coordinate pair (`x`, `y`). The planners convert between world
coordinates and grid cells using the map origin and resolution. A cell's world
position for the output path is its center.

All planners treat every nonzero occupancy value as blocked. This includes
unknown cells (`-1`) as well as occupied cells.

## RRT

Implemented in [`src/rrt_planner.cpp`](../src/rrt_planner.cpp), with its
interface in [`rrt_planner.hpp`](../include/sol_pc8_feleves/rrt_planner.hpp).

Each step samples a point in the map bounds, choosing the goal directly with
10% probability. It finds the nearest tree node, extends toward the sample by
at most `0.3` map units, and checks the segment for collisions at intervals of
half a map-cell resolution. When a collision-free extension reaches within one
step of the goal, it connects the goal and reconstructs the path.

RRT is stochastic, so its search tree and path can vary between runs. The
current implementation has no iteration or time limit. If it cannot connect
to the goal, it can keep searching indefinitely; in that case, the benchmark
does not advance to A*.

## A*

Implemented in [`src/astar_planner.cpp`](../src/astar_planner.cpp), with its
interface in [`astar_planner.hpp`](../include/sol_pc8_feleves/astar_planner.hpp).

A* searches the eight neighboring cells. Straight moves cost `1`, diagonal
moves cost `sqrt(2)`, and the heuristic is the octile distance for this
movement model. It tracks open and closed cells, then reconstructs the path
when the goal is reached. If the open queue becomes empty first, the search
finishes without a path.

## Dijkstra

Implemented in [`src/dijkstra_planner.cpp`](../src/dijkstra_planner.cpp), with
its interface in
[`dijkstra_planner.hpp`](../include/sol_pc8_feleves/dijkstra_planner.hpp).

Dijkstra uses the same eight-neighbor grid and straight/diagonal move costs as
A*, but orders the frontier by accumulated path cost without a heuristic. It
finishes when it reaches the goal or exhausts the frontier.

## Comparing results

The benchmark logs whether each planner found a path, its accumulated
planner-call time in milliseconds, and the length of its final path. The path
length is calculated by summing straight-line distances between consecutive
world-coordinate waypoints. The reported timing excludes marker construction
and publishing.
