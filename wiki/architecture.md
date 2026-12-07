# Architecture and data flow

## Nodes

### `display_map`

Implemented in [`src/display_map.cpp`](../src/display_map.cpp). This node
creates a `nav_msgs/msg/OccupancyGrid` with frame ID `map`, origin `(0, 0)`,
and resolution `0.1`. Free cells have value `0`; the boundary and example
obstacles have value `100`. The map dimensions come from the `width` and
`height` parameters (both default to `100`).

The map is published once on `/map` with transient-local QoS. The benchmark
uses matching transient-local QoS so it can receive the map even if it starts
after the publisher has sent it.

### `benchmark_node`

Implemented in [`src/benchmark_node.cpp`](../src/benchmark_node.cpp). It
subscribes to `/map` and `/goal_pose`, creates the three planners, and
publishes their `MarkerArray` output on `/planner_markers`.

The start position comes from the `start_x_` and `start_y_` parameters
(defaults: `1.0`, `1.0`). The goal is taken from the x and y position in the
latest `PoseStamped` message.

## Benchmark sequence

The node uses a 50 ms wall timer and runs the planners in this order:

1. RRT
2. A*
3. Dijkstra
4. Complete

RRT and A* each receive one `planStep()` call per timer tick. Dijkstra can
receive up to 30 calls per tick. The benchmark accumulates the time spent
inside planner calls and logs the completion status, accumulated compute time,
and path length for each planner.

When a new map or goal arrives, the node clears existing markers and resets
the benchmark to start again with RRT. It waits until both a map and a goal
are available before planning.

## Visualization

Each planner returns a `visualization_msgs/msg/MarkerArray`:

- RRT draws its search tree and final path.
- A* and Dijkstra draw open cells, visited cells, and the final path.
- Markers use the `map` frame and are stamped using the ROS clock.

The three planners use separate marker namespaces so their visualizations can
be distinguished in RViz.

## Build organization

[`CMakeLists.txt`](../CMakeLists.txt) builds `display_map` separately. The
`benchmark_node` target compiles the benchmark and all three planner `.cpp`
files together. Planner source files are not included into one another;
`benchmark_node.cpp` uses the public headers under
[`include/sol_pc8_feleves`](../include/sol_pc8_feleves).
