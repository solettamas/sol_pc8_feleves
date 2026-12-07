# Project documentation

This wiki documents the `sol_pc8_feleves` ROS 2 Humble path-planning demo.
It publishes a sample occupancy grid, accepts a goal from RViz, and runs RRT,
A*, and Dijkstra in sequence.

This documentation was created with the assistance of AI.

## Pages

- [Build and run](build-and-run.md): dependencies, build commands, launch
  arguments, parameters, and ROS topics.
- [Architecture](architecture.md): nodes, data flow, and benchmark execution.
- [Planners](planners.md): planner APIs, algorithm behavior, and limitations.

## Source layout

| Path | Purpose |
| --- | --- |
| `src/display_map.cpp` | Publishes the example `OccupancyGrid`. |
| `src/benchmark_node.cpp` | Subscribes to the map and goal, runs the planners, and publishes visualization markers. |
| `include/sol_pc8_feleves/point.hpp` | Shared 2D point type. |
| `include/sol_pc8_feleves/*_planner.hpp` | Planner class declarations and private state. |
| `src/rrt_planner.cpp` | RRT implementation. |
| `src/astar_planner.cpp` | A* implementation. |
| `src/dijkstra_planner.cpp` | Dijkstra implementation. |
| `launch/benchmark.launch.py` | Starts the map publisher, benchmark node, and RViz. |
| `rviz/benchmark.rviz` | RViz configuration used by the launch file. |

The planner headers define the class interfaces and data members; their method
implementations are in the corresponding `.cpp` files.
