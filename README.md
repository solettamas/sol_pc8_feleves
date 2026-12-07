# `sol_pc8_feleves` package
ROS 2 C++ package.  [![Static Badge](https://img.shields.io/badge/ROS_2-Humble-34aec5)](https://docs.ros.org/en/humble/)
## Description
**ENG**: A ROS 2 Humble path-planning demo that runs RRT, A*, and Dijkstra on a 2D occupancy grid. Set a goal in RViz to visualize each search and compare the resulting path lengths and compute times.

**HUN**: ROS 2 Humble útvonaltervezési bemutató, amely az RRT, A* és Dijkstra algoritmusokat futtatja egy kétdimenziós foglaltsági rácson (occupancy grid). Az RViz-ben kijelölt célponttal megjeleníthető a keresés, és összehasonlítható az útvonalhossz és a számítási idő.

<p align="center"><img src="img/demo.gif" width="60%" /></p>

## Code documentation

See the [project wiki](wiki/README.md) for the architecture, planner APIs and
algorithms, ROS topics, parameters, and build/run instructions.

The project documentation was created with the assistance of AI.

## Packages and build

It is assumed that the workspace is `~/ros2_ws/`.

### Clone the packages
``` r
cd ~/ros2_ws/src
```
``` r
git clone https://github.com/solettamas/sol_pc8_feleves
```

### Build ROS 2 packages
``` r
cd ~/ros2_ws
```
``` r
colcon build --packages-select sol_pc8_feleves --symlink-install
```

<details>
<summary> Don't forget to source before ROS commands.</summary>

``` bash
source ~/ros2_ws/install/setup.bash
```
</details>

``` r
ros2 launch sol_pc8_feleves benchmark.launch.py
```
## Diagram

``` mermaid
graph LR
    map_publisher([display_map]):::red -->|publishes| map_topic["/map<br/>nav_msgs/OccupancyGrid"]:::light
    map_topic -->|subscribes| benchmark
    map_topic -->|displays| rviz([RViz2]):::red

    rviz -->|publishes goal| goal_topic["/goal_pose<br/>geometry_msgs/PoseStamped"]:::light
    goal_topic -->|subscribes| benchmark

    subgraph benchmark["benchmark_node"]
        direction LR
        rrt["RRT"]:::dark --> astar["A*"]:::dark --> dijkstra["Dijkstra"]:::dark
    end

    benchmark -->|publishes markers| marker_topic["/planner_markers<br/>visualization_msgs/MarkerArray"]:::light
    marker_topic -->|displays| rviz

classDef light fill:#34aec5,stroke:#152742,stroke-width:2px,color:#152742
classDef dark fill:#152742,stroke:#34aec5,stroke-width:2px,color:#34aec5
classDef white fill:#ffffff,stroke:#152742,stroke-width:2px,color:#152742
classDef red fill:#ef4638,stroke:#152742,stroke-width:2px,color:#fff
```

