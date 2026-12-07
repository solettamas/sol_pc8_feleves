# Build and run

## Requirements

- ROS 2 Humble
- `colcon`
- The ROS packages declared in [`package.xml`](../package.xml), including
  `rclcpp`, `nav_msgs`, `geometry_msgs`, and `visualization_msgs`

## Build

From the workspace root:

```bash
cd ~/ros2_ws
colcon build --packages-select sol_pc8_feleves --symlink-install
source install/setup.bash
```

## Launch the demo

```bash
ros2 launch sol_pc8_feleves benchmark.launch.py
```

The launch file starts `display_map`, `benchmark_node`, and RViz with the
package's `rviz/benchmark.rviz` configuration. In RViz, use **2D Goal Pose**
to publish a goal. The benchmark begins once it has received both a map and a
goal.

The start position can be changed with launch arguments:

```bash
ros2 launch sol_pc8_feleves benchmark.launch.py start_x:=2.0 start_y:=3.0
```

These launch arguments set the `start_x_` and `start_y_` parameters on
`benchmark_node`. Both default to `1.0`.

## Map parameters

`display_map` declares integer parameters `width` and `height`, both defaulting
to `100`. The launch file does not expose these as launch arguments; they can
be set when running the node directly:

```bash
ros2 run sol_pc8_feleves display_map --ros-args -p width:=120 -p height:=80
```

The map resolution is fixed in the source at `0.1` map units per cell. The
publisher sends the map once, using transient-local QoS so a later subscriber
can still receive it.

## ROS interfaces

| Name | Type | Direction | Description |
| --- | --- | --- | --- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `display_map` publishes; `benchmark_node` subscribes | Occupancy grid used by all planners. |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | RViz publishes; `benchmark_node` subscribes | Goal position. The benchmark uses its x and y coordinates. |
| `/planner_markers` | `visualization_msgs/msg/MarkerArray` | `benchmark_node` publishes; RViz displays | Search progress and final paths. |

The map and goal are interpreted in the map's world coordinate frame. The
benchmark reads the goal position but does not transform it between frames.
