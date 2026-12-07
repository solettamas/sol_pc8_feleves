cmake_minimum_required(VERSION 3.8)
project(sol_pc8_feleves)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

set(ament_dependencies
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
)

add_executable(display_map src/display_map.cpp)
ament_target_dependencies(display_map ${ament_dependencies})

add_executable(benchmark_node
  src/benchmark_node.cpp
  src/rrt_planner.cpp
  src/astar_planner.cpp
  src/dijkstra_planner.cpp
)
ament_target_dependencies(benchmark_node ${ament_dependencies})
target_include_directories(benchmark_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)


target_link_libraries(display_map "${cpp_typesupport_target}")

# add_executable(simple_sub_node src/print_pose.cpp)
# ament_target_dependencies(simple_sub_node ${ament_dependencies} )

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(TARGETS
display_map
benchmark_node
DESTINATION lib/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_dependencies(rclcpp nav_msgs visualization_msgs)

ament_package()