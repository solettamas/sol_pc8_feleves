#pragma once

#include <random>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "sol_pc8_feleves/point.hpp"

class RRTPlanner
{
public:
    explicit RRTPlanner(rclcpp::Clock::SharedPtr clock);

    bool planStep();
    bool isPathFound() const;
    visualization_msgs::msg::MarkerArray getVisualizationMarkers() const;
    void setMap(nav_msgs::msg::OccupancyGrid::SharedPtr map);
    void initialize(Point start, Point goal);
    double getPathLength();

private:
    struct Node
    {
        Point position;
        int parent;
    };

    Point randomPoint();
    bool isCollisionFree(const Point a, const Point b) const;
    bool isOccupied(double wx, double wy) const;
    void constructPath(int goal_node_idx);

    double min_x_ = 0.0;
    double max_x_ = 10.0;
    double min_y_ = 0.0;
    double max_y_ = 10.0;
    int width_ = 0;
    int height_ = 0;
    double step_size_ = 0.3;
    double goal_bias_ = 0.1;
    double resolution_ = 0.1;
    bool finished_ = false;
    nav_msgs::msg::OccupancyGrid::SharedPtr map_;
    std::vector<Node> nodes_;
    std::vector<Point> final_path_;
    Point start_ = {1, 1};
    Point goal_ = {10.0, 10.0};
    std::mt19937 rng_;
    rclcpp::Clock::SharedPtr clock_;
    bool path_found_ = false;
};
