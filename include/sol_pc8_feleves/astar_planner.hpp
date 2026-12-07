#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "sol_pc8_feleves/point.hpp"

class AStarPlanner
{
public:
    explicit AStarPlanner(rclcpp::Clock::SharedPtr clock);

    bool planStep();
    void setMap(nav_msgs::msg::OccupancyGrid::SharedPtr map);
    void initialize(Point start, Point goal);
    visualization_msgs::msg::MarkerArray getVisualizationMarkers() const;
    bool isPathFound() const;
    double getPathLength() const;

private:
    struct GridCell
    {
        int row;
        int col;

        bool operator==(const GridCell other) const
        {
            return row == other.row && col == other.col;
        }
    };

    struct OpenEntry
    {
        double f_cost;
        GridCell cell;

        bool operator>(const OpenEntry rhs) const
        {
            return f_cost > rhs.f_cost;
        }
    };

    std::size_t cellIndex(const GridCell &cell) const;
    GridCell worldToGrid(Point point) const;
    Point gridToWorld(const GridCell &cell) const;
    bool inBounds(const GridCell cell) const;
    bool isOccupied(const GridCell cell) const;
    double heuristic(const GridCell &a, const GridCell &b) const;
    void reconstructPath();

    double min_x_ = 0.0;
    double min_y_ = 0.0;
    int width_ = 0;
    int height_ = 0;
    double resolution_ = 0.1;
    bool finished_ = false;
    int map_width_ = 0;
    int map_height_ = 0;
    GridCell start_cell_ = {0, 0};
    GridCell goal_cell_ = {10, 10};
    nav_msgs::msg::OccupancyGrid::SharedPtr map_;
    std::vector<Point> final_path_;
    Point start_ = {1, 1};
    Point goal_ = {10.0, 10.0};
    rclcpp::Clock::SharedPtr clock_;
    int nodes_expanded_ = 0;
    bool path_found_ = false;
    std::priority_queue<OpenEntry, std::vector<OpenEntry>,
                        std::greater<OpenEntry>> open_pq_;
    std::vector<bool> open_set_;
    std::vector<bool> closed_set_;
    std::vector<GridCell> came_from_;
    std::vector<double> g_cost_;
};
