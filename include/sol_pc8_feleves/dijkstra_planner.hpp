#pragma once

#include <cstddef>
#include <functional>
#include <limits>
#include <queue>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "sol_pc8_feleves/point.hpp"

class DijkstraPlanner
{
public:
    explicit DijkstraPlanner(rclcpp::Clock::SharedPtr clock);

    bool planStep();
    void setMap(nav_msgs::msg::OccupancyGrid::SharedPtr map);
    void initialize(Point start, Point goal);
    bool isPathFound() const;
    visualization_msgs::msg::MarkerArray getVisualizationMarkers() const;
    double getPathLength() const;

private:
    struct DijkstraCell
    {
        int row;
        int col;

        bool operator==(const DijkstraCell rhs) const
        {
            return row == rhs.row && col == rhs.col;
        }
    };

    struct DijkstraEntry
    {
        double cost;
        DijkstraCell cell;

        bool operator>(const DijkstraEntry &rhs) const
        {
            return cost > rhs.cost;
        }
    };

    std::size_t cellIndex(const DijkstraCell &cell) const;
    DijkstraCell worldToGrid(Point point) const;
    Point gridToWorld(const DijkstraCell &cell) const;
    bool inBounds(const DijkstraCell &cell) const;
    bool isOccupied(const DijkstraCell &cell) const;
    void reconstructPath();

    int map_width_ = 0;
    int map_height_ = 0;
    double min_x_ = 0.0;
    double min_y_ = 0.0;
    double resolution_ = 0.1;
    bool finished_ = false;
    bool path_found_ = false;
    DijkstraCell start_cell_ = {0, 0};
    DijkstraCell goal_cell_ = {0, 0};
    nav_msgs::msg::OccupancyGrid::SharedPtr map_;
    rclcpp::Clock::SharedPtr clock_;
    std::priority_queue<DijkstraEntry, std::vector<DijkstraEntry>,
                        std::greater<DijkstraEntry>> open_pq_;
    std::vector<bool> open_set_;
    std::vector<bool> closed_set_;
    std::vector<DijkstraCell> came_from_;
    std::vector<double> costs_;
    std::vector<Point> final_path_;
};
