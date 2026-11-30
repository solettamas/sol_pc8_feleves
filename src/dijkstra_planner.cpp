#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std;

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

class DijkstraPlanner
{
public:
    DijkstraPlanner(rclcpp::Clock::SharedPtr clock) : clock_(clock) {}

    bool planStep()
    {
        if (finished_)
        {
            return false;
        }

        if (open_pq_.empty())
        {
            finished_ = true;
            return false;
        }

        // A legkisebb eddigi költségű cella kivétele.
        DijkstraEntry current = open_pq_.top();
        open_pq_.pop();

        const size_t current_index = cellIndex(current.cell);
        if (closed_set_[current_index])
        {
            return true;
        }

        open_set_[current_index] = false;
        closed_set_[current_index] = true;

        // Cél ellenőrzése.
        if (current.cell == goal_cell_)
        {
            finished_ = true;
            path_found_ = true;
            reconstructPath();
            return false;
        }

        // A 8 szomszédos cella vizsgálata.
        static constexpr int dx[] = {-1, -1, -1, 0, 0, 1, 1, 1};
        static constexpr int dy[] = {-1, 0, 1, -1, 1, -1, 0, 1};

        for (int i = 0; i < 8; ++i)
        {
            DijkstraCell neighbour{current.cell.row + dx[i], current.cell.col + dy[i]};

            if (!inBounds(neighbour) || isOccupied(neighbour))
            {
                continue;
            }

            const size_t neighbour_index = cellIndex(neighbour);
            if (closed_set_[neighbour_index])
            {
                continue;
            }

            // Átlós lépés költsége: sqrt(2), egyenes lépésé: 1.
            const double move_cost =
                (dx[i] != 0 && dy[i] != 0) ? sqrt(2.0) : 1.0;
            const double tentative_cost = costs_[current_index] + move_cost;

            if (tentative_cost < costs_[neighbour_index])
            {
                costs_[neighbour_index] = tentative_cost;
                came_from_[neighbour_index] = current.cell;
                open_pq_.push({tentative_cost, neighbour});
                open_set_[neighbour_index] = true;
            }
        }

        return true;
    }

    void setMap(nav_msgs::msg::OccupancyGrid::SharedPtr map)
    {
        map_ = map;
        map_width_ = static_cast<int>(map_->info.width);
        map_height_ = static_cast<int>(map_->info.height);
        resolution_ = map_->info.resolution;
        min_x_ = map_->info.origin.position.x;
        min_y_ = map_->info.origin.position.y;
    }

    void initialize(Point start, Point goal)
    {
        start_cell_ = worldToGrid(start);
        goal_cell_ = worldToGrid(goal);

        open_pq_ = {};
        const size_t cell_count =
            static_cast<size_t>(map_width_) * static_cast<size_t>(map_height_);
        open_set_.assign(cell_count, false);
        closed_set_.assign(cell_count, false);
        came_from_.assign(cell_count, DijkstraCell{-1, -1});
        costs_.assign(cell_count, numeric_limits<double>::infinity());
        final_path_.clear();
        finished_ = false;
        path_found_ = false;

        // Érvénytelen kezdő- vagy célcellával nem indítható keresés.
        if (!inBounds(start_cell_) || !inBounds(goal_cell_))
        {
            finished_ = true;
            return;
        }

        const size_t start_index = cellIndex(start_cell_);
        costs_[start_index] = 0.0;
        open_set_[start_index] = true;
        open_pq_.push({0.0, start_cell_});
    }

    bool isPathFound() const
    {
        return path_found_;
    }

    visualization_msgs::msg::MarkerArray getVisualizationMarkers() const
    {
        visualization_msgs::msg::MarkerArray markers;

        {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "map";
            marker.header.stamp = clock_->now();
            marker.ns = "dijkstra_search";
            marker.id = 0;
            marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.scale.x = resolution_;
            marker.scale.y = resolution_;
            marker.scale.z = 0.02;
            marker.color.r = 1.0f;
            marker.color.g = 0.55f;
            marker.color.b = 0.0f;
            marker.color.a = 0.6f;
            marker.pose.orientation.w = 1.0;

            for (int row = 0; row < map_height_; ++row)
            {
                for (int col = 0; col < map_width_; ++col)
                {
                    if (!closed_set_[cellIndex({row, col})])
                    {
                        continue;
                    }

                    geometry_msgs::msg::Point point;
                    Point world = gridToWorld({row, col});
                    point.x = world.x;
                    point.y = world.y;
                    point.z = 0.01;
                    marker.points.push_back(point);
                }
            }
            markers.markers.push_back(marker);
        }

        {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "map";
            marker.header.stamp = clock_->now();
            marker.ns = "dijkstra_search";
            marker.id = 1;
            marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.scale.x = resolution_;
            marker.scale.y = resolution_;
            marker.scale.z = 0.02;
            marker.color.r = 0.1f;
            marker.color.g = 0.4f;
            marker.color.b = 1.0f;
            marker.color.a = 0.7f;
            marker.pose.orientation.w = 1.0;

            for (int row = 0; row < map_height_; ++row)
            {
                for (int col = 0; col < map_width_; ++col)
                {
                    if (!open_set_[cellIndex({row, col})])
                    {
                        continue;
                    }

                    geometry_msgs::msg::Point point;
                    Point world = gridToWorld({row, col});
                    point.x = world.x;
                    point.y = world.y;
                    point.z = 0.01;
                    marker.points.push_back(point);
                }
            }
            markers.markers.push_back(marker);
        }

        if (!final_path_.empty())
        {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "map";
            marker.header.stamp = clock_->now();
            marker.ns = "dijkstra_path";
            marker.id = 0;
            marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.scale.x = 0.08;
            marker.color.r = 0.2f;
            marker.color.g = 0.5f;
            marker.color.b = 1.0f;
            marker.color.a = 1.0f;
            marker.pose.orientation.w = 1.0;

            for (const auto &waypoint : final_path_)
            {
                geometry_msgs::msg::Point point;
                point.x = waypoint.x;
                point.y = waypoint.y;
                point.z = 0.05;
                marker.points.push_back(point);
            }
            markers.markers.push_back(marker);
        }

        return markers;
    }

    double getPathLength() const
    {

        double length = 0.0;
        for (size_t i = 1; i < final_path_.size(); ++i)
        {
            const Point &p1 = final_path_[i - 1];
            const Point &p2 = final_path_[i];
            length += hypot(p2.x - p1.x, p2.y - p1.y);
        }
        return length;
    }

private:
    size_t cellIndex(const DijkstraCell &cell) const
    {
        return static_cast<size_t>(cell.row) *
                   static_cast<size_t>(map_width_) +
               static_cast<size_t>(cell.col);
    }

    DijkstraCell worldToGrid(Point point) const
    {
        const int col = static_cast<int>(floor((point.x - min_x_) / resolution_));
        const int row = static_cast<int>(floor((point.y - min_y_) / resolution_));
        return {row, col};
    }

    Point gridToWorld(const DijkstraCell &cell) const
    {
        const double x = min_x_ + (cell.col + 0.5) * resolution_;
        const double y = min_y_ + (cell.row + 0.5) * resolution_;
        return {x, y};
    }

    bool inBounds(const DijkstraCell &cell) const
    {
        return cell.row >= 0 && cell.row < map_height_ &&
               cell.col >= 0 && cell.col < map_width_;
    }

    bool isOccupied(const DijkstraCell &cell) const
    {
        return map_->data[cellIndex(cell)] != 0;
    }

    void reconstructPath()
    {
        final_path_.clear();
        DijkstraCell current = goal_cell_;
        while (!(current == start_cell_))
        {
            final_path_.push_back(gridToWorld(current));
            current = came_from_[cellIndex(current)];
        }
        final_path_.push_back(gridToWorld(start_cell_));
        reverse(final_path_.begin(), final_path_.end());
    }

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
    priority_queue<DijkstraEntry, vector<DijkstraEntry>,
                   greater<DijkstraEntry>> open_pq_;
    vector<bool> open_set_;
    vector<bool> closed_set_;
    vector<DijkstraCell> came_from_;
    vector<double> costs_;
    vector<Point> final_path_;
};
