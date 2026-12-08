#include <chrono>
#include <cmath>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "sol_pc8_feleves/point.hpp"
#include "sol_pc8_feleves/rrt_planner.hpp"
#include "sol_pc8_feleves/astar_planner.hpp"
#include "sol_pc8_feleves/dijkstra_planner.hpp"

class BenchmarkNode : public rclcpp::Node
{
public:
  BenchmarkNode()
  : Node("benchmark_node"),
    rrt_(this->get_clock()),
    astar_(this->get_clock()),
    dijkstra_(this->get_clock())
  {
    this->declare_parameter<double>("start_x_", 1.0);
    this->declare_parameter<double>("start_y_", 1.0);
    start_x_ = this->get_parameter("start_x_").as_double();
    start_y_ = this->get_parameter("start_y_").as_double();

    rclcpp::QoS qos(1);
    qos.transient_local();
    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", qos,
        std::bind(&BenchmarkNode::mapCallback, this, std::placeholders::_1));

    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", 1,
        std::bind(&BenchmarkNode::goalCallback, this, std::placeholders::_1));

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/planner_markers", 1);

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&BenchmarkNode::timerCallback, this));

    RCLCPP_INFO(this->get_logger(), "Benchmark node started. Waiting for /map");
  }

private:
  bool isGoalFree() const
  {
    const auto &info = map_->info;
    if (!std::isfinite(goal_x_) || !std::isfinite(goal_y_) ||
        !std::isfinite(info.origin.position.x) ||
        !std::isfinite(info.origin.position.y) ||
        !std::isfinite(info.resolution) || info.resolution <= 0.0)
    {
      return false;
    }

    const double col = std::floor((goal_x_ - info.origin.position.x) / info.resolution);
    const double row = std::floor((goal_y_ - info.origin.position.y) / info.resolution);
    if (col < 0.0 || row < 0.0 ||
        col >= info.width || row >= info.height)
    {
      return false;
    }

    const size_t index = static_cast<size_t>(row) * info.width +
                         static_cast<size_t>(col);
    return index < map_->data.size() && map_->data[index] == 0;
  }

  void clearMarkers()
  {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker marker;
    marker.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(marker);
    marker_pub_->publish(markers);
  }

  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    clearMarkers();
    map_ = msg;
    planner_initialized_ = false;
    rrt_finished_ = false;
    astar_initialized_ = false;
    astar_finished_ = false;
    dijkstra_initialized_ = false;
    dijkstra_finished_ = false;
    rrt_compute_time_ = std::chrono::duration<double, std::milli>::zero();
    astar_compute_time_ = std::chrono::duration<double, std::milli>::zero();
    dijkstra_compute_time_ = std::chrono::duration<double, std::milli>::zero();
    current_phase_ = PlannerPhase::RRT;
    RCLCPP_INFO(this->get_logger(), "Map received!");
  }

  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    clearMarkers();
    goal_x_ = msg->pose.position.x;
    goal_y_ = msg->pose.position.y;
    has_goal_ = true;
    rrt_finished_ = false;
    planner_initialized_ = false;
    astar_initialized_ = false;
    astar_finished_ = false;
    dijkstra_initialized_ = false;
    dijkstra_finished_ = false;
    rrt_compute_time_ = std::chrono::duration<double, std::milli>::zero();
    astar_compute_time_ = std::chrono::duration<double, std::milli>::zero();
    dijkstra_compute_time_ = std::chrono::duration<double, std::milli>::zero();
    current_phase_ = PlannerPhase::RRT;

    RCLCPP_INFO(this->get_logger(), "Goal set to (%.2f, %.2f).", goal_x_, goal_y_);
  }

  void timerCallback()
  {
    if (!map_ || !has_goal_) {
      return;
    }

    if (current_phase_ == PlannerPhase::COMPLETE) {
      return;
    }

    if (current_phase_ == PlannerPhase::RRT)
    {
      if (!planner_initialized_)
      {
        if (!isGoalFree())
        {
          RCLCPP_WARN(
            this->get_logger(),
            "Goal (%.2f, %.2f) is outside the map or in an occupied/unknown cell; "
            "skipping planning.",
            goal_x_, goal_y_);
          current_phase_ = PlannerPhase::COMPLETE;
          return;
        }

        rrt_.setMap(map_);
        rrt_.initialize({start_x_, start_y_}, {goal_x_, goal_y_});
        planner_initialized_ = true;
      }

      const auto step_start = std::chrono::steady_clock::now();
      rrt_finished_ = !rrt_.planStep();
      rrt_compute_time_ += std::chrono::steady_clock::now() - step_start;
      marker_pub_->publish(rrt_.getVisualizationMarkers());

      if (rrt_finished_)
      {
        RCLCPP_INFO(this->get_logger(), "RRT finished (%s). ", rrt_.isPathFound() ? "path found" : "no path found");
        RCLCPP_INFO(this->get_logger(), "RRT compute time: %.3f ms.", rrt_compute_time_.count());
        RCLCPP_INFO(this->get_logger(), "RRT Path length : %f.\n", rrt_.getPathLength());
        RCLCPP_INFO(this->get_logger(), "Starting A*.");
        current_phase_ = PlannerPhase::ASTAR;
        astar_initialized_ = false;
        astar_finished_ = false;
      }
      return;
    }

    if (current_phase_ == PlannerPhase::ASTAR)
    {
      if (!astar_initialized_)
      {
        astar_.setMap(map_);
        astar_.initialize({start_x_, start_y_}, {goal_x_, goal_y_});
        astar_initialized_ = true;
      }

      if (!astar_finished_)
      {
        const auto step_start = std::chrono::steady_clock::now();
        bool still_searching = astar_.planStep();
        astar_compute_time_ += std::chrono::steady_clock::now() - step_start;
        marker_pub_->publish(astar_.getVisualizationMarkers());

        if (!still_searching)
        {
          astar_finished_ = true;
          dijkstra_initialized_ = false;
          dijkstra_finished_ = false;
          current_phase_ = PlannerPhase::DIJKSTRA;
          RCLCPP_INFO(this->get_logger(), "A* finished (%s).", astar_.isPathFound() ? "path found" : "no path found");
          RCLCPP_INFO(this->get_logger(), "A* compute time: %.3f ms.", astar_compute_time_.count());
          RCLCPP_INFO(this->get_logger(), "A* path length: %f.\n", astar_.getPathLength());
          RCLCPP_INFO(this->get_logger(), "Starting Dijkstra.");
        }
      }
      return;
    }

    if (current_phase_ == PlannerPhase::DIJKSTRA)
    {
      if (!dijkstra_initialized_)
      {
        dijkstra_.setMap(map_);
        dijkstra_.initialize({start_x_, start_y_}, {goal_x_, goal_y_});
        dijkstra_initialized_ = true;
      }

      if (!dijkstra_finished_)
      {
        constexpr int steps_per_tick = 30;
        bool still_searching = true;
        for (int step = 0; step < steps_per_tick && still_searching; ++step)
        {
          const auto step_start = std::chrono::steady_clock::now();
          still_searching = dijkstra_.planStep();
          dijkstra_compute_time_ += std::chrono::steady_clock::now() - step_start;
        }

        marker_pub_->publish(dijkstra_.getVisualizationMarkers());

        if (!still_searching)
        {
          dijkstra_finished_ = true;
          current_phase_ = PlannerPhase::COMPLETE;
          RCLCPP_INFO(this->get_logger(), "Dijkstra finished (%s).", dijkstra_.isPathFound() ? "path found" : "no path found");
          RCLCPP_INFO(this->get_logger(), "Dijkstra compute time: %.3f ms.", dijkstra_compute_time_.count());
          RCLCPP_INFO(this->get_logger(), "Dijkstra path length: %f.\n", dijkstra_.getPathLength());
        }
      }
    }
  }

  double start_x_ = 1.0;
  double start_y_ = 1.0;
  double goal_x_ = 0.0;
  double goal_y_ = 0.0;
  bool has_goal_ = false;
  bool rrt_finished_ = false;
  bool planner_initialized_ = false;
  bool astar_initialized_ = false;
  bool astar_finished_ = false;
  bool dijkstra_initialized_ = false;
  bool dijkstra_finished_ = false;
  std::chrono::duration<double, std::milli> rrt_compute_time_{0};
  std::chrono::duration<double, std::milli> astar_compute_time_{0};
  std::chrono::duration<double, std::milli> dijkstra_compute_time_{0};

  enum class PlannerPhase
  {
    RRT,
    ASTAR,
    DIJKSTRA,
    COMPLETE
  };
  PlannerPhase current_phase_ = PlannerPhase::RRT;

  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  RRTPlanner rrt_;
  AStarPlanner astar_;
  DijkstraPlanner dijkstra_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BenchmarkNode>());
  rclcpp::shutdown();
  return 0;
}
