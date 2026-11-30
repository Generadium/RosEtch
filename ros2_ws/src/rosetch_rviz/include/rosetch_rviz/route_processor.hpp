#pragma once
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <string>
#include <vector>

namespace rosetch_rviz {
using Point = geometry_msgs::msg::Point;
using Poses = std::vector<geometry_msgs::msg::PoseStamped>;
struct RouteResult {
  Poses poses;
  std::string error;
  explicit operator bool() const { return error.empty(); }
};
class RouteProcessor {
public:
  static constexpr double sample_step = 0.05;
  static constexpr double simplify_error = 0.10;
  static constexpr double subdivision_length = 0.50;
  static constexpr double distinct_distance = 1e-9;
  static bool validGrid(const nav_msgs::msg::OccupancyGrid &grid);
  static RouteResult generate(const std::vector<Point> &stroke,
                              const nav_msgs::msg::OccupancyGrid &grid,
                              bool interrupted = false);
};
}
