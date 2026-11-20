#pragma once

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <string>
#include <vector>

namespace rosetch_rviz {

struct ProcessedRoute {
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  std::string error;
  explicit operator bool() const { return error.empty() && poses.size() >= 2; }
};

class RouteProcessor {
public:
  static constexpr double sample_distance = 0.05;
  static constexpr double simplify_tolerance = 0.10;
  static constexpr double waypoint_spacing = 0.50;

  static ProcessedRoute
  process(const std::vector<geometry_msgs::msg::Point> &drawing,
          const nav_msgs::msg::OccupancyGrid &map,
          bool projection_failed = false);
  static bool validMap(const nav_msgs::msg::OccupancyGrid &map);
};

} // namespace rosetch_rviz
