#pragma once
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <string>
#include <vector>
namespace rosetch_rviz {
using Point = geometry_msgs::msg::Point;
using Poses = std::vector<geometry_msgs::msg::PoseStamped>;
struct ProcessedRoute { Poses poses; std::string error; explicit operator bool() const { return error.empty(); } };
class RouteProcessor {
public:
  static constexpr double sample_distance = 0.05, simplify_tolerance = 0.10, waypoint_distance = 0.50;
  static bool validMap(const nav_msgs::msg::OccupancyGrid &map);
  static ProcessedRoute process(const std::vector<Point> &drawing, const nav_msgs::msg::OccupancyGrid &map, bool complete = true);
};
}
