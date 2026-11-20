#include "rosetch_rviz/route_processor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace rosetch_rviz {
namespace {
using Point = geometry_msgs::msg::Point;
constexpr double eps = 1e-9;
double distance(const Point &a, const Point &b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}
bool finite(const Point &p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

// Work in grid coordinates, including the map origin's rotation and
// translation.
class Grid {
public:
  explicit Grid(const nav_msgs::msg::OccupancyGrid &map) : map_(map) {
    const auto &q = map.info.origin.orientation;
    const double yaw = std::atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z);
    c_ = std::cos(yaw);
    s_ = std::sin(yaw);
  }
  Point local(const Point &p) const {
    Point v;
    const double x = p.x - map_.info.origin.position.x;
    const double y = p.y - map_.info.origin.position.y;
    v.x = (c_ * x + s_ * y) / map_.info.resolution;
    v.y = (-s_ * x + c_ * y) / map_.info.resolution;
    return v;
  }
  bool inside(const Point &p) const {
    return finite(p) && p.x >= 0 && p.y >= 0 && p.x < map_.info.width &&
           p.y < map_.info.height;
  }
  bool known(int x, int y) const {
    if (x < 0 || y < 0 || x >= static_cast<int>(map_.info.width) ||
        y >= static_cast<int>(map_.info.height))
      return false;
    const auto v = map_.data[static_cast<size_t>(y) * map_.info.width + x];
    return v == 0 || v == 100;
  }
  bool free(const Point &p) const {
    const auto v = local(p);
    return inside(v) && map_.data[static_cast<size_t>(v.y) * map_.info.width +
                                  static_cast<size_t>(v.x)] == 0;
  }
  bool segment(const Point &a, const Point &b) const {
    if (!finite(a) || !finite(b))
      return false;
    const auto p = local(a), q = local(b);
    if (!inside(p) || !inside(q))
      return false;
    int x = static_cast<int>(std::floor(p.x)),
        y = static_cast<int>(std::floor(p.y));
    const int end_x = static_cast<int>(std::floor(q.x)),
              end_y = static_cast<int>(std::floor(q.y));
    const double dx = q.x - p.x, dy = q.y - p.y;
    const int sx = (dx > 0) - (dx < 0), sy = (dy > 0) - (dy < 0);
    const double inf = std::numeric_limits<double>::infinity();
    const double step_x = sx ? 1 / std::abs(dx) : inf;
    const double step_y = sy ? 1 / std::abs(dy) : inf;
    double tx = sx > 0   ? (x + 1 - p.x) * step_x
                : sx < 0 ? (p.x - x) * step_x
                         : inf;
    double ty = sy > 0   ? (y + 1 - p.y) * step_y
                : sy < 0 ? (p.y - y) * step_y
                         : inf;
    // Supercover: include both cells along a grid line, and all cells at a
    // corner.
    const bool vertical_boundary = !sx && std::abs(p.x - std::round(p.x)) < eps;
    const bool horizontal_boundary =
        !sy && std::abs(p.y - std::round(p.y)) < eps;
    auto visit = [&](int cx, int cy) {
      if (!known(cx, cy))
        return false;
      if (vertical_boundary && cx > 0 && !known(cx - 1, cy))
        return false;
      if (horizontal_boundary && cy > 0 && !known(cx, cy - 1))
        return false;
      if (vertical_boundary && horizontal_boundary && cx > 0 && cy > 0 &&
          !known(cx - 1, cy - 1))
        return false;
      return true;
    };
    // An endpoint exactly on an internal boundary touches its neighboring cells
    // too.
    auto endpoint = [&](const Point &v) {
      int cx = static_cast<int>(std::floor(v.x)),
          cy = static_cast<int>(std::floor(v.y));
      bool bx = std::abs(v.x - std::round(v.x)) < eps && cx > 0;
      bool by = std::abs(v.y - std::round(v.y)) < eps && cy > 0;
      return known(cx, cy) && (!bx || known(cx - 1, cy)) &&
             (!by || known(cx, cy - 1)) &&
             (!bx || !by || known(cx - 1, cy - 1));
    };
    if (!endpoint(p) || !endpoint(q))
      return false;
    while (true) {
      if (!visit(x, y))
        return false;
      if (x == end_x && y == end_y)
        return true;
      // Do not step beyond the endpoint's cell on either axis (boundary
      // endpoints).
      const double nx = x == end_x ? inf : tx;
      const double ny = y == end_y ? inf : ty;
      if (std::isfinite(nx) && std::isfinite(ny) && std::abs(nx - ny) < eps) {
        if (!visit(x + sx, y) || !visit(x, y + sy))
          return false;
        x += sx;
        y += sy;
        tx += step_x;
        ty += step_y;
      } else if (nx < ny) {
        x += sx;
        tx += step_x;
      } else {
        y += sy;
        ty += step_y;
      }
    }
  }

private:
  const nav_msgs::msg::OccupancyGrid &map_;
  double c_, s_;
};

double segmentDistance(const Point &p, const Point &a, const Point &b) {
  double dx = b.x - a.x, dy = b.y - a.y;
  double length2 = dx * dx + dy * dy;
  if (length2 < eps * eps)
    return distance(p, a);
  double t =
      std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / length2, 0.0, 1.0);
  return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}

std::vector<Point> simplify(const std::vector<Point> &points) {
  std::vector<bool> keep(points.size(), false);
  keep.front() = keep.back() = true;
  std::vector<std::pair<size_t, size_t>> pending{{0, points.size() - 1}};
  while (!pending.empty()) {
    auto [first, last] = pending.back();
    pending.pop_back();
    double farthest = RouteProcessor::simplify_tolerance;
    size_t index = first;
    for (size_t i = first + 1; i < last; ++i) {
      double d = segmentDistance(points[i], points[first], points[last]);
      if (d > farthest) {
        farthest = d;
        index = i;
      }
    }
    if (index != first) {
      keep[index] = true;
      pending.emplace_back(first, index);
      pending.emplace_back(index, last);
    }
  }
  std::vector<Point> result;
  for (size_t i = 0; i < points.size(); ++i)
    if (keep[i])
      result.push_back(points[i]);
  return result;
}
} // namespace

bool RouteProcessor::validMap(const nav_msgs::msg::OccupancyGrid &map) {
  const auto &i = map.info;
  const auto &q = i.origin.orientation;
  double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return !map.header.frame_id.empty() && i.width > 0 && i.height > 0 &&
         i.width <= static_cast<unsigned>(std::numeric_limits<int>::max()) &&
         i.height <= static_cast<unsigned>(std::numeric_limits<int>::max()) &&
         map.data.size() == static_cast<uint64_t>(i.width) * i.height &&
         std::isfinite(i.resolution) && i.resolution > 0 &&
         finite(i.origin.position) && std::isfinite(norm) &&
         std::abs(norm - 1) < 1e-5 && std::abs(q.x) < eps &&
         std::abs(q.y) < eps;
}

ProcessedRoute RouteProcessor::process(const std::vector<Point> &drawing,
                                       const nav_msgs::msg::OccupancyGrid &map,
                                       bool projection_failed) {
  auto fail = [](const char *error) { return ProcessedRoute{{}, error}; };
  if (projection_failed)
    return fail("Pointer projection failed. Reset and draw again.");
  if (!validMap(map))
    return fail("Invalid occupancy grid.");
  if (drawing.size() < 2)
    return fail("Draw at least two distinct points.");
  Grid grid(map);
  // Validate the ORIGINAL drawing before simplification can hide an invalid
  // section.
  for (size_t i = 1; i < drawing.size(); ++i)
    if (!grid.segment(drawing[i - 1], drawing[i]))
      return fail("Drawing crosses unknown or out-of-bounds cells.");
  if (!grid.free(drawing.front()) || !grid.free(drawing.back()))
    return fail("Route endpoints must be in free cells.");
  auto reduced = simplify(drawing);
  std::vector<Point> candidates{reduced.front()};
  for (size_t i = 1; i < reduced.size(); ++i) {
    double length = distance(reduced[i - 1], reduced[i]);
    if (length < eps)
      continue;
    size_t count = static_cast<size_t>(std::ceil(length / waypoint_spacing));
    for (size_t j = 1; j <= count; ++j) {
      double t = static_cast<double>(j) / count;
      Point p;
      p.x = reduced[i - 1].x + t * (reduced[i].x - reduced[i - 1].x);
      p.y = reduced[i - 1].y + t * (reduced[i].y - reduced[i - 1].y);
      p.z = reduced[i - 1].z + t * (reduced[i].z - reduced[i - 1].z);
      candidates.push_back(p);
    }
  }
  std::vector<Point> waypoints;
  for (size_t i = 0; i < candidates.size(); ++i) {
    if (i != 0 && i + 1 != candidates.size() && !grid.free(candidates[i]))
      continue;
    if (waypoints.empty() || distance(waypoints.back(), candidates[i]) >= eps)
      waypoints.push_back(candidates[i]);
  }
  if (waypoints.size() < 2)
    return fail("Fewer than two distinct waypoints remain.");
  for (size_t i = 1; i < waypoints.size(); ++i)
    if (!grid.segment(waypoints[i - 1], waypoints[i]))
      return fail("Processed route crosses unknown or out-of-bounds cells.");
  ProcessedRoute result;
  double yaw = 0;
  for (size_t i = 0; i < waypoints.size(); ++i) {
    if (i + 1 < waypoints.size())
      yaw = std::atan2(waypoints[i + 1].y - waypoints[i].y,
                       waypoints[i + 1].x - waypoints[i].x);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = map.header.frame_id;
    pose.pose.position = waypoints[i];
    pose.pose.orientation.z = std::sin(yaw / 2);
    pose.pose.orientation.w = std::cos(yaw / 2);
    result.poses.push_back(pose);
  }
  return result;
}
} // namespace rosetch_rviz
