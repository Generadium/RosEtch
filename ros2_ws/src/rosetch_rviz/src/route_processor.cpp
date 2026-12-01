#include "rosetch_rviz/route_processor.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>
namespace rosetch_rviz {
namespace {
constexpr double epsilon = 1e-9;
bool finite(const Point &p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
double distance(const Point &a, const Point &b) { return std::hypot(a.x - b.x, a.y - b.y); }
struct Grid {
  const nav_msgs::msg::OccupancyGrid &map;
  double cosine, sine;
  explicit Grid(const nav_msgs::msg::OccupancyGrid &m) : map(m) {
    const auto &q = m.info.origin.orientation;
    const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    cosine = std::cos(yaw); sine = std::sin(yaw);
  }
  Point local(const Point &p) const {
    Point out;
    const double x = p.x - map.info.origin.position.x, y = p.y - map.info.origin.position.y;
    out.x = (cosine * x + sine * y) / map.info.resolution;
    out.y = (-sine * x + cosine * y) / map.info.resolution;
    return out;
  }
  bool inside(const Point &p) const { return p.x >= 0 && p.y >= 0 && p.x < map.info.width && p.y < map.info.height; }
  int cell(const Point &p) const {
    if (!inside(p)) return -1;
    return map.data[static_cast<std::size_t>(std::floor(p.y)) * map.info.width + static_cast<std::size_t>(std::floor(p.x))];
  }
  bool charted(const Point &p) const {
    if (!inside(p)) return false;
    // At a boundary, use neighbors of the SAME rounded boundary, including corners.
    auto adjacent = [](double value, int size) {
      std::vector<int> result{static_cast<int>(std::floor(value))};
      const double rounded = std::round(value);
      if (std::abs(value - rounded) <= 1e-10 && rounded > 0 && rounded < size) {
        result = {static_cast<int>(rounded) - 1, static_cast<int>(rounded)};
      }
      return result;
    };
    for (int x : adjacent(p.x, map.info.width)) for (int y : adjacent(p.y, map.info.height)) {
      const auto value = map.data[static_cast<std::size_t>(y) * map.info.width + x];
      if (value != 0 && value != 100) return false;
    }
    return true;
  }
  bool segment(const Point &a, const Point &b) const {
    const auto p = local(a), q = local(b);
    if (!charted(p) || !charted(q)) return false;
    std::vector<double> cuts{0, 1};
    auto addCuts = [&cuts](double start, double end) {
      if (start == end) return;
      for (double grid = std::floor(std::min(start, end)) + 1; grid < std::max(start, end); grid += 1) {
        cuts.push_back((grid - start) / (end - start));
      }
    };
    addCuts(p.x, q.x); addCuts(p.y, q.y);
    std::sort(cuts.begin(), cuts.end());
    auto check = [&](double t) { Point v; v.x = p.x + t * (q.x - p.x); v.y = p.y + t * (q.y - p.y); return charted(v); };
    for (std::size_t i = 1; i < cuts.size(); ++i) if (!check(cuts[i]) || !check((cuts[i - 1] + cuts[i]) / 2)) return false;
    return true;
  }
  bool line(const std::vector<Point> &points) const {
    for (const auto &point : points) if (!finite(point) || !charted(local(point))) return false;
    for (std::size_t i = 1; i < points.size(); ++i) if (!segment(points[i - 1], points[i])) return false;
    return true;
  }
};
double segmentDistance(const Point &p, const Point &a, const Point &b) {
  const double dx = b.x - a.x, dy = b.y - a.y, squared = dx * dx + dy * dy;
  const double t = squared == 0 ? 0 : std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / squared, 0.0, 1.0);
  return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}
std::vector<Point> simplify(const std::vector<Point> &points) {
  std::vector<bool> keep(points.size(), false);
  keep.front() = keep.back() = true;
  std::vector<std::pair<std::size_t, std::size_t>> stack{{0, points.size() - 1}};
  while (!stack.empty()) {
    const auto [first, last] = stack.back(); stack.pop_back();
    double best = RouteProcessor::simplify_tolerance;
    std::size_t index = first;
    for (std::size_t i = first + 1; i < last; ++i) {
      const double d = segmentDistance(points[i], points[first], points[last]);
      if (d > best) { best = d; index = i; }
    }
    if (index != first) { keep[index] = true; stack.push_back({index, last}); stack.push_back({first, index}); }
  }
  std::vector<Point> result;
  for (std::size_t i = 0; i < points.size(); ++i) if (keep[i]) result.push_back(points[i]);
  return result;
}
}
bool RouteProcessor::validMap(const nav_msgs::msg::OccupancyGrid &m) {
  const auto &q = m.info.origin.orientation;
  const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  return m.info.width > 0 && m.info.height > 0 && std::isfinite(m.info.resolution) && m.info.resolution > 0 &&
    static_cast<std::uint64_t>(m.info.width) * m.info.height == m.data.size() && finite(m.info.origin.position) &&
    std::isfinite(norm) && std::abs(norm - 1) <= 0.001;
}
ProcessedRoute RouteProcessor::process(const std::vector<Point> &drawing, const nav_msgs::msg::OccupancyGrid &map, bool complete) {
  auto fail = [](const std::string &error) { return ProcessedRoute{{}, error}; };
  if (!complete) return fail("Drawing interrupted; Reset to draw again");
  if (!validMap(map)) return fail("Invalid occupancy grid");
  if (drawing.size() < 2) return fail("Draw at least two distinct points");
  Grid grid(map);
  if (!grid.line(drawing)) return fail("Drawing crosses unknown cells or map bounds");
  if (grid.cell(grid.local(drawing.front())) != 0 || grid.cell(grid.local(drawing.back())) != 0) return fail("Route endpoints must be free");
  const auto reduced = simplify(drawing);
  std::vector<Point> candidates{reduced.front()};
  for (std::size_t i = 1; i < reduced.size(); ++i) {
    const auto &a = reduced[i - 1], &b = reduced[i];
    const double length = distance(a, b);
    if (length < epsilon) continue;
    const auto n = static_cast<std::size_t>(std::ceil(length / waypoint_distance));
    for (std::size_t j = 1; j <= n; ++j) {
      const double t = static_cast<double>(j) / n;
      Point p; p.x = a.x + t * (b.x - a.x); p.y = a.y + t * (b.y - a.y); p.z = a.z + t * (b.z - a.z);
      candidates.push_back(j == n ? b : p);
    }
  }
  std::vector<Point> waypoints;
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    if (i > 0 && i + 1 < candidates.size() && grid.cell(grid.local(candidates[i])) != 0) continue;
    if (waypoints.empty() || distance(waypoints.back(), candidates[i]) >= epsilon) waypoints.push_back(candidates[i]);
  }
  if (waypoints.size() < 2) return fail("Draw at least two distinct points");
  if (!grid.line(waypoints)) return fail("Processed route crosses unknown cells or map bounds");
  ProcessedRoute result;
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    const auto &a = i + 1 < waypoints.size() ? waypoints[i] : waypoints[i - 1];
    const auto &b = i + 1 < waypoints.size() ? waypoints[i + 1] : waypoints[i];
    const double yaw = std::atan2(b.y - a.y, b.x - a.x);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = map.header.frame_id;
    pose.pose.position = waypoints[i];
    pose.pose.orientation.z = std::sin(yaw / 2); pose.pose.orientation.w = std::cos(yaw / 2);
    result.poses.push_back(pose);
  }
  return result;
}
}
