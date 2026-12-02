#include "rosetch_rviz/route_model.hpp"
#include <cmath>
namespace rosetch_rviz {
bool RouteModel::begin(const Point &p) {
  if (!canDraw()) return false;
  drawing = {p}; execution.state = RouteState::Drawing; error.clear(); emit drawingChanged(); emit changed(); return true;
}
void RouteModel::sample(const Point &p) {
  if (stopping() || execution.state != RouteState::Drawing) return;
  if (!ready) { invalidate("Navigation readiness lost during drawing"); return; }
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) { invalidate("Invalid pointer projection"); return; }
  if (std::hypot(p.x - drawing.back().x, p.y - drawing.back().y) >= RouteProcessor::sample_distance) { drawing.push_back(p); emit drawingChanged(); }
}
void RouteModel::release(const Point &p, const nav_msgs::msg::OccupancyGrid &map) {
  if (stopping() || execution.state != RouteState::Drawing) return;
  if (!ready) { invalidate("Navigation readiness lost during drawing"); return; }
  drawing.push_back(p); emit drawingChanged();
  revalidate(map);
}
void RouteModel::invalidate(const QString &reason) {
  if (execution.state != RouteState::Drawing && execution.state != RouteState::Finalized) return;
  execution.state = RouteState::Invalid; finalized.clear(); error = reason; emit changed();
}
bool RouteModel::revalidate(const nav_msgs::msg::OccupancyGrid &map) {
  if (stopping()) return false;
  auto result = RouteProcessor::process(drawing, map);
  if (!result) { execution.state = RouteState::Invalid; finalized.clear(); error = QString::fromStdString(result.error); emit changed(); return false; }
  finalized = std::move(result.poses); execution.state = RouteState::Finalized; error.clear(); emit changed(); return true;
}
bool RouteModel::reset() {
  if (stopping() || !execution.canReset()) return false;
  drawing.clear(); finalized.clear(); submitted.clear(); error.clear(); execution = NavigationState{};
  emit drawingChanged(); emit changed(); return true;
}
}
