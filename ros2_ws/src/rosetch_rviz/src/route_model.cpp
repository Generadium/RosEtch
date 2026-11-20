#include "rosetch_rviz/route_model.hpp"
#include <cmath>

namespace rosetch_rviz {
bool RouteModel::unresolved() const {
  return state == State::Submitting || state == State::Active ||
         state == State::Canceling || state == State::CancelRejected ||
         state == State::Unknown;
}
bool RouteModel::canDraw() const { return ready && state == State::Empty; }
bool RouteModel::canStart() const {
  return ready && state == State::Finalized && waypoints.size() >= 2;
}
bool RouteModel::canStop() const {
  return state == State::Submitting || state == State::Active ||
         state == State::CancelRejected ||
         (state == State::Unknown && server_available && has_handle);
}
bool RouteModel::canReset() const {
  return !unresolved() && state != State::Empty && state != State::Drawing;
}
bool RouteModel::beginDrawing(const geometry_msgs::msg::Point &point) {
  if (!canDraw())
    return false;
  drawing = {point};
  projection_failed = false;
  state = State::Drawing;
  message = "Drawing route…";
  return true;
}
void RouteModel::appendPoint(const geometry_msgs::msg::Point &point,
                             bool final) {
  if (state != State::Drawing)
    return;
  if (drawing.empty() || final ||
      std::hypot(point.x - drawing.back().x, point.y - drawing.back().y) >=
          RouteProcessor::sample_distance)
    drawing.push_back(point);
}
void RouteModel::finishDrawing(const nav_msgs::msg::OccupancyGrid &map) {
  if (state != State::Drawing)
    return;
  auto result = RouteProcessor::process(drawing, map, projection_failed);
  waypoints = std::move(result.poses);
  state = result.error.empty() ? State::Finalized : State::Invalid;
  message = result.error.empty() ? "Route ready. Press Start." : result.error;
}
bool RouteModel::submit(Clock::time_point now) {
  if (!canStart())
    return false;
  submitted = waypoints;
  state = State::Submitting;
  has_handle = cancel_requested = false;
  deadline_ = now + std::chrono::seconds(10);
  message = "Goal submission pending…";
  return true;
}
bool RouteModel::stop(Clock::time_point now) {
  if (!canStop())
    return false;
  cancel_requested = true;
  if (!has_handle) {
    message = "Stop requested; waiting for goal acceptance…";
    return false;
  }
  state = State::Canceling;
  deadline_ = now + std::chrono::seconds(10);
  message = "Cancellation in progress…";
  return true;
}
bool RouteModel::accepted(bool accept, Clock::time_point now) {
  if (!unresolved())
    return false;
  if (!accept) {
    terminal(State::Rejected);
    return false;
  }
  has_handle = true;
  if (state == State::Submitting && now >= deadline_)
    cancel_requested = true;
  state = State::Active;
  message = "Navigating…";
  return cancel_requested && stop(now);
}
void RouteModel::cancelResponse(bool accept) {
  if (!unresolved())
    return;
  if (!accept) {
    state = State::CancelRejected;
    message = "Cancellation rejected. Stop may be retried.";
  }
  // Acknowledgement is NOT a terminal CANCELED result.
}
void RouteModel::terminal(State outcome) {
  if (!unresolved())
    return;
  state = outcome;
  switch (outcome) {
  case State::Succeeded:
    message = "Route completed! Reset to start again.";
    break;
  case State::Canceled:
    message = "Route stopped. Reset to draw again.";
    break;
  case State::Rejected:
    message = "Goal rejected. Reset to draw again.";
    break;
  case State::Aborted:
    message = "Navigation aborted. Reset to draw again.";
    break;
  default:
    state = State::Unknown;
    message = "Execution unknown";
    break;
  }
}
void RouteModel::connectionLost() {
  if (!unresolved())
    return;
  if (state == State::Submitting)
    cancel_requested = true;
  state = State::Unknown;
  message = "Execution unknown. Reconnecting to the retained goal…";
}
void RouteModel::tick(Clock::time_point now) {
  if ((state == State::Submitting || state == State::Canceling) &&
      now >= deadline_) {
    cancel_requested = true;
    state = State::Unknown;
    message = "Execution unknown. Start and Reset remain disabled.";
  }
}
bool RouteModel::reset() {
  if (!canReset())
    return false;
  drawing.clear();
  waypoints.clear();
  submitted.clear();
  goal_id.clear();
  has_handle = cancel_requested = projection_failed = false;
  state = State::Empty;
  message.clear();
  return true;
}
} // namespace rosetch_rviz
