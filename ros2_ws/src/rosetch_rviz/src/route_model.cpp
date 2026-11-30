#include "rosetch_rviz/route_model.hpp"
#include <cmath>

namespace rosetch_rviz {
bool RouteModel::unresolved() const {
  switch (state_) {
    case RouteState::Pending: case RouteState::Active: case RouteState::Canceling:
    case RouteState::CancelRejected: case RouteState::Unknown: return true;
    default: return false;
  }
}
bool RouteModel::canReset() const {
  return !unresolved() && state_!=RouteState::Empty && state_!=RouteState::Drawing;
}
bool RouteModel::begin(const Point &point, bool ready) {
  if (!ready || state_!=RouteState::Empty) return false;
  drawing_.assign(1,point); broken_=false;
  state_=RouteState::Drawing; message_="Drawing route";
  return true;
}
void RouteModel::sample(const Point &point, bool release) {
  if (state_!=RouteState::Drawing) return;
  if (release || drawing_.empty() ||
      std::hypot(point.x-drawing_.back().x,point.y-drawing_.back().y)>=RouteProcessor::sample_step)
    drawing_.push_back(point);
}
void RouteModel::interrupt() {
  if (state_!=RouteState::Drawing) return;
  broken_=true; poses_.clear(); state_=RouteState::Invalid;
  message_="Drawing interrupted or pointer projection failed. Reset to redraw.";
}
void RouteModel::finish(const nav_msgs::msg::OccupancyGrid &grid) {
  if (state_!=RouteState::Drawing && state_!=RouteState::Finalized) return;
  auto processed=RouteProcessor::generate(drawing_,grid,broken_);
  poses_=std::move(processed.poses);
  state_=processed?RouteState::Finalized:RouteState::Invalid;
  message_=processed?"Route finalized. Press Start.":processed.error;
}
bool RouteModel::prepare(const nav_msgs::msg::OccupancyGrid &grid, bool ready, Instant now) {
  if (!ready || state_!=RouteState::Finalized) return false;
  finish(grid);
  if (state_!=RouteState::Finalized || poses_.size()<2) return false;
  submitted_=poses_; goal_id_.clear(); stop_requested_=false;
  state_=RouteState::Pending; expires_=now+std::chrono::seconds(10);
  message_="Submitting route; waiting for goal acceptance";
  return true;
}
bool RouteModel::requestStop(bool server, Instant now) {
  if (state_==RouteState::Pending) {
    stop_requested_=true; message_="Stop requested; waiting for goal acceptance"; return false;
  }
  if (state_!=RouteState::Active && state_!=RouteState::CancelRejected &&
      !(state_==RouteState::Unknown && server && !goal_id_.empty())) return false;
  if (goal_id_.empty()) return false;
  stop_requested_=true; state_=RouteState::Canceling;
  expires_=now+std::chrono::seconds(10); message_="Cancellation requested; waiting for a terminal result";
  return true;
}
bool RouteModel::accept(std::string id, Instant now) {
  if (!unresolved()) return false;
  if (id.empty()) { resolve(RouteState::Rejected); return false; }
  if (state_==RouteState::Pending && now>=expires_) stop_requested_=true;
  goal_id_=std::move(id); state_=RouteState::Active; message_="Navigating";
  return stop_requested_ && requestStop(true,now);
}
void RouteModel::cancelReply(bool accepted) {
  if (!unresolved() || accepted) return;
  state_=RouteState::CancelRejected; message_="Cancellation rejected. Press Stop to retry.";
}
void RouteModel::resolve(RouteState outcome) {
  if (!unresolved()) return;
  switch (outcome) {
    case RouteState::Canceled: message_="Route canceled. Reset to draw another route."; break;
    case RouteState::Succeeded: message_="Route completed! Reset to start again"; break;
    case RouteState::Rejected: message_="Goal rejected. Reset to redraw."; break;
    case RouteState::Aborted: message_="Navigation aborted. Reset to redraw."; break;
    default: loseCommunication(); return;
  }
  state_=outcome;
}
void RouteModel::loseCommunication() {
  if (!unresolved()) return;
  if (state_==RouteState::Pending) stop_requested_=true;
  state_=RouteState::Unknown;
  message_="Execution unknown. Start and Reset are unavailable until execution is resolved.";
}
void RouteModel::expire(Instant now) {
  if ((state_==RouteState::Pending || state_==RouteState::Canceling) && now>=expires_) {
    stop_requested_=true; loseCommunication();
  }
}
void RouteModel::reportUnknownGoal() {
  if (!unresolved()) return;
  state_=RouteState::Unknown;
  message_="Execution unknown: the server no longer knows this goal. Terminate and reload RosEtch and robot navigation.";
}
void RouteModel::feedback(size_t remaining) {
  if (state_==RouteState::Active) message_="Navigating: "+std::to_string(remaining)+" waypoints remaining";
}
bool RouteModel::reset() {
  if (!canReset()) return false;
  state_=RouteState::Empty; drawing_.clear(); poses_.clear(); submitted_.clear();
  goal_id_.clear(); message_.clear(); broken_=stop_requested_=false;
  return true;
}
}
