#include "rosetch_rviz/navigation_state.hpp"
#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
namespace rosetch_rviz {
bool NavigationState::unresolved() const {
  return state == RouteState::Pending || state == RouteState::Active || state == RouteState::Canceling || state == RouteState::CancelRejected || state == RouteState::Unknown;
}
bool NavigationState::canReset() const { return state == RouteState::Invalid || state == RouteState::Finalized || (!unresolved() && state != RouteState::Empty && state != RouteState::Drawing); }
bool NavigationState::submit(SteadyTime now) {
  if (state != RouteState::Finalized) return false;
  state = RouteState::Pending; cancel_requested = false; response_pending_ = true;
  acceptance_deadline_ = now + std::chrono::seconds(10); cancel_deadline_ = {}; return true;
}
void NavigationState::accepted(bool ok) {
  if (!unresolved()) return;
  response_pending_ = false;
  if (!ok) { state = RouteState::Rejected; return; }
  if (state == RouteState::Pending) state = RouteState::Active;
}
bool NavigationState::stop(SteadyTime now, bool handle, bool server) {
  if (state == RouteState::Pending) { cancel_requested = true; if (cancel_deadline_ == SteadyTime{}) cancel_deadline_ = now + std::chrono::seconds(10); return false; }
  if (!(state == RouteState::Active || state == RouteState::CancelRejected || state == RouteState::Unknown) || !handle || (state == RouteState::Unknown && !server)) return false;
  const bool first_pending_stop = state == RouteState::Active && cancel_requested && cancel_deadline_ != SteadyTime{};
  state = RouteState::Canceling; cancel_requested = true;
  if (!first_pending_stop) cancel_deadline_ = now + std::chrono::seconds(10);
  return true;
}
void NavigationState::cancelReply(int code) {
  if (!unresolved()) return;
  using Response = action_msgs::srv::CancelGoal::Response;
  if (code == Response::ERROR_REJECTED) state = RouteState::CancelRejected;
  else if (code != Response::ERROR_NONE) state = RouteState::Unknown;
}
void NavigationState::terminal(int status) {
  if (!unresolved()) return;
  using S = action_msgs::msg::GoalStatus;
  if (status == S::STATUS_SUCCEEDED) state = RouteState::Succeeded;
  else if (status == S::STATUS_CANCELED) state = RouteState::Canceled;
  else if (status == S::STATUS_ABORTED) state = RouteState::Aborted;
  else state = RouteState::Unknown;
}
void NavigationState::tick(SteadyTime now) {
  if (state == RouteState::Pending && now >= acceptance_deadline_) state = RouteState::Unknown;
  if (unresolved() && cancel_deadline_ != SteadyTime{} && now >= cancel_deadline_) state = RouteState::Unknown;
}
bool NavigationState::awaitingHandleExpired(SteadyTime now) const {
  return state == RouteState::Unknown && response_pending_ && now >= acceptance_deadline_ + std::chrono::seconds(30);
}
std::string NavigationState::status(SteadyTime now) const {
  switch (state) {
    case RouteState::Empty: return "Ready to draw";
    case RouteState::Drawing: return "Drawing";
    case RouteState::Invalid: return "Invalid drawing; Reset to draw again";
    case RouteState::Finalized: return "Route ready; press Start";
    case RouteState::Pending: return "Submission pending";
    case RouteState::Active: return "Navigating";
    case RouteState::Canceling: return "Cancellation in progress";
    case RouteState::Canceled: return "Route canceled; Reset to draw again";
    case RouteState::Succeeded: return "Route completed! Reset to start again";
    case RouteState::Rejected: return "Goal rejected; Reset to draw again";
    case RouteState::Aborted: return "Navigation aborted; Reset to draw again";
    case RouteState::CancelRejected: return "Cancellation rejected; Stop to retry";
    case RouteState::Unknown:
      if (awaitingHandleExpired(now))
        return "Execution unknown: no goal handle received within the recovery deadline. Reboot the robot and restart RosEtch.";
      return "Execution unknown";
  }
  return "Execution unknown";
}
}
