#pragma once
#include "rosetch_rviz/route_processor.hpp"
#include <array>
#include <chrono>

namespace rosetch_rviz {
using SteadyClock=std::chrono::steady_clock;
using Instant=SteadyClock::time_point;
enum class RouteState { Empty, Drawing, Invalid, Finalized, Pending, Active,
  Canceling, CancelRejected, Unknown, Canceled, Succeeded, Rejected, Aborted };

// The runtime serializes all model access on the Qt thread. Terminal states
// retain both the drawing and the submitted snapshot until an eligible Reset.
class RouteModel {
public:
  RouteState state() const { return state_; }
  const std::vector<Point> &drawing() const { return drawing_; }
  const Poses &waypoints() const { return poses_; }
  const Poses &submitted() const { return submitted_; }
  const std::string &message() const { return message_; }
  const std::string &goalId() const { return goal_id_; }
  bool unresolved() const;
  bool canReset() const;
  bool begin(const Point &point, bool navigation_ready);
  void sample(const Point &point, bool release=false);
  void interrupt();
  void finish(const nav_msgs::msg::OccupancyGrid &grid);
  bool prepare(const nav_msgs::msg::OccupancyGrid &grid, bool navigation_ready, Instant now);
  bool requestStop(bool server_available, Instant now);
  bool accept(std::string id, Instant now);
  void cancelReply(bool accepted);
  void resolve(RouteState terminal);
  void loseCommunication();
  void expire(Instant now);
  void reportUnknownGoal();
  void feedback(size_t remaining);
  bool reset();
private:
  RouteState state_{RouteState::Empty};
  std::vector<Point> drawing_;
  Poses poses_,submitted_;
  std::string goal_id_,message_;
  bool broken_{false},stop_requested_{false};
  Instant expires_{};
};
}
