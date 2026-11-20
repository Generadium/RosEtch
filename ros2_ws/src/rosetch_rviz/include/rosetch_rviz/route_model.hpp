#pragma once

#include "rosetch_rviz/route_processor.hpp"
#include <chrono>

namespace rosetch_rviz {

// Owned by the shared runtime. All access is serialized on the Qt GUI thread.
class RouteModel {
public:
  using Clock = std::chrono::steady_clock;
  enum class State {
    Empty,
    Drawing,
    Invalid,
    Finalized,
    Submitting,
    Active,
    Canceling,
    Canceled,
    Succeeded,
    Rejected,
    Aborted,
    CancelRejected,
    Unknown
  };
  State state{State::Empty};
  bool ready{false};
  bool server_available{false};
  bool has_handle{false};
  bool cancel_requested{false};
  bool projection_failed{false};
  std::string selected_map;
  std::string message;
  std::vector<geometry_msgs::msg::Point> drawing;
  std::vector<geometry_msgs::msg::PoseStamped> waypoints;
  std::vector<geometry_msgs::msg::PoseStamped> submitted;
  std::string goal_id;

  bool unresolved() const;
  bool canDraw() const;
  bool canStart() const;
  bool canStop() const;
  bool canReset() const;
  bool beginDrawing(const geometry_msgs::msg::Point &point);
  void appendPoint(const geometry_msgs::msg::Point &point, bool final = false);
  void finishDrawing(const nav_msgs::msg::OccupancyGrid &map);
  bool submit(Clock::time_point now = Clock::now());
  // True means the caller should send a cancel request using the retained
  // handle.
  bool stop(Clock::time_point now = Clock::now());
  bool accepted(bool accepted, Clock::time_point now = Clock::now());
  void cancelResponse(bool accepted);
  void terminal(State outcome);
  void connectionLost();
  void tick(Clock::time_point now = Clock::now());
  bool reset();

private:
  Clock::time_point deadline_{};
};
} // namespace rosetch_rviz
