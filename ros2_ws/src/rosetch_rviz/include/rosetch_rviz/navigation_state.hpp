#pragma once
#include <chrono>
#include <string>
namespace rosetch_rviz {
using SteadyClock = std::chrono::steady_clock;
using SteadyTime = SteadyClock::time_point;
enum class RouteState { Empty, Drawing, Invalid, Finalized, Pending, Active, Canceling, Canceled, Succeeded, Rejected, Aborted, CancelRejected, Unknown };
class NavigationState {
public:
  RouteState state = RouteState::Empty;
  bool cancel_requested = false;
  bool unresolved() const;
  bool canReset() const;
  bool submit(SteadyTime now);
  void accepted(bool accepted);
  bool stop(SteadyTime now, bool handle_available, bool server_available);
  void cancelReply(int code);
  void terminal(int status);
  void tick(SteadyTime now);
  bool awaitingHandleExpired(SteadyTime now) const;
  std::string status(SteadyTime now = SteadyClock::now()) const;
private:
  SteadyTime acceptance_deadline_{}, cancel_deadline_{};
  bool response_pending_ = false;
};
}
