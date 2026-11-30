#include "rosetch_rviz/navigation_state.hpp"
#include <algorithm>
#include <cmath>

namespace rosetch_rviz {
int64_t nanoseconds(const builtin_interfaces::msg::Time &stamp) {
  return int64_t(stamp.sec)*1000000000LL+stamp.nanosec;
}
bool validEstimate(const geometry_msgs::msg::PoseWithCovarianceStamped &pose,const std::string &frame) {
  const auto &p=pose.pose.pose.position; const auto &q=pose.pose.pose.orientation;
  const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  return pose.header.frame_id==frame && std::isfinite(p.x) && std::isfinite(p.y) &&
    std::isfinite(p.z) && std::isfinite(norm) && std::abs(norm-1)<=0.001 &&
    std::all_of(pose.pose.covariance.begin(),pose.pose.covariance.end(),[](double v){return std::isfinite(v);});
}
void NavigationState::select(std::string path,int64_t ros_now,Instant now) {
  expected_yaml=std::move(path); observed_yaml.clear(); yaml=YamlState::Waiting;
  phase=StartupPhase::Starting; selection_ros_ns=ros_now; selection=now;
  startup_deadline=now+std::chrono::seconds(30); localized=false;
  initial_received.reset(); grid_valid=false; grid_issue="No occupancy grid received";
}
void NavigationState::receiveGrid(const nav_msgs::msg::OccupancyGrid &grid) {
  map_load_ns=nanoseconds(grid.info.map_load_time);
  grid_valid=false;
  if (!RouteProcessor::validGrid(grid)) grid_issue="Invalid occupancy-grid metadata or trinary cell values";
  else if (grid.header.frame_id!=frame) grid_issue="Map frame is '"+grid.header.frame_id+"'; expected '"+frame+"'";
  else if (map_load_ns<selection_ros_ns) grid_issue="Map-load timestamp precedes selection; check old publishers and clock synchronization";
  else { grid_valid=true; grid_issue.clear(); }
}
bool NavigationState::mapVerified() const { return yaml==YamlState::Matched && grid_valid; }
void NavigationState::refresh(Instant now) {
  if (phase==StartupPhase::Starting) {
    if (now>=startup_deadline) phase=StartupPhase::Failed;
    else if (mapVerified() && action_available) phase=StartupPhase::Complete;
  }
  if (initial_received && now>localization_deadline) {
    initial_received.reset(); localized=false;
    if (localization_issue.empty()) localization_issue="No confirming AMCL estimate arrived within 10 seconds";
  }
}
bool NavigationState::ready() const {
  return phase==StartupPhase::Complete && mapVerified() && localized && action_available &&
    transform_valid && !communication_lost && lifecycle[0] && lifecycle[1] && lifecycle[2];
}
bool NavigationState::initialPose(const geometry_msgs::msg::PoseWithCovarianceStamped &pose,Instant received) {
  if ((phase!=StartupPhase::Starting && phase!=StartupPhase::Complete) || !mapVerified() ||
      received<selection || !validEstimate(pose,frame)) return false;
  localized=false; localization_issue.clear(); initial_received=received;
  localization_deadline=received+std::chrono::seconds(10);
  return true;
}
bool NavigationState::amclPose(const geometry_msgs::msg::PoseWithCovarianceStamped &pose,
    Instant received,int64_t ros_receipt) {
  if (!initial_received || received<*initial_received || received>localization_deadline) return false;
  if (!validEstimate(pose,frame)) { localization_issue="AMCL frame, pose, quaternion or covariance is invalid"; return false; }
  const long double difference=static_cast<long double>(ros_receipt)-nanoseconds(pose.header.stamp);
  if (std::abs(difference)>10000000000.L) {
    localization_issue="AMCL timestamp differs from workstation time by more than 10 seconds"; return false;
  }
  localized=true; initial_received.reset(); localization_issue.clear(); return true;
}
void NavigationState::lifecycleReply(size_t index,bool active) {
  lifecycle.at(index)=active;
  if (index==0) { missed_bt=0; communication_lost=false; }
}
void NavigationState::lifecycleTimeout(size_t index) {
  lifecycle.at(index)=false;
  if (index==0 && ++missed_bt>=3 && !communication_lost) {
    communication_lost=true; ++communication_epoch;
  }
}
std::string NavigationState::mapReason() const {
  switch (yaml) {
    case YamlState::Waiting: return "Waiting for the map server's yaml_filename reply; expected "+expected_yaml;
    case YamlState::ServiceMissing: return "Map parameter service unavailable; expected YAML "+expected_yaml;
    case YamlState::WrongType: return "yaml_filename is missing or is not a string; expected "+expected_yaml;
    case YamlState::WrongPath: return "YAML mismatch: expected '"+expected_yaml+"', received '"+observed_yaml+"'";
    case YamlState::TimedOut: return "Map parameter reply timed out; expected "+expected_yaml;
    case YamlState::Matched: return grid_valid?std::string():grid_issue;
  }
  return "Map verification incomplete";
}
std::string NavigationState::readinessReason() const {
  if (phase==StartupPhase::Unselected) return "Connect to Pi and select a saved map";
  if (phase==StartupPhase::Failed) return "ERROR: Map failed to load";
  if (!mapVerified()) return mapReason();
  if (!action_available) return "Selected map verified; waiting for the navigation action server";
  if (communication_lost) return "ROS communication lost; waiting for BT Navigator";
  if (!lifecycle[0] || !lifecycle[1] || !lifecycle[2]) return "Waiting for active navigation lifecycle nodes";
  if (!localized) {
    if (initial_received) return "Waiting for AMCL confirmation of the initial pose";
    return localization_issue.empty()?"Set the initial pose with 2D Pose Estimate":
      localization_issue+". Set 2D Pose Estimate again.";
  }
  if (!transform_valid) return "Waiting for a valid map-to-base transform no more than 10 seconds old";
  return "Localized and ready. Select Draw Route.";
}
}
