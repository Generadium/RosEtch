#pragma once
#include "rosetch_rviz/route_model.hpp"
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <optional>

namespace rosetch_rviz {
int64_t nanoseconds(const builtin_interfaces::msg::Time &stamp);
bool validEstimate(const geometry_msgs::msg::PoseWithCovarianceStamped &pose,
                   const std::string &frame);
enum class StartupPhase { Unselected, Starting, Complete, Failed };
enum class YamlState { Waiting, ServiceMissing, Matched, WrongPath, WrongType, TimedOut };

class NavigationState {
public:
  explicit NavigationState(std::string map_frame="map") : frame(std::move(map_frame)) {}
  std::string frame;
  StartupPhase phase{StartupPhase::Unselected};
  YamlState yaml{YamlState::Waiting};
  std::string expected_yaml,observed_yaml,grid_issue,localization_issue;
  int64_t selection_ros_ns{0},map_load_ns{0};
  bool grid_valid{false},action_available{false},transform_valid{false};
  bool localized{false},communication_lost{false};
  std::array<bool,3> lifecycle{{false,false,false}};
  unsigned missed_bt{0};
  uint64_t communication_epoch{0};
  Instant selection{},startup_deadline{};
  std::optional<Instant> initial_received;
  Instant localization_deadline{};
  void select(std::string yaml_path,int64_t ros_now,Instant now);
  void receiveGrid(const nav_msgs::msg::OccupancyGrid &grid);
  bool mapVerified() const;
  void refresh(Instant now);
  bool ready() const;
  bool initialPose(const geometry_msgs::msg::PoseWithCovarianceStamped &pose,Instant received);
  bool amclPose(const geometry_msgs::msg::PoseWithCovarianceStamped &pose,
                Instant received,int64_t ros_receipt);
  void lifecycleReply(size_t index,bool active);
  void lifecycleTimeout(size_t index);
  std::string mapReason() const;
  std::string readinessReason() const;
};
}
