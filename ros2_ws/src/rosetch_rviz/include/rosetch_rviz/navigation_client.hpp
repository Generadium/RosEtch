#pragma once
#include "rosetch_rviz/config.hpp"
#include "rosetch_rviz/route_model.hpp"
#include <QObject>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <std_srvs/srv/empty.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <QTimer>
#include <array>
#include <atomic>
#include <mutex>
#include <thread>
namespace rosetch_rviz {
class NavigationClient : public QObject {
  Q_OBJECT
public:
  using Action = nav2_msgs::action::NavigateThroughPoses;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;
  using ResultService = Action::Impl::GetResultService;
  NavigationClient(const Config &config, RouteModel &model);
  ~NavigationClient() override;
  bool selectMap(const QString &yaml);
  void checkPreviousNavigation(bool recovered_session);
  void startupFinished(bool ok);
  void refresh();
  void start();
  void stop();
  void reset();
  void shutdown();
  bool stopping() const { return model_.stopping(); }
  void bestEffortCancel();
  void publishMarker();
  bool startupRequested() const { return startup_requested_; }
  bool failed() const { return startup_failed_; }
  QString status() const;
  const nav_msgs::msg::OccupancyGrid *map() const { return map_.get(); }
  rclcpp::Node::SharedPtr node() const { return node_; }
  static bool validPose(const geometry_msgs::msg::PoseWithCovarianceStamped &pose, const QString &frame);
signals:
  void changed();
  void cleanupRequested();
  void previousNavigationChecked(bool interfaces_clear);
private:
  struct Probe { bool pending = false, active = false; int64_t id = 0; unsigned generation = 0; SteadyTime deadline{}, next{}; };
  Config config_;
  RouteModel &model_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic<bool> executor_stopping_{false};
  std::thread executor_thread_;
  rclcpp_action::Client<Action>::SharedPtr action_;
  std::array<rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr, 3> lifecycle_;
  std::array<Probe, 3> probes_;
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr parameters_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr amcl_update_;
  rclcpp::Client<ResultService>::SharedPtr result_client_;
  Probe parameters_probe_, result_probe_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_, amcl_sub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  GoalHandle::SharedPtr goal_handle_;
  mutable std::mutex handle_mutex_;
  // Serializes goal admission with shutdown; never held while emitting signals.
  std::mutex admission_mutex_;
  QTimer timer_;
  bool startup_requested_ = false, startup_ack_ = false, startup_complete_ = false, startup_failed_ = false;
  bool yaml_valid_ = false, localized_ = false, communication_lost_ = false, tf_valid_ = false;
  bool initial_received_ = false, server_available_ = false;
  bool previous_check_pending_ = false;
  SteadyTime previous_check_deadline_{};
  int bt_misses_ = 0;
  unsigned goal_generation_ = 0;
  int64_t selection_ros_ns_ = 0;
  SteadyTime startup_deadline_{}, initial_receipt_{};
  QString notice_, feedback_;
  void probeLifecycle(SteadyTime now);
  void probeParameters(SteadyTime now);
  void recover(SteadyTime now);
  void result(int status, unsigned generation);
  void failStartup();
  bool selectedMapLoaded() const;
  bool transformValid() const;
};
}
