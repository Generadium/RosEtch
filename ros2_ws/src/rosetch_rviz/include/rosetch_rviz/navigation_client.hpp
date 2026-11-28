#pragma once

#include "rosetch_rviz/robot_connection.hpp"
#include "rosetch_rviz/route_model.hpp"
#include <QObject>
#include <QTimer>
#include <array>
#include <functional>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <memory>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <thread>
#include <visualization_msgs/msg/marker.hpp>

namespace rosetch_rviz {
class NavigationClient : public QObject {
  Q_OBJECT
public:
  using Action = nav2_msgs::action::NavigateThroughPoses;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  using GetResult = Action::Impl::GetResultService;
  static std::shared_ptr<NavigationClient> acquire(SshWorker *worker = nullptr);
  ~NavigationClient() override;
  RouteModel &model() { return model_; }
  const Deployment &deployment() const { return deployment_; }
  const nav_msgs::msg::OccupancyGrid::ConstSharedPtr &map() const {
    return map_;
  }
  const std::vector<SavedMap> &maps() const { return connection_.maps(); }
  QString status() const;
  bool canConnect() const { return !startup_requested_ && !model_.unresolved() && !connection_.busy(); }
  void selectMap(int index);
  void start();
  void stop();
  void reset();
  void routeChanged();
  void connectToRobot(
    const QString &host,
    int port,
    const QString &username,
    const QString &password);
Q_SIGNALS:
  void changed();
  void mapsChanged();

private:
  explicit NavigationClient(SshWorker *worker);
  struct Probe {
    bool waiting{false};
    int64_t request_id{0};
    uint64_t generation{0};
    RouteModel::Clock::time_point deadline{};
    RouteModel::Clock::time_point next{};
  };
  Deployment deployment_;
  RobotConnection connection_;
  RouteModel model_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<Action>::SharedPtr action_;
  Handle::SharedPtr handle_;
  rclcpp::Client<GetResult>::SharedPtr result_client_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr localization_update_client_;
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr
      parameter_client_;
  std::array<rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr, 3>
      lifecycle_clients_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr
      map_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initial_subscription_,
      amcl_subscription_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
      marker_publisher_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  SavedMap selected_;
  QTimer timer_;
  QString remote_status_;
  QString localization_issue_;
  bool startup_requested_{false}, startup_complete_{false},
      startup_failed_{false};
  bool shutting_down_{false};
  bool yaml_verified_{false}, localized_{false}, initial_pending_{false},
      communication_lost_{false};
  std::array<bool, 3> lifecycle_active_{{false, false, false}};
  int missed_probes_{0};
  int64_t startup_stamp_{0};
  RouteModel::Clock::time_point startup_received_{}, startup_deadline_{},
      initial_received_{}, initial_deadline_{};
  Probe parameter_probe_, result_probe_, localization_probe_;
  std::array<Probe, 3> lifecycle_probes_;
  uint64_t goal_generation_{0}, cancel_generation_{0};
  void post(std::function<void()> callback);
  void shutdown();
  void tick();
  bool mapLoaded() const;
  bool currentTransform() const;
  void clearLocalizationUpdate();
  void requestLocalizationUpdate(RouteModel::Clock::time_point now);
  void probeParameters(RouteModel::Clock::time_point now);
  void probeLifecycle(size_t index, RouteModel::Clock::time_point now);
  void recoverResult(RouteModel::Clock::time_point now);
  void cancelGoal();
  void result(int8_t status);
};
} // namespace rosetch_rviz
