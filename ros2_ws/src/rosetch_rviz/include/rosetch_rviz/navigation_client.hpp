#pragma once
#include "rosetch_rviz/navigation_state.hpp"
#include "rosetch_rviz/robot_connection.hpp"
#include <QTimer>
#include <atomic>
#include <functional>
#include <memory>
#include <thread>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <std_srvs/srv/empty.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

namespace rosetch_rviz {
struct PendingRequest {
  bool active{false};
  int64_t id{0};
  uint64_t revision{0};
  Instant due{},next{};
};
class NavigationClient : public QObject {
  Q_OBJECT
public:
  using Action=nav2_msgs::action::NavigateThroughPoses;
  using GoalHandle=rclcpp_action::ClientGoalHandle<Action>;
  using ResultService=Action::Impl::GetResultService;
  static std::shared_ptr<NavigationClient> acquire(SshWorker *transport=nullptr);
  ~NavigationClient() override;
  const Deployment &settings() const { return settings_; }
  const RouteModel &route() const { return route_; }
  const NavigationState &readiness() const { return readiness_; }
  const std::vector<SavedMap> &maps() const { return remote_.maps(); }
  const nav_msgs::msg::OccupancyGrid::ConstSharedPtr &grid() const { return grid_; }
  bool canConnect() const;
  bool canSelect() const { return !closing_ && !selected() && remote_.idle() && remote_.connected(); }
  bool canDraw() const;
  bool selected() const { return readiness_.phase!=StartupPhase::Unselected; }
  const QString &selectedMap() const { return selected_.name; }
  QString status() const;
  QString diagnostic() const;
  QString connectionStatus() const { return remote_.detail(); }
  void connectToRobot(Credentials credentials);
  void selectMap(int index);
  bool beginStroke(const Point &point);
  void sampleStroke(const Point &point,bool released=false);
  void finishStroke();
  void interruptStroke();
  void start();
  void stop();
  void reset();
  void shutdown();
Q_SIGNALS:
  void changed();
  void mapsChanged();
private:
  explicit NavigationClient(SshWorker *transport);
  Deployment settings_;
  RobotConnection remote_;
  RouteModel route_;
  NavigationState readiness_;
  SavedMap selected_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::PreShutdownCallbackHandle ros_shutdown_callback_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spin_thread_;
  std::unique_ptr<tf2_ros::Buffer> transforms_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp_action::Client<Action>::SharedPtr actions_;
  GoalHandle::SharedPtr goal_;
  rclcpp::Client<ResultService>::SharedPtr results_;
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr parameters_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr updates_;
  std::array<rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr,3> lifecycles_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr maps_subscription_;
  using Estimate=geometry_msgs::msg::PoseWithCovarianceStamped;
  rclcpp::Subscription<Estimate>::SharedPtr initial_subscription_,amcl_subscription_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr markers_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  PendingRequest yaml_request_,update_request_,recovery_request_;
  std::array<PendingRequest,3> life_requests_;
  QTimer pulse_;
  std::atomic<bool> closing_{false};
  bool shutdown_started_{false},recovery_exhausted_{false},failure_reported_{false};
  uint64_t goal_revision_{0},cancel_revision_{0},observed_communication_epoch_{0};
  QString notice_,failure_detail_,last_map_diagnostic_;
  void dispatch(std::function<void()> work);
  void tick();
  bool validateTransform() const;
  void pollYaml(Instant now);
  void pollLifecycle(size_t index,Instant now);
  void pollNoMotion(Instant now);
  void pollResult();
  void sendCancellation();
  void terminal(RouteState state);
  void publishRoute(bool erase=false);
  void logMapState();
  void cleanupRemoteSession() noexcept;
};
}
