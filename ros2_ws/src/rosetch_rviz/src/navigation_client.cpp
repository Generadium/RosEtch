#include "rosetch_rviz/navigation_client.hpp"
#include <QDir>
#include <QMetaObject>
#include <QThread>
#include <action_msgs/msg/goal_status.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <cmath>
namespace rosetch_rviz {
namespace {
template<class Fn> void gui(QObject *object, Fn &&fn) { QMetaObject::invokeMethod(object, std::forward<Fn>(fn), Qt::QueuedConnection); }
bool quaternionValid(const geometry_msgs::msg::Quaternion &q) {
  const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  return std::isfinite(norm) && std::abs(norm - 1) <= 0.001;
}
bool pointValid(const geometry_msgs::msg::Point &p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
bool timestampNear(const builtin_interfaces::msg::Time &stamp, int64_t now) {
  if (stamp.nanosec >= 1000000000u) return false;
  const int64_t ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  return std::abs(static_cast<long double>(ns) - now) <= 10000000000.0L;
}
}
NavigationClient::NavigationClient(const Config &config, RouteModel &model) : config_(config), model_(model) {
  rclcpp::NodeOptions options;
  options.use_global_arguments(false);
  options.arguments({"--ros-args", "-r", "/tf:=" + config.tf_topic.toStdString(), "-r", "/tf_static:=" + config.tf_static_topic.toStdString()});
  options.parameter_overrides({rclcpp::Parameter("use_sim_time", false)});
  node_ = std::make_shared<rclcpp::Node>("rosetch_client", options);
  action_ = rclcpp_action::create_client<Action>(node_, config.navigation_action.toStdString());
  for (std::size_t i = 0; i < 3; ++i) lifecycle_[i] = node_->create_client<lifecycle_msgs::srv::GetState>(config.lifecycle_services[i].toStdString());
  parameters_ = node_->create_client<rcl_interfaces::srv::GetParameters>(config.map_parameters_service.toStdString());
  amcl_update_ = node_->create_client<std_srvs::srv::Empty>(config.amcl_update_service.toStdString());
  result_client_ = node_->create_client<ResultService>(config.navigation_action.toStdString() + "/_action/get_result");
  map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(config.map_topic.toStdString(), rclcpp::QoS(1).reliable().transient_local(), [this](nav_msgs::msg::OccupancyGrid::SharedPtr map) {
    gui(this, [this, map] { map_ = map; refresh(); });
  });
  initial_sub_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(config.initial_pose_topic.toStdString(), rclcpp::QoS(10).reliable().durability_volatile(), [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr pose) {
    const auto receipt = SteadyClock::now();
    gui(this, [this, pose, receipt] {
      if (stopping() || !startup_requested_ || !validPose(*pose, config_.map_frame)) return;
      initial_receipt_ = receipt; initial_received_ = true; localized_ = false;
      if (amcl_update_->service_is_ready()) {
        auto request = std::make_shared<std_srvs::srv::Empty::Request>();
        auto pending = amcl_update_->async_send_request(request);
        // This optional hint has no readiness effect and must not retain an unanswered request.
        amcl_update_->remove_pending_request(pending.request_id);
      }
      refresh();
    });
  });
  amcl_sub_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(config.amcl_pose_topic.toStdString(), rclcpp::QoS(10).best_effort().durability_volatile(), [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr pose) {
    const auto receipt = SteadyClock::now(); const auto ros_now = node_->now().nanoseconds();
    gui(this, [this, pose, receipt, ros_now] {
      if (stopping()) return;
      if (initial_received_ && receipt >= initial_receipt_ && receipt <= initial_receipt_ + std::chrono::seconds(10) &&
          validPose(*pose, config_.map_frame) && timestampNear(pose->header.stamp, ros_now)) localized_ = true;
      refresh();
    });
  });
  marker_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(config.marker_topic.toStdString(), rclcpp::QoS(1).reliable().transient_local());
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, node_, false);
  connect(&model_, &RouteModel::drawingChanged, this, &NavigationClient::publishMarker);
  connect(&timer_, &QTimer::timeout, this, &NavigationClient::refresh);
  timer_.start(100);
  executor_.add_node(node_);
  executor_thread_ = std::thread([this] {
    try {
      const auto context = node_->get_node_base_interface()->get_context();
      // cancel() may precede this thread's first spin. Keep an independent exit
      // condition and a bounded wait so that early cancellation cannot be lost.
      while (!executor_stopping_ && rclcpp::ok(context))
        executor_.spin_once(std::chrono::milliseconds(100));
    } catch (const std::exception &e) { RCLCPP_ERROR(node_->get_logger(), "ROS executor: %s", e.what()); }
  });
}
NavigationClient::~NavigationClient() {
  shutdown(); timer_.stop(); executor_stopping_ = true; executor_.cancel();
  if (executor_thread_.joinable()) executor_thread_.join();
}
bool NavigationClient::validPose(const geometry_msgs::msg::PoseWithCovarianceStamped &p, const QString &frame) {
  if (p.header.frame_id != frame.toStdString() || !pointValid(p.pose.pose.position) || !quaternionValid(p.pose.pose.orientation)) return false;
  for (auto v : p.pose.covariance) if (!std::isfinite(v)) return false;
  return true;
}
bool NavigationClient::selectMap(const QString &yaml) {
  if (stopping() || startup_requested_ || previous_check_pending_ || yaml.isEmpty()) return false;
  if (action_->action_server_is_ready() || parameters_->service_is_ready()) {
    notice_ = "Previous navigation interface is running. Reboot the robot and restart RosEtch."; emit changed(); return false;
  }
  model_.selected_yaml = QDir::cleanPath(yaml); startup_requested_ = true;
  selection_ros_ns_ = node_->now().nanoseconds(); startup_deadline_ = SteadyClock::now() + std::chrono::seconds(60);
  localized_ = initial_received_ = false; notice_.clear(); refresh(); return true;
}
void NavigationClient::checkPreviousNavigation(bool recovered_session) {
  if (stopping()) return;
  previous_check_pending_ = true;
  previous_check_deadline_ = SteadyClock::now() + std::chrono::seconds(recovered_session ? 15 : 0);
  notice_ = "Waiting for previous navigation interfaces to disappear";
  refresh();
}
void NavigationClient::startupFinished(bool ok) { if (stopping()) return; startup_ack_ = ok; if (!ok) failStartup(); refresh(); }
void NavigationClient::failStartup() {
  if (startup_failed_) return;
  startup_failed_ = true; model_.ready = false; notice_ = "ERROR: Map failed to load"; emit cleanupRequested();
}
bool NavigationClient::selectedMapLoaded() const {
  if (!yaml_valid_ || !map_ || map_->header.frame_id != config_.map_frame.toStdString() || !RouteProcessor::validMap(*map_)) return false;
  const auto &t = map_->info.map_load_time;
  return t.nanosec < 1000000000u && static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec >= selection_ros_ns_;
}
bool NavigationClient::transformValid() const {
  try {
    const auto tf = tf_buffer_->lookupTransform(config_.map_frame.toStdString(), config_.base_frame.toStdString(), tf2::TimePointZero);
    const auto &p = tf.transform.translation;
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && quaternionValid(tf.transform.rotation) && timestampNear(tf.header.stamp, node_->now().nanoseconds());
  } catch (const tf2::TransformException &) { return false; }
}
void NavigationClient::probeLifecycle(SteadyTime now) {
  for (std::size_t i = 0; i < 3; ++i) {
    auto &probe = probes_[i]; const auto client = lifecycle_[i];
    if (probe.pending && now >= probe.deadline) {
      client->remove_pending_request(probe.id); probe.pending = false; probe.active = false;
      if (i == 0 && ++bt_misses_ >= 3) communication_lost_ = true;
    }
    if (probe.pending || now < probe.next) continue;
    probe.pending = true; probe.deadline = now + std::chrono::seconds(2); probe.next = probe.deadline;
    const auto generation = ++probe.generation;
    const auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
    try {
      probe.id = client->async_send_request(request, [this, i, generation](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture future) {
        auto response = future.get();
        gui(this, [this, i, generation, response] {
          auto &p = probes_[i];
          if (!p.pending || p.generation != generation) return;
          if (SteadyClock::now() > p.deadline) return;
          p.pending = false; p.active = response->current_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
          if (i == 0) { bt_misses_ = 0; communication_lost_ = false; }
          refresh();
        });
      }).request_id;
    } catch (const std::exception &) { /* Counts as an unanswered probe at its deadline. */ }
  }
}
void NavigationClient::probeParameters(SteadyTime now) {
  auto &p = parameters_probe_;
  if (p.pending && now >= p.deadline) { parameters_->remove_pending_request(p.id); p.pending = false; yaml_valid_ = false; }
  if (p.pending || now < p.next) return;
  p.pending = true; p.deadline = now + std::chrono::seconds(2); p.next = p.deadline;
  const auto generation = ++p.generation;
  auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>(); request->names = {"yaml_filename"};
  try {
    p.id = parameters_->async_send_request(request, [this, generation](rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedFuture future) {
      const auto response = future.get();
      gui(this, [this, generation, response] {
        auto &probe = parameters_probe_;
        if (!probe.pending || probe.generation != generation || SteadyClock::now() > probe.deadline) return;
        probe.pending = false;
        yaml_valid_ = response->values.size() == 1 && response->values[0].type == rcl_interfaces::msg::ParameterType::PARAMETER_STRING &&
          QDir::cleanPath(QString::fromStdString(response->values[0].string_value)) == model_.selected_yaml;
        refresh();
      });
    }).request_id;
  } catch (const std::exception &) {}
}
void NavigationClient::refresh() {
  if (stopping() || !rclcpp::ok(node_->get_node_base_interface()->get_context())) { model_.ready = false; emit changed(); return; }
  const auto now = SteadyClock::now();
  model_.execution.tick(now);
  server_available_ = action_->action_server_is_ready();
  if (previous_check_pending_) {
    const bool clear = !server_available_ && !parameters_->service_is_ready();
    if (clear || now >= previous_check_deadline_) {
      previous_check_pending_ = false;
      notice_ = clear ? QString() : "Previous navigation interface is running. Reboot the robot and restart RosEtch.";
      emit previousNavigationChecked(clear);
    }
  }
  if (startup_requested_ && !startup_failed_) {
    probeLifecycle(now); probeParameters(now); tf_valid_ = transformValid();
    // Manual localization may supply map-to-base TF after the startup deadline.
    // Only map verification and navigation infrastructure belong to that deadline.
    const bool infrastructure = startup_ack_ && selectedMapLoaded() && server_available_ && !communication_lost_ && probes_[0].active && probes_[1].active && probes_[2].active;
    if (!startup_complete_) {
      if (now >= startup_deadline_) failStartup();
      else if (infrastructure) startup_complete_ = true;
    }
    model_.ready = startup_complete_ && !startup_failed_ && infrastructure && localized_ && tf_valid_;
  } else model_.ready = false;
  if (communication_lost_ && model_.execution.unresolved()) model_.execution.state = RouteState::Unknown;
  if (!model_.ready && model_.execution.state == RouteState::Drawing) model_.invalidate("Navigation readiness lost during drawing");
  recover(now); emit changed();
}
void NavigationClient::start() {
  refresh();
  if (stopping() || !model_.ready || model_.execution.state != RouteState::Finalized || !map_) return;
  if (!model_.revalidate(*map_) || model_.finalized.size() < 2) return;
  // Revalidation emits GUI signals, which may initiate shutdown. Admit the send
  // only afterward, and serialize it with the final shutdown cancellation.
  std::unique_lock<std::mutex> admission(admission_mutex_);
  if (stopping()) return;
  Action::Goal goal; goal.poses = model_.finalized; goal.behavior_tree = "";
  const auto stamp = node_->now();
  for (auto &pose : goal.poses) { pose.header.frame_id = config_.map_frame.toStdString(); pose.header.stamp = stamp; }
  model_.submitted = goal.poses;
  if (!model_.execution.submit(SteadyClock::now())) return;
  const auto generation = ++goal_generation_;
  rclcpp_action::Client<Action>::SendGoalOptions options;
  options.goal_response_callback = [this, generation](GoalHandle::SharedPtr handle) {
    { std::lock_guard<std::mutex> lock(handle_mutex_); goal_handle_ = handle; }
    // Shutdown may have run before this pending goal acquired a handle.
    if (stopping() && handle) bestEffortCancel();
    gui(this, [this, generation, handle] {
      if (generation != goal_generation_) return;
      model_.execution.accepted(static_cast<bool>(handle));
      if (handle && model_.execution.cancel_requested) stop();
      emit changed();
    });
  };
  options.feedback_callback = [this, generation](GoalHandle::SharedPtr, const std::shared_ptr<const Action::Feedback> feedback) {
    gui(this, [this, generation, feedback] {
      if (generation != goal_generation_ || !model_.execution.unresolved()) return;
      feedback_ = QString("%1 poses remaining; %2 m remaining").arg(feedback->number_of_poses_remaining).arg(feedback->distance_remaining, 0, 'f', 2); emit changed();
    });
  };
  options.result_callback = [this, generation](const GoalHandle::WrappedResult &wrapped) {
    int status = action_msgs::msg::GoalStatus::STATUS_UNKNOWN;
    if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) status = action_msgs::msg::GoalStatus::STATUS_SUCCEEDED;
    else if (wrapped.code == rclcpp_action::ResultCode::CANCELED) status = action_msgs::msg::GoalStatus::STATUS_CANCELED;
    else if (wrapped.code == rclcpp_action::ResultCode::ABORTED) status = action_msgs::msg::GoalStatus::STATUS_ABORTED;
    gui(this, [this, generation, status] { result(status, generation); });
  };
  try { action_->async_send_goal(goal, options); }
  catch (const std::exception &e) { model_.execution.state = RouteState::Unknown; notice_ = QString("Execution unknown: %1").arg(e.what()); }
  admission.unlock();
  emit changed();
}
void NavigationClient::stop() {
  if (stopping()) return;
  GoalHandle::SharedPtr handle;
  { std::lock_guard<std::mutex> lock(handle_mutex_); handle = goal_handle_; }
  if (!model_.execution.stop(SteadyClock::now(), static_cast<bool>(handle), action_->action_server_is_ready())) { emit changed(); return; }
  const auto generation = goal_generation_;
  try {
    action_->async_cancel_goal(handle, [this, generation](auto response) {
      gui(this, [this, generation, response] {
        if (generation != goal_generation_) return;
        int code = response->return_code;
        if (code == action_msgs::srv::CancelGoal::Response::ERROR_NONE && response->goals_canceling.empty()) code = action_msgs::srv::CancelGoal::Response::ERROR_UNKNOWN_GOAL_ID;
        model_.execution.cancelReply(code); emit changed();
      });
    });
  } catch (const std::exception &) { model_.execution.state = RouteState::Unknown; }
  emit changed();
}
void NavigationClient::result(int status, unsigned generation) {
  if (generation != goal_generation_ || !model_.execution.unresolved()) return;
  model_.execution.terminal(status);
  if (status == action_msgs::msg::GoalStatus::STATUS_UNKNOWN) notice_ = "Execution unknown: server has no retained result. Reboot the robot and restart RosEtch.";
  if (!model_.execution.unresolved()) { notice_.clear(); feedback_.clear(); }
  emit changed();
}
void NavigationClient::recover(SteadyTime now) {
  auto &p = result_probe_;
  if (p.pending && now >= p.deadline) { result_client_->remove_pending_request(p.id); p.pending = false; }
  GoalHandle::SharedPtr handle;
  { std::lock_guard<std::mutex> lock(handle_mutex_); handle = goal_handle_; }
  if (model_.execution.state != RouteState::Unknown || !handle || !server_available_ || communication_lost_ || p.pending || now < p.next) return;
  auto request = std::make_shared<ResultService::Request>(); request->goal_id.uuid = handle->get_goal_id();
  p.pending = true; p.deadline = now + std::chrono::seconds(30); p.next = p.deadline;
  const auto generation = goal_generation_, probe_generation = ++p.generation;
  try {
    p.id = result_client_->async_send_request(request, [this, generation, probe_generation](rclcpp::Client<ResultService>::SharedFuture future) {
      const auto response = future.get();
      gui(this, [this, generation, probe_generation, response] {
        if (!result_probe_.pending || result_probe_.generation != probe_generation || generation != goal_generation_ || SteadyClock::now() > result_probe_.deadline) return;
        result_probe_.pending = false; result(response->status, generation);
      });
    }).request_id;
  } catch (const std::exception &) { p.pending = false; }
}
void NavigationClient::reset() {
  if (stopping()) return;
  if (!model_.reset()) return;
  ++goal_generation_; { std::lock_guard<std::mutex> lock(handle_mutex_); goal_handle_.reset(); }
  if (result_probe_.pending) result_client_->remove_pending_request(result_probe_.id);
  result_probe_ = Probe{}; notice_.clear(); feedback_.clear(); emit changed();
}
void NavigationClient::shutdown() {
  {
    std::lock_guard<std::mutex> admission(admission_mutex_);
    if (stopping()) return;
    model_.shutdown();
    bestEffortCancel();
  }
  // ROS pre-shutdown runs on its signal thread. Close admission immediately,
  // without waiting for GUI events, then update GUI-owned state on its thread.
  auto finish = [this] { timer_.stop(); model_.ready = false; emit changed(); };
  if (QThread::currentThread() == thread()) finish();
  else gui(this, std::move(finish));
}
void NavigationClient::bestEffortCancel() {
  GoalHandle::SharedPtr handle;
  { std::lock_guard<std::mutex> lock(handle_mutex_); handle = goal_handle_; }
  if (handle) try { action_->async_cancel_goal(handle); } catch (const std::exception &) {}
}
void NavigationClient::publishMarker() {
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = config_.map_frame.toStdString(); marker.header.stamp = node_->now();
  marker.ns = "route_marker"; marker.id = 0; marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = model_.drawing.empty() ? visualization_msgs::msg::Marker::DELETE : visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1; marker.scale.x = 0.03; marker.color.r = 1; marker.color.a = 1;
  marker.points = model_.drawing;
  for (auto &point : marker.points) point.z += 0.02;
  marker_pub_->publish(marker);
}
QString NavigationClient::status() const {
  if (stopping()) return "Shutting down";
  if (startup_failed_) return "ERROR: Map failed to load";
  // An earlier send error must not hide the missing-handle restart instructions.
  if (model_.execution.awaitingHandleExpired(SteadyClock::now())) return QString::fromStdString(model_.execution.status());
  if (!notice_.isEmpty()) return notice_;
  if (model_.execution.state != RouteState::Empty) {
    if (!model_.error.isEmpty()) return model_.error;
    auto status = QString::fromStdString(model_.execution.status());
    if (model_.execution.state == RouteState::Active && !feedback_.isEmpty()) status += "\n" + feedback_;
    return status;
  }
  if (!startup_requested_) return "Select a saved map";
  if (communication_lost_) return "Communication lost";
  if (!startup_complete_) return "Waiting for selected map and navigation server";
  if (!localized_) return "Set initial pose with RViz 2D Pose Estimate";
  if (!model_.ready) return "Navigation not ready; checking map, lifecycle, and TF";
  return "Localized and ready; draw a route";
}
}
