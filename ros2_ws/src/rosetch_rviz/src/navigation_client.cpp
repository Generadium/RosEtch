#include "rosetch_rviz/navigation_client.hpp"

#include <QDir>
#include <QCoreApplication>
#include <QMetaObject>
#include <QDebug>
#include <action_msgs/msg/goal_status.hpp>
#include <cmath>
#include <iomanip>
#include <lifecycle_msgs/msg/state.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <sstream>

namespace rosetch_rviz {
namespace {
using Clock = RouteModel::Clock;
using State = RouteModel::State;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
int64_t stamp(const builtin_interfaces::msg::Time &v) {
  return static_cast<int64_t>(v.sec) * 1000000000LL + v.nanosec;
}
bool validPose(const Pose &p, const QString &frame) {
  const auto &v = p.pose.pose.position;
  const auto &q = p.pose.pose.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (p.header.frame_id != frame.toStdString() || !std::isfinite(v.x) ||
      !std::isfinite(v.y) || !std::isfinite(v.z) || !std::isfinite(norm) ||
      std::abs(norm - 1) > 1e-3)
    return false;
  for (double value : p.pose.covariance)
    if (!std::isfinite(value))
      return false;
  return true;
}
} // namespace

std::shared_ptr<NavigationClient> NavigationClient::acquire(SshWorker *worker) {
  static std::weak_ptr<NavigationClient> shared;
  auto runtime = shared.lock();
  if (!runtime) {
    runtime.reset(new NavigationClient(worker));
    shared = runtime;
  }
  return runtime;
}
NavigationClient::NavigationClient(SshWorker *worker)
    : deployment_(Deployment::load()), connection_(deployment_, this, worker) {
  auto options = rclcpp::NodeOptions().use_global_arguments(false);
  options.parameter_overrides({rclcpp::Parameter("use_sim_time", false)});
  options.arguments(
      {"--ros-args", "-r", "/tf:=" + deployment_.tf_topic.toStdString(), "-r",
       "/tf_static:=" + deployment_.tf_static_topic.toStdString()});
  node_ = std::make_shared<rclcpp::Node>("rosetch_client", options);
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ =
      std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, node_, false);
  action_ = rclcpp_action::create_client<Action>(
      node_, deployment_.action.toStdString());
  result_client_ = node_->create_client<GetResult>(
      deployment_.action.toStdString() + "/_action/get_result");
  localization_update_client_ = node_->create_client<std_srvs::srv::Empty>(
      deployment_.amcl_update_service.toStdString());
  parameter_client_ = node_->create_client<rcl_interfaces::srv::GetParameters>(
      deployment_.map_parameters.toStdString());
  for (size_t i = 0; i < 3; ++i)
    lifecycle_clients_[i] = node_->create_client<lifecycle_msgs::srv::GetState>(
        deployment_.lifecycle_services[static_cast<int>(i)].toStdString());
  const auto latched =
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  marker_publisher_ = node_->create_publisher<visualization_msgs::msg::Marker>(
      deployment_.marker_topic.toStdString(), latched);
  map_subscription_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      deployment_.map_topic.toStdString(), latched,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {
        post([this, map] { map_ = map; });
      });
  initial_subscription_ = node_->create_subscription<Pose>(
      deployment_.initial_pose_topic.toStdString(), rclcpp::QoS(10).reliable(),
      [this](Pose::ConstSharedPtr p) {
        const auto received = Clock::now();
        post([this, p, received] {
          if (!startup_requested_ || startup_failed_ || !mapLoaded() ||
              !validPose(*p, deployment_.map_frame) ||
              received < startup_received_)
            return;
          localized_ = false;
          initial_pending_ = true;
          initial_received_ = received;
          initial_deadline_ = received + std::chrono::seconds(10);
          localization_issue_.clear();
          clearLocalizationUpdate();
          localization_probe_.next = received + std::chrono::seconds(1);
        });
      });
  // Best effort subscriber also matches a reliable AMCL publisher.
  amcl_subscription_ = node_->create_subscription<Pose>(
      deployment_.amcl_topic.toStdString(), rclcpp::QoS(10).best_effort(),
      [this](Pose::ConstSharedPtr p) {
        const auto received = Clock::now();
        const auto received_stamp = node_->now().nanoseconds();
        post([this, p, received, received_stamp] {
          if (!initial_pending_ || received < initial_received_ ||
              received > initial_deadline_)
            return;
          if (!validPose(*p, deployment_.map_frame)) {
            localization_issue_ = "AMCL returned an invalid pose or a different map frame.";
            return;
          }
          // AMCL stamps its estimate with the laser scan time, which can
          // precede the operator's click even when AMCL processed that click.
          // Require a newly received, recent estimate instead of comparing
          // the scan timestamp against the initial-pose timestamp.
          const double age = (received_stamp - stamp(p->header.stamp)) / 1e9;
          if (std::abs(age) > 10) {
            localization_issue_ = "AMCL pose time is more than 10 seconds from workstation time. Check clock synchronization.";
            return;
          }
          localized_ = true;
          initial_pending_ = false;
          localization_issue_.clear();
          clearLocalizationUpdate();
        });
      });
  connect(&connection_, &RobotConnection::mapsChanged, this,
          &NavigationClient::mapsChanged);
  connect(&connection_, &RobotConnection::statusChanged, this,
          [this](const QString &s) {
            remote_status_ = s;
            Q_EMIT changed();
          });
  connect(&connection_, &RobotConnection::startupFinished, this,
          [this](bool ok) {
            if (!ok)
              remote_status_ = "SSH startup failed. Checking ROS readiness "
                               "until the startup deadline…";
            Q_EMIT changed();
          });
  connect(&timer_, &QTimer::timeout, this, &NavigationClient::tick);
  connect(QCoreApplication::instance(), &QCoreApplication::aboutToQuit,
          this, &NavigationClient::shutdown);
  executor_.add_node(node_);
  thread_ = std::thread([this] {
    try {
      executor_.spin();
    } catch (const std::exception &e) {
      const auto message = std::string(e.what());
      post([this, message] {
        communication_lost_ = true;
        model_.connectionLost();
        remote_status_ = QString::fromStdString(message);
        Q_EMIT changed();
      });
    }
  });
  timer_.start(100);
  remote_status_ = "Enter the Pi connection details and select Connect.";
}
NavigationClient::~NavigationClient() {
  shutdown();
}
void NavigationClient::shutdown() {
  if (shutting_down_)
    return;
  shutting_down_ = true;
  timer_.stop();
  // Never claim shutdown has stopped a robot. Normal operation uses Stop and
  // waits for a terminal result BEFORE closing RViz. A final request is best
  // effort only.
  if (model_.unresolved()) {
    RCLCPP_WARN(node_->get_logger(),
                "RViz is closing with unresolved navigation. Cancellation is "
                "not confirmed.");
    if (handle_) {
      try {
        action_->async_cancel_goal(handle_);
      } catch (const std::exception &) {
      }
    }
  }
  connection_.shutdownNavigation();
  executor_.cancel();
  if (thread_.joinable())
    thread_.join();
  executor_.remove_node(node_);
}
void NavigationClient::connectToRobot(
    const QString &host,
    int port,
    const QString &username,
    const QString &password) {
  if (shutting_down_)
    return;
  if (startup_requested_ || model_.unresolved()) {
    remote_status_ = "Cannot reconnect while navigation is active or a map is selected.";
    Q_EMIT changed();
    return;
  }
  connection_.connectToRobot(host, port, username, password);
}
void NavigationClient::post(std::function<void()> callback) {
  QMetaObject::invokeMethod(this, std::move(callback), Qt::QueuedConnection);
}
void NavigationClient::selectMap(int index) {
  if (shutting_down_ || startup_requested_ || index < 0 ||
      static_cast<size_t>(index) >= maps().size())
    return;
  if (action_->action_server_is_ready() || parameter_client_->service_is_ready()) {
    remote_status_ = "Navigation or a map server is already running. Stop the previous navigation launch, then select a map.";
    Q_EMIT mapsChanged();
    Q_EMIT changed();
    return;
  }
  selected_ = maps()[static_cast<size_t>(index)];
  model_.selected_map = selected_.name.toStdString();
  startup_requested_ = true;
  startup_stamp_ = node_->now().nanoseconds();
  startup_received_ = Clock::now();
  startup_deadline_ = startup_received_ + std::chrono::seconds(30);
  yaml_verified_ = localized_ = initial_pending_ = false;
  map_.reset();
  connection_.startNavigation(selected_);
  Q_EMIT changed();
}
bool NavigationClient::mapLoaded() const {
  return yaml_verified_ && map_ &&
         map_->header.frame_id == deployment_.map_frame.toStdString() &&
         stamp(map_->info.map_load_time) >= startup_stamp_ &&
         RouteProcessor::validMap(*map_);
}
bool NavigationClient::currentTransform() const {
  try {
    const auto transform = tf_buffer_->lookupTransform(
        deployment_.map_frame.toStdString(),
        deployment_.base_frame.toStdString(), tf2::TimePointZero);
    const double age =
        (node_->now().nanoseconds() - stamp(transform.header.stamp)) / 1e9;
    const auto &p = transform.transform.translation;
    const auto &q = transform.transform.rotation;
    double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return age >= 0 && age <= 10 && std::isfinite(p.x) && std::isfinite(p.y) &&
           std::isfinite(p.z) && std::isfinite(norm) &&
           std::abs(norm - 1) <= 1e-3;
  } catch (const tf2::TransformException &) {
    return false;
  }
}
QString NavigationClient::status() const {
  if (model_.unresolved() ||
      (model_.canReset() && model_.state != State::Finalized))
    return QString::fromStdString(model_.message);
  if (startup_failed_)
    return "ERROR: Map failed to load";
  if (!startup_requested_)
    return remote_status_;
  if (!mapLoaded())
    return "Waiting for the selected map and map_server.yaml_filename…";
  if (!model_.server_available)
    return "Selected map loaded. Waiting for navigation action server…";
  if (communication_lost_)
    return "ROS communication unavailable. Waiting for BT Navigator…";
  if (!lifecycle_active_[0] || !lifecycle_active_[1] || !lifecycle_active_[2])
    return "Waiting for navigation lifecycle readiness…";
  if (!localized_) {
    if (!initial_pending_ && !localization_issue_.isEmpty())
      return "Initial pose was not confirmed. " + localization_issue_ +
             " Set 2D Pose Estimate again.";
    return initial_pending_
               ? "Waiting for AMCL to confirm the initial pose…"
               : "Set the initial pose using RViz 2D Pose Estimate.";
  }
  if (!currentTransform())
    return "Waiting for a current map-to-base transform…";
  if (!model_.message.empty())
    return QString::fromStdString(model_.message);
  return "Localized and ready. Select Draw Route and drag on the map.";
}
void NavigationClient::tick() {
  if (shutting_down_)
    return;
  const auto now = Clock::now();
  model_.server_available = action_->action_server_is_ready();
  model_.tick(now);
  if (startup_requested_ && !startup_failed_) {
    probeParameters(now);
    for (size_t i = 0; i < 3; ++i)
      probeLifecycle(i, now);
    if (!startup_complete_) {
      if (now >= startup_deadline_) {
        qWarning() << "RosEtch startup deadline reached";
        qWarning() << "Selected YAML:" << selected_.yaml_path;
        qWarning() << "YAML filename verified:" << yaml_verified_;
        qWarning() << "Map parameter service available:"
           << parameter_client_->service_is_ready();
        qWarning() << "Map message received:" << bool(map_);
        qWarning() << "Navigation action server available:"
             << model_.server_available;
        qWarning() << "Selection timestamp (ns):" << startup_stamp_;

        if (map_) {
          qWarning() << "Map frame:"
               << QString::fromStdString(map_->header.frame_id);
          qWarning() << "Expected frame:" << deployment_.map_frame;
          qWarning() << "Map-load timestamp (ns):"
               << stamp(map_->info.map_load_time);
          qWarning() << "Occupancy grid valid:"
               << RouteProcessor::validMap(*map_);
      }

      startup_failed_ = true;
    } else if (mapLoaded() && model_.server_available) {
      startup_complete_ = true;
    }
    }
  }
  if (initial_pending_) {
    if (now > initial_deadline_) {
      initial_pending_ = false;
      clearLocalizationUpdate();
      if (localization_issue_.isEmpty())
        localization_issue_ = "No AMCL pose arrived within 10 seconds. Check LiDAR data and ROS communication.";
    } else {
      requestLocalizationUpdate(now);
    }
  }
  model_.ready =
      startup_complete_ && !startup_failed_ && mapLoaded() && localized_ &&
      model_.server_available && !communication_lost_ && lifecycle_active_[0] &&
      lifecycle_active_[1] && lifecycle_active_[2] && currentTransform();
  if (model_.state == State::Unknown && model_.has_handle &&
      !communication_lost_ && model_.server_available)
    recoverResult(now);
  Q_EMIT changed();
}
void NavigationClient::clearLocalizationUpdate() {
  auto &p = localization_probe_;
  if (p.waiting)
    localization_update_client_->remove_pending_request(p.request_id);
  p.waiting = false;
  ++p.generation;
}
void NavigationClient::requestLocalizationUpdate(Clock::time_point now) {
  auto &p = localization_probe_;
  if (p.waiting && now >= p.deadline)
    clearLocalizationUpdate();
  if (p.waiting || now < p.next ||
      !localization_update_client_->service_is_ready())
    return;
  // A stationary AMCL filter need not publish another pose after its first
  // scan. This existing service requests a sensor update without moving the
  // robot or changing the submitted initial estimate. Its reply is not pose
  // confirmation; only the AMCL subscription above can confirm localization.
  p.waiting = true;
  p.deadline = now + std::chrono::seconds(2);
  p.next = p.deadline;
  const auto generation = ++p.generation;
  try {
    auto future = localization_update_client_->async_send_request(
        std::make_shared<std_srvs::srv::Empty::Request>(),
        [this, generation](rclcpp::Client<std_srvs::srv::Empty>::SharedFuture) {
          post([this, generation] {
            if (generation == localization_probe_.generation)
              localization_probe_.waiting = false;
          });
        });
    p.request_id = future.request_id;
  } catch (const std::exception &) {
    p.waiting = false;
    localization_issue_ = "Unable to request an AMCL update. Check ROS communication.";
  }
}
void NavigationClient::probeParameters(Clock::time_point now) {
  auto &p = parameter_probe_;
  if (p.waiting && now >= p.deadline) {
    parameter_client_->remove_pending_request(p.request_id);
    p.waiting = false;
    ++p.generation;
    yaml_verified_ = false;
  }
  if (!parameter_client_->service_is_ready()) {
    yaml_verified_ = false;
    return;
  }
  if (p.waiting || now < p.next)
    return;
  p.waiting = true;
  p.deadline = now + std::chrono::seconds(2);
  p.next = now + std::chrono::seconds(2);
  const auto generation = ++p.generation;
  auto request =
      std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
  request->names = {"yaml_filename"};
  auto future = parameter_client_->async_send_request(
      request,
      [this, generation](
          rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedFuture
              reply) {
        const auto response = reply.get();
        post([this, generation, response] {
          if (generation != parameter_probe_.generation)
            return;
          parameter_probe_.waiting = false;
          yaml_verified_ =
              response->values.size() == 1 &&
              response->values[0].type ==
                  rcl_interfaces::msg::ParameterType::PARAMETER_STRING &&
              QDir::cleanPath(
                  QString::fromStdString(response->values[0].string_value)) ==
                  QDir::cleanPath(selected_.yaml_path);
        });
      });
  p.request_id = future.request_id;
}
void NavigationClient::probeLifecycle(size_t index, Clock::time_point now) {
  auto &p = lifecycle_probes_[index];
  auto client = lifecycle_clients_[index];
  auto failure = [&] {
    lifecycle_active_[index] = false;
    if (index == 0 && ++missed_probes_ >= 3 && !communication_lost_) {
      communication_lost_ = true;
      model_.connectionLost();
      // A lost transport may have dropped the recovery request. Retry only on a
      // new reconnection, rather than accumulating result requests on the
      // server.
      if (result_probe_.waiting)
        result_client_->remove_pending_request(result_probe_.request_id);
      result_probe_.waiting = false;
      ++result_probe_.generation;
      result_probe_.next = now;
    }
  };
  if (p.waiting && now >= p.deadline) {
    client->remove_pending_request(p.request_id);
    p.waiting = false;
    ++p.generation;
    failure();
  }
  if (p.waiting || now < p.next)
    return;
  p.next = now + std::chrono::seconds(2);
  // Optional AMCL/map lifecycle inspection when exposed. The BT service is the
  // specified watchdog, and requests still get a full two-second reply
  // deadline.
  if (index > 0 && !client->service_is_ready()) {
    lifecycle_active_[index] = true;
    return;
  }
  p.waiting = true;
  p.deadline = now + std::chrono::seconds(2);
  const auto generation = ++p.generation;
  auto future = client->async_send_request(
      std::make_shared<lifecycle_msgs::srv::GetState::Request>(),
      [this, index, generation](
          rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture reply) {
        const auto response = reply.get();
        post([this, index, generation, response] {
          if (generation != lifecycle_probes_[index].generation)
            return;
          lifecycle_probes_[index].waiting = false;
          lifecycle_active_[index] =
              response->current_state.id ==
              lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
          if (index == 0) {
            missed_probes_ = 0;
            communication_lost_ = false;
          }
        });
      });
  p.request_id = future.request_id;
}
void NavigationClient::start() {
  if (shutting_down_)
    return;
  // Refresh all cached readiness gates immediately at the user's click.
  tick();
  if (!model_.submit())
    return;
  Action::Goal goal;
  goal.poses = model_.submitted;
  for (auto &pose : goal.poses)
    pose.header.stamp = node_->now();
  goal.behavior_tree.clear();
  const auto generation = ++goal_generation_;
  rclcpp_action::Client<Action>::SendGoalOptions options;
  options.goal_response_callback = [this,
                                    generation](Handle::SharedPtr handle) {
    post([this, generation, handle] {
      if (generation != goal_generation_ || !model_.unresolved())
        return;
      handle_ = handle;
      if (handle_) {
        std::ostringstream id;
        for (auto byte : handle_->get_goal_id())
          id << std::hex << std::setw(2) << std::setfill('0')
             << static_cast<unsigned>(byte);
        model_.goal_id = id.str();
      }
      if (model_.accepted(static_cast<bool>(handle_)))
        cancelGoal();
      Q_EMIT changed();
    });
  };
  options.feedback_callback =
      [this,
       generation](Handle::SharedPtr,
                   const std::shared_ptr<const Action::Feedback> feedback) {
        post([this, generation, feedback] {
          if (generation == goal_generation_ && model_.state == State::Active)
            model_.message =
                "Navigating… " +
                std::to_string(feedback->number_of_poses_remaining) +
                " waypoints remaining.";
        });
      };
  options.result_callback = [this, generation](const Handle::WrappedResult &r) {
    post([this, generation, code = r.code] {
      if (generation != goal_generation_)
        return;
      switch (code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        model_.terminal(State::Succeeded);
        break;
      case rclcpp_action::ResultCode::CANCELED:
        model_.terminal(State::Canceled);
        break;
      case rclcpp_action::ResultCode::ABORTED:
        model_.terminal(State::Aborted);
        break;
      default:
        model_.connectionLost();
        break;
      }
      Q_EMIT changed();
    });
  };
  try {
    action_->async_send_goal(goal, options);
  } catch (const std::exception &) {
    model_.connectionLost();
  }
  Q_EMIT changed();
}
void NavigationClient::stop() {
  if (model_.stop())
    cancelGoal();
  Q_EMIT changed();
}
void NavigationClient::cancelGoal() {
  if (!handle_)
    return;
  const auto generation = goal_generation_, attempt = ++cancel_generation_;
  try {
    action_->async_cancel_goal(
        handle_,
        [this, generation, attempt](
            rclcpp_action::Client<Action>::CancelResponse::SharedPtr response) {
          post([this, generation, attempt, response] {
            if (generation != goal_generation_ ||
                attempt != cancel_generation_ || !model_.unresolved())
              return;
            bool accepted = false;
            for (const auto &goal : response->goals_canceling)
              if (handle_ && goal.goal_id.uuid == handle_->get_goal_id())
                accepted = true;
            model_.cancelResponse(response->return_code == 0 && accepted);
            Q_EMIT changed();
          });
        });
  } catch (const std::exception &) {
    model_.connectionLost();
  }
}
void NavigationClient::recoverResult(Clock::time_point now) {
  auto &p = result_probe_;
  // GetResult is a long poll: an active goal responds only at termination.
  // Keep one request outstanding; the lifecycle watchdog handles reconnection.
  if (p.waiting || now < p.next || !result_client_->service_is_ready() ||
      !handle_)
    return;
  p.waiting = true;
  p.deadline = now + std::chrono::seconds(2);
  p.next = now + std::chrono::seconds(2);
  const auto generation = ++p.generation, goal = goal_generation_;
  auto request = std::make_shared<GetResult::Request>();
  request->goal_id.uuid = handle_->get_goal_id();
  auto future = result_client_->async_send_request(
      request,
      [this, generation, goal](rclcpp::Client<GetResult>::SharedFuture reply) {
        const auto response = reply.get();
        post([this, generation, goal, response] {
          if (generation != result_probe_.generation ||
              goal != goal_generation_)
            return;
          result_probe_.waiting = false;
          result_probe_.next = Clock::time_point::max();
          result(response->status);
        });
      });
  p.request_id = future.request_id;
}
void NavigationClient::result(int8_t status) {
  if (!model_.unresolved())
    return;
  using Status = action_msgs::msg::GoalStatus;
  switch (status) {
  case Status::STATUS_SUCCEEDED:
    model_.terminal(State::Succeeded);
    break;
  case Status::STATUS_CANCELED:
    model_.terminal(State::Canceled);
    break;
  case Status::STATUS_ABORTED:
    model_.terminal(State::Aborted);
    break;
  case Status::STATUS_UNKNOWN:
    model_.message = "Execution unknown. Goal recovery unavailable; terminate "
                     "and reload both RosEtch and robot navigation.";
    break;
  default:
    break;
  }
  Q_EMIT changed();
}
void NavigationClient::reset() {
  if (!model_.reset())
    return;
  ++goal_generation_;
  ++cancel_generation_;
  handle_.reset();
  if (result_probe_.waiting)
    result_client_->remove_pending_request(result_probe_.request_id);
  result_probe_.waiting = false;
  ++result_probe_.generation;
  result_probe_.next = Clock::time_point{};
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = deployment_.map_frame.toStdString();
  marker.header.stamp = node_->now();
  marker.ns = "route_marker";
  marker.id = 0;
  marker.action = visualization_msgs::msg::Marker::DELETE;
  marker_publisher_->publish(marker);
  Q_EMIT changed();
}
void NavigationClient::routeChanged() {
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = deployment_.map_frame.toStdString();
  marker.header.stamp = node_->now();
  marker.ns = "route_marker";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1;
  marker.scale.x = 0.03;
  marker.color.r = 1;
  marker.color.a = 1;
  marker.points = model_.drawing;
  for (auto &point : marker.points)
    point.z += 0.02;
  marker_publisher_->publish(marker);
  Q_EMIT changed();
}
} // namespace rosetch_rviz
