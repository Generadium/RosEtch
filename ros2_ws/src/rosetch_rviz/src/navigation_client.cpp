#include "rosetch_rviz/navigation_client.hpp"
#include <QCoreApplication>
#include <QDir>
#include <action_msgs/msg/goal_status.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace rosetch_rviz {
namespace {
template<class Service>
void forget(const std::shared_ptr<rclcpp::Client<Service>> &client,PendingRequest &request) {
  if (request.active) client->remove_pending_request(request.id);
  request.active=false; ++request.revision;
}
QString text(const std::string &value) { return QString::fromStdString(value); }
QString yamlLabel(YamlState state) {
  switch (state) {
    case YamlState::Waiting: return "Waiting for reply";
    case YamlState::ServiceMissing: return "Service unavailable";
    case YamlState::Matched: return "Selected path verified";
    case YamlState::WrongPath: return "Path mismatch";
    case YamlState::WrongType: return "Invalid parameter type";
    case YamlState::TimedOut: return "Reply deadline exceeded";
  }
  return "Unknown";
}
std::string uuidText(const rclcpp_action::GoalUUID &uuid) {
  std::ostringstream out; out<<std::hex<<std::setfill('0');
  for (auto byte:uuid) out<<std::setw(2)<<static_cast<unsigned>(byte);
  return out.str();
}
}
std::shared_ptr<NavigationClient> NavigationClient::acquire(SshWorker *transport) {
  static std::weak_ptr<NavigationClient> shared_runtime;
  if (auto existing=shared_runtime.lock()) return existing;
  auto created=std::shared_ptr<NavigationClient>(new NavigationClient(transport));
  shared_runtime=created; return created;
}
NavigationClient::NavigationClient(SshWorker *transport)
  : settings_(Deployment::load()),remote_(settings_,transport),readiness_(settings_.map_frame.toStdString()) {
  rclcpp::NodeOptions options;
  options.use_global_arguments(false).parameter_overrides({rclcpp::Parameter("use_sim_time",false)});
  options.arguments({"--ros-args","-r","/tf:="+settings_.tf_topic.toStdString(),
    "-r","/tf_static:="+settings_.static_tf_topic.toStdString()});
  node_=std::make_shared<rclcpp::Node>("rosetch_client",options);
  transforms_=std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  listener_=std::make_unique<tf2_ros::TransformListener>(*transforms_,node_,false);
  actions_=rclcpp_action::create_client<Action>(node_,settings_.action.toStdString());
  results_=node_->create_client<ResultService>(settings_.action.toStdString()+"/_action/get_result");
  parameters_=node_->create_client<rcl_interfaces::srv::GetParameters>(settings_.parameters.toStdString());
  updates_=node_->create_client<std_srvs::srv::Empty>(settings_.update_service.toStdString());
  for (size_t i=0;i<3;++i)
    lifecycles_[i]=node_->create_client<lifecycle_msgs::srv::GetState>(settings_.lifecycle[int(i)].toStdString());
  const auto latched=rclcpp::QoS(1).reliable().transient_local();
  markers_=node_->create_publisher<visualization_msgs::msg::Marker>(settings_.route_topic.toStdString(),latched);
  maps_subscription_=node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
    settings_.map_topic.toStdString(),latched,[this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {
      const auto received=SteadyClock::now();
      dispatch([this,map,received] {
        if (!selected()) return;
        grid_=map; readiness_.receiveGrid(*map); readiness_.refresh(received);
        logMapState(); Q_EMIT changed();
      });
    });
  initial_subscription_=node_->create_subscription<Estimate>(settings_.initial_topic.toStdString(),
    rclcpp::QoS(10).reliable().durability_volatile(),[this](Estimate::ConstSharedPtr pose) {
      const auto received=SteadyClock::now();
      dispatch([this,pose,received] {
        if (readiness_.initialPose(*pose,received)) {
          forget(updates_,update_request_); update_request_.next=received+std::chrono::seconds(1);
          Q_EMIT changed();
        }
      });
    });
  amcl_subscription_=node_->create_subscription<Estimate>(settings_.amcl_topic.toStdString(),
    rclcpp::QoS(10).best_effort().durability_volatile(),[this](Estimate::ConstSharedPtr pose) {
      const auto received=SteadyClock::now(); const auto ros_receipt=node_->now().nanoseconds();
      dispatch([this,pose,received,ros_receipt] {
        if (readiness_.amclPose(*pose,received,ros_receipt)) forget(updates_,update_request_);
        Q_EMIT changed();
      });
    });
  connect(&remote_,&RobotConnection::changed,this,&NavigationClient::changed);
  connect(&remote_,&RobotConnection::mapsChanged,this,&NavigationClient::mapsChanged);
  connect(&remote_,&RobotConnection::launchFinished,this,[this](bool success) {
    if (!success) RCLCPP_WARN(node_->get_logger(),"SSH launch request failed: %s; ROS verification continues until its deadline",
      remote_.detail().toUtf8().constData());
    Q_EMIT changed();
  });
  connect(&pulse_,&QTimer::timeout,this,&NavigationClient::tick);
  if (auto *app=QCoreApplication::instance())
    connect(app,&QCoreApplication::aboutToQuit,this,&NavigationClient::shutdown);
  executor_.add_node(node_);
  spin_thread_=std::thread([this] {
    try { executor_.spin(); }
    catch (const std::exception &error) {
      const std::string reason=error.what();
      dispatch([this,reason] {
        readiness_.communication_lost=true; ++readiness_.communication_epoch;
        route_.loseCommunication(); notice_="ROS executor stopped: "+text(reason); Q_EMIT changed();
      });
    }
  });
  pulse_.start(100);
  // SIGINT/SIGTERM shut ROS down before Qt necessarily emits aboutToQuit.
  // Only the thread-safe remote cleanup runs on ROS's signal handling thread;
  // Qt timers, the executor and other GUI-owned state are finalized on shutdown().
  ros_shutdown_callback_=node_->get_node_base_interface()->get_context()->add_pre_shutdown_callback([this] {
    closing_=true;
    cleanupRemoteSession();
  });
}
NavigationClient::~NavigationClient() {
  node_->get_node_base_interface()->get_context()->remove_pre_shutdown_callback(ros_shutdown_callback_);
  shutdown();
}
void NavigationClient::dispatch(std::function<void()> work) {
  QMetaObject::invokeMethod(this,[this,work=std::move(work)] {if (!closing_) work();},Qt::QueuedConnection);
}
bool NavigationClient::canConnect() const {
  return !closing_ && !selected() && !route_.unresolved() && remote_.idle();
}
bool NavigationClient::canDraw() const {
  return !closing_ && readiness_.ready() && route_.state()==RouteState::Empty;
}
void NavigationClient::connectToRobot(Credentials credentials) {
  if (!canConnect()) return;
  notice_.clear(); remote_.connectToRobot(std::move(credentials));
}
void NavigationClient::selectMap(int index) {
  if (closing_ || selected() || !remote_.idle() || !remote_.connected() || index<0 ||
      static_cast<size_t>(index)>=maps().size()) return;
  if (actions_->action_server_is_ready() || parameters_->service_is_ready()) {
    notice_="Navigation or a map server is already running. Stop the previous navigation launch, then select a map.";
    Q_EMIT mapsChanged(); Q_EMIT changed(); return;
  }
  selected_=maps()[static_cast<size_t>(index)];
  readiness_.select(QDir::cleanPath(selected_.yaml).toStdString(),node_->now().nanoseconds(),SteadyClock::now());
  grid_.reset(); notice_.clear();
  remote_.launch(selected_);
  RCLCPP_INFO(node_->get_logger(),"Selected map '%s'; expected robot YAML '%s'; parameter service '%s'; startup budget 30 s",
    selected_.name.toUtf8().constData(),readiness_.expected_yaml.c_str(),settings_.parameters.toUtf8().constData());
  Q_EMIT changed();
}
QString NavigationClient::status() const {
  if (!selected()) return notice_.isEmpty()?remote_.detail():notice_;
  if (route_.state()!=RouteState::Empty && route_.state()!=RouteState::Finalized)
    return text(route_.message());
  if (readiness_.phase==StartupPhase::Failed) {
    const QString reason=!failure_detail_.isEmpty()?failure_detail_:
      readiness_.mapVerified()?"Map and action readiness were not verified before the startup deadline":text(readiness_.mapReason());
    return "ERROR: Map failed to load\n"+reason+"\nReload RViz after resolving the reported condition.";
  }
  if (!readiness_.ready()) return text(readiness_.readinessReason());
  return route_.state()==RouteState::Finalized?text(route_.message()):text(readiness_.readinessReason());
}
QString NavigationClient::diagnostic() const {
  return QString("Map parameter service: %1\nExpected YAML (robot container): %2\nReturned YAML: %3\n"
    "YAML verification state: %4\nMap condition: %5\nSelection ROS ns: %6\nMap-load ROS ns: %7\n"
    "Action available: %8\nLifecycle BT/AMCL/map: %9/%10/%11\nCommunication lost: %12\nTF valid: %13")
    .arg(settings_.parameters,text(readiness_.expected_yaml),text(readiness_.observed_yaml))
    .arg(yamlLabel(readiness_.yaml)).arg(text(readiness_.grid_issue))
    .arg(qlonglong(readiness_.selection_ros_ns)).arg(qlonglong(readiness_.map_load_ns)).arg(readiness_.action_available)
    .arg(readiness_.lifecycle[0]).arg(readiness_.lifecycle[1]).arg(readiness_.lifecycle[2])
    .arg(readiness_.communication_lost).arg(readiness_.transform_valid);
}
void NavigationClient::logMapState() {
  if (!selected()) return;
  const QString current=text(readiness_.mapReason());
  if (current==last_map_diagnostic_) return;
  last_map_diagnostic_=current;
  if (readiness_.mapVerified()) RCLCPP_INFO(node_->get_logger(),"Selected YAML and occupancy grid verified: %s",readiness_.expected_yaml.c_str());
  else RCLCPP_INFO(node_->get_logger(),"Map verification: %s (service %s)",current.toUtf8().constData(),settings_.parameters.toUtf8().constData());
}
bool NavigationClient::validateTransform() const {
  try {
    const auto transform=transforms_->lookupTransform(settings_.map_frame.toStdString(),settings_.base_frame.toStdString(),tf2::TimePointZero);
    const auto &v=transform.transform.translation; const auto &q=transform.transform.rotation;
    const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    const long double age=static_cast<long double>(node_->now().nanoseconds())-nanoseconds(transform.header.stamp);
    return std::abs(age)<=10000000000.L && std::isfinite(v.x) && std::isfinite(v.y) &&
      std::isfinite(v.z) && std::isfinite(norm) && std::abs(norm-1)<=0.001;
  } catch (const tf2::TransformException &) { return false; }
}
void NavigationClient::tick() {
  if (closing_) return;
  const auto now=SteadyClock::now();
  readiness_.action_available=actions_->action_server_is_ready();
  readiness_.transform_valid=validateTransform();
  route_.expire(now);
  if (selected() && readiness_.phase!=StartupPhase::Failed) {
    pollYaml(now);
    for (size_t i=0;i<3;++i) pollLifecycle(i,now);
  }
  readiness_.refresh(now);
  if (!failure_reported_ && readiness_.phase==StartupPhase::Failed) {
    failure_reported_=true;
    failure_detail_=!readiness_.mapVerified()?text(readiness_.mapReason()):
      !readiness_.action_available?"Navigation action server did not become available":
      "Map and action readiness were not verified before the startup deadline";
    RCLCPP_ERROR(node_->get_logger(),"ERROR: Map failed to load: %s\n%s",
      failure_detail_.toUtf8().constData(),diagnostic().toUtf8().constData());
  }
  pollNoMotion(now);
  if (readiness_.communication_epoch!=observed_communication_epoch_) {
    observed_communication_epoch_=readiness_.communication_epoch;
    route_.loseCommunication(); forget(results_,recovery_request_); recovery_exhausted_=false;
  }
  if (route_.state()==RouteState::Unknown && goal_ && readiness_.action_available && !readiness_.communication_lost)
    pollResult();
  logMapState(); Q_EMIT changed();
}
void NavigationClient::pollYaml(Instant now) {
  auto &slot=yaml_request_;
  if (slot.active && now>=slot.due) {
    forget(parameters_,slot); readiness_.yaml=YamlState::TimedOut;
  }
  if (slot.active || now<slot.next) return;
  if (!parameters_->service_is_ready()) {readiness_.yaml=YamlState::ServiceMissing; return;}
  slot.active=true;
  // The specification gives YAML verification the overall startup budget.
  // A single slow response is kept pending instead of being discarded every
  // two seconds. Subsequent monitoring requests get a separate ten-second bound.
  slot.due=readiness_.phase==StartupPhase::Starting?readiness_.startup_deadline:now+std::chrono::seconds(10);
  const auto revision=++slot.revision;
  auto request=std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
  request->names.push_back("yaml_filename");
  try {
    const auto pending=parameters_->async_send_request(request,[this,revision](
        rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedFuture future) {
      const auto response=future.get(); const auto received=SteadyClock::now();
      dispatch([this,revision,response,received] {
        auto &slot=yaml_request_;
        if (slot.revision!=revision || !slot.active) return;
        slot.active=false; slot.next=received+std::chrono::seconds(2);
        if (received>slot.due) readiness_.yaml=YamlState::TimedOut;
        else if (response->values.size()!=1 || response->values.front().type!=rcl_interfaces::msg::ParameterType::PARAMETER_STRING)
          readiness_.yaml=YamlState::WrongType;
        else {
          readiness_.observed_yaml=response->values.front().string_value;
          const auto clean=QDir::cleanPath(text(readiness_.observed_yaml));
          readiness_.yaml=clean==text(readiness_.expected_yaml)?YamlState::Matched:YamlState::WrongPath;
        }
        readiness_.refresh(received); logMapState(); Q_EMIT changed();
      });
    });
    slot.id=pending.request_id;
  } catch (const std::exception &error) {
    slot.active=false; slot.next=now+std::chrono::seconds(2); readiness_.yaml=YamlState::ServiceMissing;
    RCLCPP_WARN(node_->get_logger(),"Map parameter request failed: %s",error.what());
  }
}
void NavigationClient::pollLifecycle(size_t index,Instant now) {
  auto &slot=life_requests_[index]; auto client=lifecycles_[index];
  if (slot.active && now>=slot.due) {forget(client,slot); readiness_.lifecycleTimeout(index);}
  if (now<slot.next || slot.active) return;
  slot.next=now+std::chrono::seconds(2);
  if (index>0 && !client->service_is_ready()) {readiness_.lifecycle[index]=true; return;}
  slot.active=true; slot.due=now+std::chrono::seconds(2);
  const auto revision=++slot.revision;
  try {
    const auto pending=client->async_send_request(std::make_shared<lifecycle_msgs::srv::GetState::Request>(),
      [this,index,revision](rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedFuture future) {
        const auto response=future.get(); const auto received=SteadyClock::now();
        dispatch([this,index,revision,response,received] {
          auto &slot=life_requests_[index];
          if (!slot.active || revision!=slot.revision) return;
          slot.active=false;
          if (received>slot.due) readiness_.lifecycleTimeout(index);
          else readiness_.lifecycleReply(index,response->current_state.id==lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
        });
      });
    slot.id=pending.request_id;
  } catch (const std::exception &) {slot.active=false; readiness_.lifecycleTimeout(index);}
}
void NavigationClient::pollNoMotion(Instant now) {
  auto &slot=update_request_;
  if (!readiness_.initial_received) {if (slot.active) forget(updates_,slot); return;}
  if (slot.active && now>=slot.due) forget(updates_,slot);
  if (slot.active || now<slot.next || !updates_->service_is_ready()) return;
  slot.active=true; slot.due=now+std::chrono::seconds(2); slot.next=slot.due;
  const auto revision=++slot.revision;
  try {
    const auto pending=updates_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>(),
      [this,revision](rclcpp::Client<std_srvs::srv::Empty>::SharedFuture) {
        dispatch([this,revision] {if (update_request_.revision==revision) update_request_.active=false;});
      });
    slot.id=pending.request_id;
  } catch (const std::exception &) {slot.active=false;}
}
bool NavigationClient::beginStroke(const Point &point) {
  tick();
  if (!route_.begin(point,canDraw())) return false;
  publishRoute(); return true;
}
void NavigationClient::sampleStroke(const Point &point,bool released) {
  if (closing_) return;
  if (!readiness_.ready()) route_.interrupt();
  else route_.sample(point,released);
  publishRoute();
}
void NavigationClient::finishStroke() {
  if (closing_) return;
  if (grid_ && readiness_.ready()) route_.finish(*grid_); else route_.interrupt();
  publishRoute();
}
void NavigationClient::interruptStroke() {
  if (closing_) return;
  route_.interrupt(); publishRoute();
}
void NavigationClient::start() {
  if (closing_) return;
  tick();
  if (!grid_ || !route_.prepare(*grid_,readiness_.ready(),SteadyClock::now())) {Q_EMIT changed(); return;}
  Action::Goal request; request.poses=route_.submitted(); request.behavior_tree.clear();
  for (auto &pose:request.poses) pose.header.stamp=node_->now();
  const auto revision=++goal_revision_;
  rclcpp_action::Client<Action>::SendGoalOptions callbacks;
  callbacks.goal_response_callback=[this,revision](GoalHandle::SharedPtr handle) {
    const auto received=SteadyClock::now();
    dispatch([this,revision,handle,received] {
      if (revision!=goal_revision_ || !route_.unresolved()) return;
      goal_=handle;
      if (route_.accept(handle?uuidText(handle->get_goal_id()):std::string(),received)) sendCancellation();
      Q_EMIT changed();
    });
  };
  callbacks.feedback_callback=[this,revision](GoalHandle::SharedPtr,std::shared_ptr<const Action::Feedback> feedback) {
    dispatch([this,revision,feedback] {if (revision==goal_revision_) {route_.feedback(feedback->number_of_poses_remaining); Q_EMIT changed();}});
  };
  callbacks.result_callback=[this,revision](const GoalHandle::WrappedResult &result) {
    dispatch([this,revision,code=result.code] {
      if (revision!=goal_revision_) return;
      switch (code) {
        case rclcpp_action::ResultCode::SUCCEEDED: terminal(RouteState::Succeeded); break;
        case rclcpp_action::ResultCode::CANCELED: terminal(RouteState::Canceled); break;
        case rclcpp_action::ResultCode::ABORTED: terminal(RouteState::Aborted); break;
        default: route_.loseCommunication(); Q_EMIT changed(); break;
      }
    });
  };
  try {actions_->async_send_goal(request,callbacks);}
  catch (const std::exception &error) {
    route_.loseCommunication(); RCLCPP_ERROR(node_->get_logger(),"Goal submission outcome unknown: %s",error.what());
  }
  Q_EMIT changed();
}
void NavigationClient::stop() {
  if (closing_) return;
  readiness_.action_available=actions_->action_server_is_ready();
  if (route_.requestStop(readiness_.action_available,SteadyClock::now())) sendCancellation();
  Q_EMIT changed();
}
void NavigationClient::sendCancellation() {
  if (!goal_) return;
  const auto revision=goal_revision_,attempt=++cancel_revision_;
  try {
    actions_->async_cancel_goal(goal_,[this,revision,attempt](rclcpp_action::Client<Action>::CancelResponse::SharedPtr response) {
      dispatch([this,revision,attempt,response] {
        if (revision!=goal_revision_ || attempt!=cancel_revision_ || !route_.unresolved()) return;
        bool included=false;
        for (const auto &info:response->goals_canceling)
          if (goal_ && info.goal_id.uuid==goal_->get_goal_id()) included=true;
        route_.cancelReply(response->return_code==0 && included); Q_EMIT changed();
      });
    });
  } catch (const std::exception &) {route_.loseCommunication();}
}
void NavigationClient::terminal(RouteState state) {
  route_.resolve(state); forget(results_,recovery_request_); Q_EMIT changed();
}
void NavigationClient::pollResult() {
  auto &slot=recovery_request_;
  if (slot.active || recovery_exhausted_ || !results_->service_is_ready()) return;
  slot.active=true; const auto revision=++slot.revision,goal_revision=goal_revision_;
  auto request=std::make_shared<ResultService::Request>(); request->goal_id.uuid=goal_->get_goal_id();
  try {
    const auto pending=results_->async_send_request(request,[this,revision,goal_revision](rclcpp::Client<ResultService>::SharedFuture future) {
      const auto response=future.get();
      dispatch([this,revision,goal_revision,response] {
        if (revision!=recovery_request_.revision || goal_revision!=goal_revision_ || !route_.unresolved()) return;
        recovery_request_.active=false;
        using Status=action_msgs::msg::GoalStatus;
        switch (response->status) {
          case Status::STATUS_SUCCEEDED: terminal(RouteState::Succeeded); break;
          case Status::STATUS_CANCELED: terminal(RouteState::Canceled); break;
          case Status::STATUS_ABORTED: terminal(RouteState::Aborted); break;
          case Status::STATUS_UNKNOWN: recovery_exhausted_=true; route_.reportUnknownGoal(); break;
          default: recovery_exhausted_=true; break;
        }
        Q_EMIT changed();
      });
    });
    slot.id=pending.request_id;
  } catch (const std::exception &) {slot.active=false;}
}
void NavigationClient::reset() {
  if (closing_ || !route_.reset()) return;
  ++goal_revision_; ++cancel_revision_; goal_.reset();
  forget(results_,recovery_request_); recovery_exhausted_=false;
  publishRoute(true);
}
void NavigationClient::publishRoute(bool erase) {
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id=settings_.map_frame.toStdString(); marker.header.stamp=node_->now();
  marker.ns="route_marker"; marker.id=0;
  marker.action=erase?visualization_msgs::msg::Marker::DELETE:visualization_msgs::msg::Marker::ADD;
  marker.type=visualization_msgs::msg::Marker::LINE_STRIP; marker.pose.orientation.w=1;
  marker.scale.x=0.03; marker.color.r=marker.color.a=1;
  marker.points=route_.drawing(); for (auto &point:marker.points) point.z+=0.02;
  markers_->publish(marker); Q_EMIT changed();
}
void NavigationClient::cleanupRemoteSession() noexcept {
  try {
    if (!remote_.stopSession()) RCLCPP_ERROR(node_->get_logger(),"Could not confirm remote cleanup for RosEtch session %s",
      remote_.sessionId().toUtf8().constData());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(node_->get_logger(),"Remote cleanup raised an exception: %s",error.what());
  } catch (...) {
    RCLCPP_ERROR(node_->get_logger(),"Remote cleanup raised an unknown exception");
  }
}
void NavigationClient::shutdown() {
  if (shutdown_started_) return;
  shutdown_started_=true;
  closing_=true; pulse_.stop();
  if (route_.unresolved() && goal_) {
    try {actions_->async_cancel_goal(goal_);} catch (const std::exception &) {}
  }
  cleanupRemoteSession();
  executor_.cancel(); if (spin_thread_.joinable()) spin_thread_.join(); executor_.remove_node(node_);
}
}
