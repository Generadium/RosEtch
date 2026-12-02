#include <gtest/gtest.h>
#include "rosetch_rviz/navigation_client.hpp"
#include "rosetch_rviz/runtime.hpp"
#include <QCoreApplication>
#include <QTemporaryFile>
#include <tf2_ros/transform_broadcaster.h>
#include <lifecycle_msgs/msg/state.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <atomic>
#include <limits>
#include <unistd.h>
using namespace rosetch_rviz;
namespace {
bool waitFor(const std::function<bool()> &condition, double seconds = 5) {
  const auto deadline = SteadyClock::now() + std::chrono::duration<double>(seconds);
  while (SteadyClock::now() < deadline) {
    QCoreApplication::processEvents();
    if (condition()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  QCoreApplication::processEvents(); return condition();
}
void pump(double seconds) { waitFor([] { return false; }, seconds); }
// Keep the ordinary action result unanswered so only RosEtch's explicit
// recovery request can resolve execution, including replies delayed past 2 s.
class DeferredAction {
public:
  using Action = NavigationClient::Action;
  using SendGoal = Action::Impl::SendGoalService;
  using GetResult = NavigationClient::ResultService;
  using Cancel = action_msgs::srv::CancelGoal;
  std::atomic<int> cancel_code{Cancel::Response::ERROR_GOAL_TERMINATED};
  std::mutex mutex;
  std::vector<std::pair<rmw_request_id_t,rclcpp_action::GoalUUID>> result_requests;
  rclcpp_action::GoalUUID goal_id{};
  rclcpp::Service<SendGoal>::SharedPtr goals;
  rclcpp::Service<Cancel>::SharedPtr cancels;
  rclcpp::Service<GetResult>::SharedPtr results;
  rclcpp::Publisher<Action::Impl::FeedbackMessage>::SharedPtr feedback;
  rclcpp::Publisher<action_msgs::msg::GoalStatusArray>::SharedPtr status;
  DeferredAction(const rclcpp::Node::SharedPtr &node, const Config &config) {
    const auto prefix=config.navigation_action.toStdString()+"/_action/";
    feedback=node->create_publisher<Action::Impl::FeedbackMessage>(prefix+"feedback",rclcpp::QoS(10));
    status=node->create_publisher<action_msgs::msg::GoalStatusArray>(prefix+"status",rclcpp::QoS(1).reliable().transient_local());
    goals=node->create_service<SendGoal>(prefix+"send_goal",
      [this,node](SendGoal::Request::SharedPtr request, SendGoal::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex); goal_id=request->goal_id.uuid;
        response->accepted=true; response->stamp=node->now();
      });
    cancels=node->create_service<Cancel>(prefix+"cancel_goal",
      [this](Cancel::Request::SharedPtr, Cancel::Response::SharedPtr response) { response->return_code=cancel_code; });
    results=node->create_service<GetResult>(prefix+"get_result",
      [this](std::shared_ptr<rmw_request_id_t> header, GetResult::Request::SharedPtr request) {
        std::lock_guard<std::mutex> lock(mutex); result_requests.emplace_back(*header,request->goal_id.uuid);
      });
  }
  std::size_t resultCount() { std::lock_guard<std::mutex> lock(mutex); return result_requests.size(); }
  void reply(std::size_t index, int status) {
    rmw_request_id_t header;
    { std::lock_guard<std::mutex> lock(mutex); header=result_requests.at(index).first; EXPECT_EQ(result_requests.at(index).second,goal_id); }
    GetResult::Response response; response.status=status; results->send_response(header,response);
  }
};
struct RobotOptions { bool publish_tf=true, deferred_action=false; };
class FakeRobot {
public:
  using Action = NavigationClient::Action;
  using ServerHandle = rclcpp_action::ServerGoalHandle<Action>;
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread thread;
  std::array<rclcpp::Service<lifecycle_msgs::srv::GetState>::SharedPtr,3> services;
  std::array<std::atomic<bool>,3> active{{true,true,true}};
  rclcpp::Service<rcl_interfaces::srv::GetParameters>::SharedPtr parameters;
  rclcpp_action::Server<Action>::SharedPtr server;
  std::unique_ptr<DeferredAction> deferred_action;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pub, amcl_pub;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr marker_sub;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster;
  rclcpp::TimerBase::SharedPtr timer;
  nav_msgs::msg::OccupancyGrid map;
  std::atomic<bool> correct_yaml{true}, valid_tf{true}, publish_tf{true}, reject_goal{false}, reject_cancel{false};
  std::atomic<int> accepted_count{0}, cancel_count{0}, parameter_count{0}, acceptance_delay_ms{0};
  std::mutex mutex;
  std::shared_ptr<ServerHandle> handle;
  Action::Goal goal;
  visualization_msgs::msg::Marker marker;
  bool marker_received=false;
  Config config;
  explicit FakeRobot(Config c, RobotOptions options={}):config(std::move(c)) {
    publish_tf=options.publish_tf;
    rclcpp::NodeOptions opts; opts.use_global_arguments(false);
    node=std::make_shared<rclcpp::Node>("fake_mentorpi",opts);
    map_pub=node->create_publisher<nav_msgs::msg::OccupancyGrid>(config.map_topic.toStdString(),rclcpp::QoS(1).reliable().transient_local());
    initial_pub=node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(config.initial_pose_topic.toStdString(),rclcpp::QoS(5).reliable());
    amcl_pub=node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(config.amcl_pose_topic.toStdString(),rclcpp::QoS(10).best_effort());
    marker_sub=node->create_subscription<visualization_msgs::msg::Marker>(config.marker_topic.toStdString(),rclcpp::QoS(1).reliable().transient_local(),[this](visualization_msgs::msg::Marker::SharedPtr m) { std::lock_guard<std::mutex> lock(mutex); marker=*m; marker_received=true; });
    parameters=node->create_service<rcl_interfaces::srv::GetParameters>(config.map_parameters_service.toStdString(),
      [this](rcl_interfaces::srv::GetParameters::Request::SharedPtr request,rcl_interfaces::srv::GetParameters::Response::SharedPtr response) {
        ++parameter_count; EXPECT_EQ(request->names,std::vector<std::string>{"yaml_filename"});
        rcl_interfaces::msg::ParameterValue value; value.type=rcl_interfaces::msg::ParameterType::PARAMETER_STRING; value.string_value=correct_yaml ? "/maps/../maps/test.yaml" : "/maps/wrong.yaml"; response->values={value};
      });
    for (int i=0;i<3;++i) restoreLifecycle(i);
    if (options.deferred_action) deferred_action=std::make_unique<DeferredAction>(node,config);
    else server=rclcpp_action::create_server<Action>(node,config.navigation_action.toStdString(),
      [this](const rclcpp_action::GoalUUID &,std::shared_ptr<const Action::Goal>) {
        std::this_thread::sleep_for(std::chrono::milliseconds(acceptance_delay_ms.load()));
        return reject_goal ? rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<ServerHandle>) { ++cancel_count; return reject_cancel ? rclcpp_action::CancelResponse::REJECT : rclcpp_action::CancelResponse::ACCEPT; },
      [this](std::shared_ptr<ServerHandle> h) { std::lock_guard<std::mutex> lock(mutex); handle=h; goal=*h->get_goal(); ++accepted_count; });
    broadcaster=std::make_unique<tf2_ros::TransformBroadcaster>(node);
    map.header.frame_id=config.map_frame.toStdString(); map.info.width=20; map.info.height=20; map.info.resolution=.25;
    map.info.origin.orientation.w=1; map.info.map_load_time=node->now(); map.data.assign(400,0); map_pub->publish(map);
    // Broadcaster uses the standard /tf name; explicitly publish the configured stream for remap tests.
    tf_pub_=node->create_publisher<tf2_msgs::msg::TFMessage>(config.tf_topic.toStdString(),rclcpp::QoS(100));
    timer=node->create_wall_timer(std::chrono::milliseconds(50),[this] {
      if (!publish_tf) return;
      geometry_msgs::msg::TransformStamped tf; tf.header.frame_id=config.map_frame.toStdString(); tf.child_frame_id=config.base_frame.toStdString();
      tf.header.stamp=node->now(); tf.transform.rotation.w=valid_tf ? 1 : 2;
      tf2_msgs::msg::TFMessage message; message.transforms={tf}; tf_pub_->publish(message);
    });
    executor.add_node(node); thread=std::thread([this] { executor.spin(); });
  }
  ~FakeRobot() { executor.cancel(); if(thread.joinable())thread.join(); }
  void restoreLifecycle(int i) {
    services[i]=node->create_service<lifecycle_msgs::srv::GetState>(config.lifecycle_services[i].toStdString(),
      [this,i](lifecycle_msgs::srv::GetState::Request::SharedPtr,lifecycle_msgs::srv::GetState::Response::SharedPtr response) { response->current_state.id=active[i] ? lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE : lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE; });
  }
  geometry_msgs::msg::PoseWithCovarianceStamped pose(double offset=0) {
    geometry_msgs::msg::PoseWithCovarianceStamped p; p.header.frame_id=config.map_frame.toStdString(); p.header.stamp=node->now()+rclcpp::Duration::from_seconds(offset); p.pose.pose.orientation.w=1; return p;
  }
  void localize() { initial_pub->publish(pose()); pump(.1); amcl_pub->publish(pose(-1)); }
  void finish(bool canceled=false) {
    std::shared_ptr<ServerHandle> h; { std::lock_guard<std::mutex> lock(mutex); h=handle; }
    if (!h) return;
    if(canceled)h->canceled(std::make_shared<Action::Result>()); else h->succeed(std::make_shared<Action::Result>());
  }
private:
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
};
class RuntimeTest : public ::testing::Test {
protected:
  Config config;
  RouteModel model;
  std::unique_ptr<NavigationClient> client;
  std::unique_ptr<FakeRobot> robot;
  static void SetUpTestSuite() {
    static int argc=1; static char name[]="rosetch_runtime_tests"; static char *argv[]={name,nullptr};
    if(!QCoreApplication::instance())new QCoreApplication(argc,argv);
    qputenv("ROS_DOMAIN_ID",QByteArray::number(100+(getpid()%100)));
    const char *args[]={"test","--ros-args","-r","__node:=incorrect_global_name","-r","/map:=/incorrect_global_map"};
    rclcpp::init(6,args);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override {
    static int count=0; const auto prefix=QString("/rosetch_test_%1").arg(++count);
    config.map_topic=prefix+"/map"; config.marker_topic=prefix+"/route"; config.initial_pose_topic=prefix+"/initialpose"; config.amcl_pose_topic=prefix+"/amcl_pose";
    config.navigation_action=prefix+"/navigate_through_poses"; config.map_parameters_service=prefix+"/get_parameters"; config.amcl_update_service=prefix+"/nomotion";
    config.lifecycle_services=QStringList{prefix+"/bt/get_state",prefix+"/amcl/get_state",prefix+"/map_server/get_state"};
    config.tf_topic=prefix+"/tf"; config.tf_static_topic=prefix+"/tf_static";
    client=std::make_unique<NavigationClient>(config,model);
  }
  void TearDown() override { client.reset(); robot.reset(); QCoreApplication::processEvents(); }
  void bringup(bool localize=true, RobotOptions options={}) {
    ASSERT_TRUE(client->selectMap("/maps/test.yaml")); client->startupFinished(true);
    robot=std::make_unique<FakeRobot>(config,options);
    ASSERT_TRUE(waitFor([this]{return client->status().contains("Set initial pose");},8)) << client->status().toStdString();
    if(localize){robot->localize(); ASSERT_TRUE(waitFor([this]{return model.ready;}));}
  }
  void draw() {
    Point a,b; a.x=.125;a.y=.125;b.x=1.125;b.y=.125;
    ASSERT_TRUE(model.begin(a)); model.release(b,*client->map()); ASSERT_EQ(model.execution.state,RouteState::Finalized);
  }
};
}
TEST(PoseValidation, RejectsWrongFrameNonfiniteAndNonunitOrientation) {
  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.frame_id="map"; pose.pose.pose.orientation.w=1;
  EXPECT_TRUE(rosetch_rviz::NavigationClient::validPose(pose,"map"));
  pose.header.frame_id="odom"; EXPECT_FALSE(rosetch_rviz::NavigationClient::validPose(pose,"map"));
  pose.header.frame_id="map"; pose.pose.covariance[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(rosetch_rviz::NavigationClient::validPose(pose,"map"));
  pose.pose.covariance[0]=1e6; EXPECT_TRUE(rosetch_rviz::NavigationClient::validPose(pose,"map"));
  pose.pose.pose.orientation.w=2; EXPECT_FALSE(rosetch_rviz::NavigationClient::validPose(pose,"map"));
}
TEST_F(RuntimeTest, ReadinessLocalizationMapAndMarkerLifecycle) {
  EXPECT_STREQ(client->node()->get_name(),"rosetch_client"); EXPECT_FALSE(model.canDraw());
  bringup(false); ASSERT_FALSE(model.ready);
  robot->initial_pub->publish(robot->pose()); pump(.1); robot->amcl_pub->publish(robot->pose(11)); pump(.2); EXPECT_FALSE(model.ready);
  robot->amcl_pub->publish(robot->pose(-1)); ASSERT_TRUE(waitFor([this]{return model.ready;}));
  draw();
  ASSERT_TRUE(waitFor([this]{std::lock_guard<std::mutex> lock(robot->mutex);return robot->marker_received && robot->marker.action==visualization_msgs::msg::Marker::ADD;}));
  { std::lock_guard<std::mutex> lock(robot->mutex); EXPECT_EQ(robot->marker.ns,"route_marker"); EXPECT_EQ(robot->marker.id,0); EXPECT_DOUBLE_EQ(robot->marker.scale.x,.03); EXPECT_FLOAT_EQ(robot->marker.color.r,1); EXPECT_FLOAT_EQ(robot->marker.color.a,1); EXPECT_NEAR(robot->marker.points[0].z,.02,1e-12); }
  client->reset(); EXPECT_TRUE(model.drawing.empty());
  ASSERT_TRUE(waitFor([this]{std::lock_guard<std::mutex> lock(robot->mutex);return robot->marker.action==visualization_msgs::msg::Marker::DELETE;}));
  EXPECT_EQ(model.selected_yaml,"/maps/test.yaml"); EXPECT_TRUE(model.ready);
  robot->initial_pub->publish(robot->pose()); ASSERT_TRUE(waitFor([this]{return !model.ready;}));
}
TEST_F(RuntimeTest, StartupCompletesBeforeLocalizationSuppliesTransform) {
  bringup(false, {false,false});
  EXPECT_FALSE(client->failed()); EXPECT_FALSE(model.ready);
  // Localization is accepted before TF exists, and remains latched afterward.
  robot->localize(); pump(.3); EXPECT_FALSE(model.ready);
  EXPECT_TRUE(client->status().contains("TF"));
  robot->publish_tf=true; ASSERT_TRUE(waitFor([this]{return model.ready;}));
}
TEST_F(RuntimeTest, SubmissionUsesOneSnapshotAndCompletionRequiresReset) {
  bringup(); draw(); client->start(); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Active;}));
  { std::lock_guard<std::mutex> lock(robot->mutex); EXPECT_TRUE(robot->goal.behavior_tree.empty()); ASSERT_GE(robot->goal.poses.size(),2u); for (const auto &p:robot->goal.poses){EXPECT_EQ(p.header.frame_id,"map");EXPECT_GT(p.header.stamp.sec,0);} }
  client->start(); client->reset(); EXPECT_EQ(robot->accepted_count,1); EXPECT_EQ(model.execution.state,RouteState::Active);
  robot->finish(); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Succeeded;}));
  EXPECT_EQ(client->status(),"Route completed! Reset to start again"); client->start(); client->stop(); EXPECT_EQ(robot->accepted_count,1); EXPECT_EQ(robot->cancel_count,0);
  client->reset(); EXPECT_EQ(model.execution.state,RouteState::Empty); EXPECT_TRUE(model.submitted.empty());
}
TEST_F(RuntimeTest, StartRevalidatesLatestOccupancyGrid) {
  bringup(); draw(); robot->map.data[0]=100; robot->map_pub->publish(robot->map);
  ASSERT_TRUE(waitFor([this]{return client->map()->data[0]==100;})); client->start(); pump(.1);
  EXPECT_EQ(robot->accepted_count,0); EXPECT_EQ(model.execution.state,RouteState::Invalid);
}
TEST_F(RuntimeTest, StopBeforeAcceptanceAndConfirmedCancellation) {
  bringup(); draw(); robot->acceptance_delay_ms=300; client->start(); EXPECT_EQ(model.execution.state,RouteState::Pending); client->stop();
  ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Canceling && robot->cancel_count==1;}));
  client->reset(); EXPECT_EQ(model.execution.state,RouteState::Canceling);
  robot->finish(true); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Canceled;})); client->reset(); EXPECT_EQ(model.execution.state,RouteState::Empty);
}
TEST_F(RuntimeTest, RejectedCancellationCanRetry) {
  bringup(); draw(); client->start(); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Active;})); robot->reject_cancel=true; client->stop();
  ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::CancelRejected;})); client->reset(); EXPECT_EQ(model.execution.state,RouteState::CancelRejected);
  robot->reject_cancel=false; client->stop(); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Canceling && robot->cancel_count==2;}));
  robot->finish(true); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Canceled;}));
}
TEST_F(RuntimeTest, CancelErrorsRecoverRetainedUuidAndWaitForTerminalResult) {
  bringup(true, {true,true});
  using Cancel = action_msgs::srv::CancelGoal::Response;
  for (int code : {Cancel::ERROR_GOAL_TERMINATED,Cancel::ERROR_UNKNOWN_GOAL_ID}) {
    SCOPED_TRACE(code);
    auto &action=*robot->deferred_action; action.cancel_code=code;
    const auto previous=action.resultCount();
    draw(); client->start(); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Active;}));
    ASSERT_TRUE(waitFor([&]{return action.resultCount()==previous+1;}));
    client->stop(); ASSERT_TRUE(waitFor([&]{return action.resultCount()==previous+2;}));
    EXPECT_EQ(model.execution.state,RouteState::Unknown); client->reset(); EXPECT_EQ(model.execution.state,RouteState::Unknown);
    pump(2.3); EXPECT_EQ(action.resultCount(),previous+2);
    action.reply(previous+1,action_msgs::msg::GoalStatus::STATUS_SUCCEEDED);
    ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Succeeded;}));
    client->reset(); EXPECT_EQ(model.execution.state,RouteState::Empty);
  }
}
TEST_F(RuntimeTest, ForgottenGoalResultPromptsRestartAndKeepsResetLocked) {
  bringup(true, {true,true}); draw(); client->start();
  ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Active;}));
  auto &action=*robot->deferred_action; ASSERT_TRUE(waitFor([&]{return action.resultCount()==1;}));
  client->stop(); ASSERT_TRUE(waitFor([&]{return action.resultCount()==2;}));
  action.reply(1,action_msgs::msg::GoalStatus::STATUS_UNKNOWN);
  ASSERT_TRUE(waitFor([this]{return client->status().contains("restart RosEtch");}));
  client->reset(); client->start(); EXPECT_EQ(model.execution.state,RouteState::Unknown);
  EXPECT_FALSE(model.submitted.empty()); EXPECT_FALSE(model.drawing.empty());
}
TEST_F(RuntimeTest, RejectedSubmissionCanReset) {
  bringup(); draw(); robot->reject_goal=true; client->start(); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Rejected;})); client->reset(); EXPECT_EQ(model.execution.state,RouteState::Empty);
}
TEST_F(RuntimeTest, LifecycleInactivityAndServiceLossDoNotGrantReadiness) {
  bringup(); robot->active[1]=false; ASSERT_TRUE(waitFor([this]{return !model.ready;},5));
  robot->services[1].reset(); pump(3); EXPECT_FALSE(model.ready);
  robot->active[1]=true; robot->restoreLifecycle(1); ASSERT_TRUE(waitFor([this]{return model.ready;},5));
  robot->correct_yaml=false; ASSERT_TRUE(waitFor([this]{return !model.ready;},5));
  robot->correct_yaml=true; ASSERT_TRUE(waitFor([this]{return model.ready;},5));
}
TEST_F(RuntimeTest, WatchdogKeepsExecutionUnknownUntilTerminalResult) {
  bringup(); draw(); client->start(); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Active;}));
  robot->services[0].reset(); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Unknown;},9));
  client->reset(); EXPECT_EQ(model.execution.state,RouteState::Unknown);
  robot->restoreLifecycle(0); ASSERT_TRUE(waitFor([this]{return model.ready;},5));
  pump(2.5); EXPECT_EQ(model.execution.state,RouteState::Unknown);
  robot->finish(); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Succeeded;}));
}
TEST_F(RuntimeTest, LocalizationReceiptWindowExpiresAndCanBeRestarted) {
  bringup(false); robot->initial_pub->publish(robot->pose(-20)); pump(10.2); robot->amcl_pub->publish(robot->pose()); pump(.2); EXPECT_FALSE(model.ready);
  robot->localize(); ASSERT_TRUE(waitFor([this]{return model.ready;}));
}
TEST_F(RuntimeTest, ExistingNavigationInterfaceRefusesSelection) {
  robot=std::make_unique<FakeRobot>(config);
  ASSERT_TRUE(waitFor([this]{return client->node()->count_publishers(config.map_topic.toStdString())>0;})); pump(.3);
  EXPECT_FALSE(client->selectMap("/maps/test.yaml")); EXPECT_FALSE(client->startupRequested()); EXPECT_TRUE(client->status().contains("Reboot"));
}
TEST_F(RuntimeTest, UnknownNavigationBlocksConnectionWithoutRecovery) {
  robot=std::make_unique<FakeRobot>(config);
  ASSERT_TRUE(waitFor([this]{return client->node()->count_publishers(config.map_topic.toStdString())>0;})); pump(.3);
  std::optional<bool> clear;
  QObject::connect(client.get(),&NavigationClient::previousNavigationChecked,client.get(),[&](bool value){clear=value;});
  client->checkPreviousNavigation(false);
  ASSERT_TRUE(clear.has_value()); EXPECT_FALSE(*clear); EXPECT_TRUE(client->status().contains("Reboot"));
  EXPECT_FALSE(client->startupRequested()); EXPECT_FALSE(model.ready);
}
TEST_F(RuntimeTest, RecoveredSessionWaitsForPreviousInterfacesToDisappear) {
  robot=std::make_unique<FakeRobot>(config);
  ASSERT_TRUE(waitFor([this]{return client->node()->count_publishers(config.map_topic.toStdString())>0;})); pump(.3);
  std::optional<bool> clear;
  QObject::connect(client.get(),&NavigationClient::previousNavigationChecked,client.get(),[&](bool value){clear=value;});
  client->checkPreviousNavigation(true); EXPECT_FALSE(clear.has_value());
  EXPECT_FALSE(client->selectMap("/maps/test.yaml"));
  robot.reset(); ASSERT_TRUE(waitFor([&]{return clear.has_value();},8)); ASSERT_TRUE(*clear);
  EXPECT_TRUE(client->selectMap("/maps/test.yaml"));
}
TEST_F(RuntimeTest, RecoveryInterfaceWaitHasBoundedDeadline) {
  robot=std::make_unique<FakeRobot>(config);
  ASSERT_TRUE(waitFor([this]{return client->node()->count_publishers(config.map_topic.toStdString())>0;})); pump(.3);
  std::optional<bool> clear;
  QObject::connect(client.get(),&NavigationClient::previousNavigationChecked,client.get(),[&](bool value){clear=value;});
  client->checkPreviousNavigation(true);
  ASSERT_TRUE(waitFor([&]{return clear.has_value();},17)); EXPECT_FALSE(*clear);
  EXPECT_TRUE(client->status().contains("Reboot")); EXPECT_FALSE(client->selectMap("/maps/test.yaml"));
}
TEST_F(RuntimeTest, LateAcceptanceAndTerminalResultResolveTimedOutSubmission) {
  bringup(); draw(); robot->acceptance_delay_ms=11000; client->start();
  ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Unknown;},12));
  client->reset(); client->start(); EXPECT_EQ(model.execution.state,RouteState::Unknown); EXPECT_FALSE(model.submitted.empty());
  ASSERT_TRUE(waitFor([this]{return robot->accepted_count==1;},8));
  robot->finish(); ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Succeeded;},6));
  client->reset(); EXPECT_EQ(model.execution.state,RouteState::Empty);
}
TEST_F(RuntimeTest, ImmediateDestructionDoesNotLoseExecutorCancellation) {
  client.reset();
  for (int i=0;i<10;++i) {
    RouteModel transient_model;
    auto transient=std::make_unique<NavigationClient>(config,transient_model);
    transient.reset();
  }
}
TEST_F(RuntimeTest, RuntimeShutdownRejectsGoalsWhileRosContextRemainsAlive) {
  client.reset();
  QTemporaryFile deployment; ASSERT_TRUE(deployment.open());
  deployment.write(QByteArray("{\"ros_domain_id\":")+qgetenv("ROS_DOMAIN_ID")+"}"); deployment.flush();
  qputenv("ROSETCH_CONFIG",deployment.fileName().toUtf8());
  auto runtime=Runtime::acquire();
  ASSERT_TRUE(runtime->initialization_error.isEmpty()) << runtime->initialization_error.toStdString();
  ASSERT_TRUE(runtime->navigation->selectMap("/maps/test.yaml")); runtime->navigation->startupFinished(true);
  auto fake=std::make_unique<FakeRobot>(runtime->config);
  ASSERT_TRUE(waitFor([&]{return runtime->navigation->status().contains("Set initial pose");},8));
  fake->localize(); ASSERT_TRUE(waitFor([&]{return runtime->route.ready;}));
  Point a,b; a.x=.125;a.y=.125;b.x=1.125;b.y=.125;
  ASSERT_TRUE(runtime->route.begin(a)); runtime->route.release(b,*runtime->navigation->map());
  ASSERT_EQ(runtime->route.execution.state,RouteState::Finalized);
  // Match ROS's signal-thread shutdown, without shutting down the context.
  std::thread signal_thread([runtime]{runtime->shutdown();}); signal_thread.join();
  EXPECT_TRUE(rclcpp::ok());
  EXPECT_TRUE(runtime->navigation->stopping());
  runtime->navigation->refresh(); runtime->navigation->start(); runtime->navigation->reset();
  pump(.3);
  EXPECT_EQ(fake->accepted_count,0);
  EXPECT_FALSE(runtime->route.ready);
  EXPECT_TRUE(runtime->route.submitted.empty());
  EXPECT_EQ(runtime->route.execution.state,RouteState::Finalized);
  EXPECT_EQ(runtime->status(),"Shutting down");
}
TEST_F(RuntimeTest, ShutdownDuringRevalidationPreventsGoalAdmission) {
  bringup(); draw();
  bool requested=false;
  QObject::connect(&model,&RouteModel::changed,client.get(),[&] {
    if (requested) return;
    requested=true;
    std::thread signal_thread([this]{client->shutdown();}); signal_thread.join();
  });
  client->start(); pump(.2);
  EXPECT_TRUE(requested);
  EXPECT_EQ(robot->accepted_count,0);
  EXPECT_TRUE(model.submitted.empty());
  EXPECT_FALSE(model.ready);
}
TEST_F(RuntimeTest, ShutdownPreventsFurtherDrawingAndReadinessRefresh) {
  bringup();
  Point a,b; a.x=.125;a.y=.125;b.x=1.125;b.y=.125;
  ASSERT_TRUE(model.begin(a));
  std::thread signal_thread([this]{client->shutdown();}); signal_thread.join();
  // Reject input even before the queued GUI shutdown notification runs.
  model.sample(b); model.release(b,*client->map());
  EXPECT_EQ(model.drawing.size(),1u);
  EXPECT_FALSE(model.revalidate(*client->map()));
  client->refresh(); pump(.2);
  EXPECT_FALSE(model.ready);
  EXPECT_FALSE(model.canDraw());
  EXPECT_EQ(model.execution.state,RouteState::Drawing);
}
TEST_F(RuntimeTest, ShutdownCancelsActiveGoal) {
  bringup(); draw(); client->start();
  ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Active;}));
  std::thread signal_thread([this]{client->shutdown();}); signal_thread.join();
  ASSERT_TRUE(waitFor([this] {
    std::lock_guard<std::mutex> lock(robot->mutex);
    return robot->cancel_count==1 && robot->handle && robot->handle->is_canceling();
  }));
  robot->finish(true);
  ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Canceled;}));
  EXPECT_FALSE(model.ready);
}
TEST_F(RuntimeTest, ShutdownCancelsGoalAcceptedAfterShutdown) {
  bringup(); draw(); robot->acceptance_delay_ms=300;
  client->start(); ASSERT_EQ(model.execution.state,RouteState::Pending);
  client->shutdown();
  ASSERT_TRUE(waitFor([this] {
    std::lock_guard<std::mutex> lock(robot->mutex);
    return robot->accepted_count==1 && robot->cancel_count==1 && robot->handle && robot->handle->is_canceling();
  }));
  robot->finish(true);
  ASSERT_TRUE(waitFor([this]{return model.execution.state==RouteState::Canceled;}));
  EXPECT_FALSE(model.ready);
}
