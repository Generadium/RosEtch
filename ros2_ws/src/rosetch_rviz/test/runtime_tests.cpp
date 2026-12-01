#include <gtest/gtest.h>
#include "rosetch_rviz/navigation_client.hpp"
#include <QCoreApplication>
#include <tf2_ros/transform_broadcaster.h>
#include <lifecycle_msgs/msg/state.hpp>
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
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pub, amcl_pub;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr marker_sub;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster;
  rclcpp::TimerBase::SharedPtr timer;
  nav_msgs::msg::OccupancyGrid map;
  std::atomic<bool> correct_yaml{true}, valid_tf{true}, reject_goal{false}, reject_cancel{false};
  std::atomic<int> accepted_count{0}, cancel_count{0}, parameter_count{0}, acceptance_delay_ms{0};
  std::mutex mutex;
  std::shared_ptr<ServerHandle> handle;
  Action::Goal goal;
  visualization_msgs::msg::Marker marker;
  bool marker_received=false;
  Config config;
  explicit FakeRobot(Config c):config(std::move(c)) {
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
    server=rclcpp_action::create_server<Action>(node,config.navigation_action.toStdString(),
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
  void bringup(bool localize=true) {
    ASSERT_TRUE(client->selectMap("/maps/test.yaml")); client->startupFinished(true);
    robot=std::make_unique<FakeRobot>(config);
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
