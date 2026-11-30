#include "rosetch_rviz/navigation_client.hpp"
#include "rosetch_rviz/control_panel.hpp"
#include "rosetch_rviz/drawing_tool.hpp"
#include "fake_transport.hpp"
#include <QApplication>
#include <QComboBox>
#include <QElapsedTimer>
#include <QFile>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSpinBox>
#include <QTemporaryDir>
#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <csignal>

using namespace rosetch_rviz;
namespace {
using Action=NavigationClient::Action;
using ServerGoal=rclcpp_action::ServerGoalHandle<Action>;
using Estimate=geometry_msgs::msg::PoseWithCovarianceStamped;
using Parameters=rcl_interfaces::srv::GetParameters;
using Lifecycle=lifecycle_msgs::srv::GetState;
using GetResult=NavigationClient::ResultService;
using SendGoal=Action::Impl::SendGoalService;
using Cancel=action_msgs::srv::CancelGoal;

QApplication &application() {
  static int argc=1; static char name[]="integration_tests"; static char *argv[]={name,nullptr};
  static QApplication app(argc,argv); return app;
}
Point point(double x,double y) {Point p; p.x=x; p.y=y; return p;}

class RobotHarness {
public:
  rclcpp::Node::SharedPtr node=std::make_shared<rclcpp::Node>("mentorpi_test_double");
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr maps;
  rclcpp::Publisher<Estimate>::SharedPtr initial,amcl;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr route_markers;
  std::unique_ptr<tf2_ros::TransformBroadcaster> transforms;
  rclcpp::Service<Parameters>::SharedPtr parameters;
  std::array<rclcpp::Service<Lifecycle>::SharedPtr,3> life;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr update;
  rclcpp_action::Server<Action>::SharedPtr actions;
  std::shared_ptr<ServerGoal> active;
  rclcpp::Service<SendGoal>::SharedPtr raw_goals;
  rclcpp::Service<GetResult>::SharedPtr raw_results;
  rclcpp::Service<Cancel>::SharedPtr raw_cancels;
  rclcpp::Publisher<Action::Impl::FeedbackMessage>::SharedPtr raw_feedback;
  rclcpp::Publisher<action_msgs::msg::GoalStatusArray>::SharedPtr raw_status;
  std::vector<std::shared_ptr<rmw_request_id_t>> result_requests;
  unique_identifier_msgs::msg::UUID identity;
  nav_msgs::msg::OccupancyGrid grid;
  visualization_msgs::msg::Marker last_marker;
  Poses received_poses;
  std::string yaml="/home/ubuntu/ros2_ws/src/slam/maps/lab.yaml";
  int yaml_type{4},goal_count{0},cancel_count{0},update_count{0};
  std::array<uint8_t,3> life_state{{3,3,3}};
  bool reject_goal{false},reject_cancel{false},raw{false},broadcast_grid{false},broadcast_tf{true};
  bool confirm_on_update{false};
  std::chrono::milliseconds parameter_delay{0};
  struct Reply {std::shared_ptr<rmw_request_id_t> header; Instant due;};
  std::vector<Reply> parameter_replies;
  Instant last_publication{};
  explicit RobotHarness() {
    executor.add_node(node);
    const auto latch=rclcpp::QoS(1).reliable().transient_local();
    maps=node->create_publisher<nav_msgs::msg::OccupancyGrid>("/map",latch);
    initial=node->create_publisher<Estimate>("/initialpose",10);
    amcl=node->create_publisher<Estimate>("/amcl_pose",rclcpp::QoS(10).best_effort());
    route_markers=node->create_subscription<visualization_msgs::msg::Marker>("/rosetch/route",latch,
      [this](visualization_msgs::msg::Marker::ConstSharedPtr message){last_marker=*message;});
    transforms=std::make_unique<tf2_ros::TransformBroadcaster>(node);
    grid.header.frame_id="map"; grid.info.width=grid.info.height=100; grid.info.resolution=.1F;
    grid.info.origin.orientation.w=1; grid.data.assign(10000,0);
  }
  ~RobotHarness() {executor.remove_node(node);}
  Estimate pose() const {
    Estimate p; p.header.frame_id="map"; p.header.stamp=node->now(); p.pose.pose.orientation.w=1; return p;
  }
  void createLife(size_t i) {
    const std::array<std::string,3> names{{"/bt_navigator/get_state","/amcl/get_state","/map_server/get_state"}};
    life[i]=node->create_service<Lifecycle>(names[i],[this,i](Lifecycle::Request::SharedPtr,Lifecycle::Response::SharedPtr reply) {
      reply->current_state.id=life_state[i];
    });
  }
  void advertise() {
    for (size_t i=0;i<3;++i) createLife(i);
    parameters=node->create_service<Parameters>("/map_server/get_parameters",
      [this](std::shared_ptr<rmw_request_id_t> header,Parameters::Request::SharedPtr request) {
        EXPECT_EQ(request->names,std::vector<std::string>{"yaml_filename"});
        parameter_replies.push_back({header,SteadyClock::now()+parameter_delay});
      });
    if (raw) {
      raw_feedback=node->create_publisher<Action::Impl::FeedbackMessage>("/navigate_through_poses/_action/feedback",10);
      raw_status=node->create_publisher<action_msgs::msg::GoalStatusArray>("/navigate_through_poses/_action/status",rclcpp::QoS(1).transient_local());
      raw_goals=node->create_service<SendGoal>("/navigate_through_poses/_action/send_goal",
        [this](SendGoal::Request::SharedPtr request,SendGoal::Response::SharedPtr response) {
          ++goal_count; identity=request->goal_id; received_poses=request->goal.poses;
          response->accepted=true; response->stamp=node->now();
        });
      raw_results=node->create_service<GetResult>("/navigate_through_poses/_action/get_result",
        [this](std::shared_ptr<rmw_request_id_t> header,GetResult::Request::SharedPtr request) {
          EXPECT_EQ(request->goal_id,identity); result_requests.push_back(header);
        });
      raw_cancels=node->create_service<Cancel>("/navigate_through_poses/_action/cancel_goal",
        [this](Cancel::Request::SharedPtr request,Cancel::Response::SharedPtr response) {
          ++cancel_count; EXPECT_EQ(request->goal_info.goal_id,identity);
          response->return_code=Cancel::Response::ERROR_REJECTED;
        });
    } else {
      actions=rclcpp_action::create_server<Action>(node,"/navigate_through_poses",
        [this](const rclcpp_action::GoalUUID &,std::shared_ptr<const Action::Goal> request) {
          ++goal_count; received_poses=request->poses; EXPECT_TRUE(request->behavior_tree.empty());
          return reject_goal?rclcpp_action::GoalResponse::REJECT:rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },[this](std::shared_ptr<ServerGoal>) {
          ++cancel_count; return reject_cancel?rclcpp_action::CancelResponse::REJECT:rclcpp_action::CancelResponse::ACCEPT;
        },[this](std::shared_ptr<ServerGoal> accepted){active=accepted;});
    }
  }
  void enableNoMotion() {
    update=node->create_service<std_srvs::srv::Empty>("/request_nomotion_update",
      [this](std_srvs::srv::Empty::Request::SharedPtr,std_srvs::srv::Empty::Response::SharedPtr) {
        ++update_count; if (confirm_on_update) amcl->publish(pose());
      });
  }
  void replyResult(size_t index,int8_t outcome) {
    GetResult::Response response; response.status=outcome;
    raw_results->send_response(*result_requests.at(index),response);
  }
  void step() {
    executor.spin_some();
    const auto now=SteadyClock::now();
    for (auto it=parameter_replies.begin();it!=parameter_replies.end();) {
      if (now<it->due) {++it; continue;}
      Parameters::Response response; rcl_interfaces::msg::ParameterValue value;
      value.type=static_cast<uint8_t>(yaml_type); value.string_value=yaml; response.values.push_back(value);
      parameters->send_response(*it->header,response); it=parameter_replies.erase(it);
    }
    if (now-last_publication<std::chrono::milliseconds(40)) return;
    last_publication=now;
    if (broadcast_grid) {grid.header.stamp=node->now(); maps->publish(grid);}
    if (broadcast_tf && broadcast_grid) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.frame_id="map"; transform.child_frame_id="base_footprint";
      transform.header.stamp=node->now(); transform.transform.rotation.w=1; transforms->sendTransform(transform);
    }
  }
};

class Integration : public testing::Test {
protected:
  QTemporaryDir temporary;
  QByteArray old_config,old_log;
  std::shared_ptr<TransportTrace> transport=std::make_shared<TransportTrace>();
  std::unique_ptr<RobotHarness> robot;
  std::shared_ptr<NavigationClient> runtime;
  void SetUp() override {
    application(); old_config=qgetenv("ROSETCH_CONFIG"); old_log=qgetenv("ROS_LOG_DIR");
    qputenv("ROS_LOG_DIR",temporary.filePath("ros-logs").toUtf8());
    const QString path=temporary.filePath("deployment.json");
    QFile file(path); ASSERT_TRUE(file.open(QIODevice::WriteOnly));
    const int domain=qEnvironmentVariableIntValue("ROS_DOMAIN_ID");
    file.write(QJsonDocument(QJsonObject{{"ros_domain_id",domain},{"ssh_endpoint","operator@mentorpi"}}).toJson()); file.close();
    qputenv("ROSETCH_CONFIG",path.toUtf8());
    if (!rclcpp::ok()) rclcpp::init(0,nullptr);
    robot=std::make_unique<RobotHarness>();
    runtime=NavigationClient::acquire(new FakeTransport(transport));
    Credentials c; c.host="mentorpi"; c.user="operator"; c.password="test";
    runtime->connectToRobot(std::move(c));
    ASSERT_TRUE(wait([this]{return !runtime->maps().empty();}));
  }
  void TearDown() override {
    if (robot->active && robot->active->is_active()) {
      robot->active->abort(std::make_shared<Action::Result>());
      wait([this]{return !runtime->route().unresolved();},1000);
    }
    runtime.reset(); robot.reset();
    if (old_config.isNull()) qunsetenv("ROSETCH_CONFIG"); else qputenv("ROSETCH_CONFIG",old_config);
    if (old_log.isNull()) qunsetenv("ROS_LOG_DIR"); else qputenv("ROS_LOG_DIR",old_log);
  }
  bool wait(const std::function<bool()> &condition,int milliseconds=6000) {
    QElapsedTimer elapsed; elapsed.start();
    while (!condition() && elapsed.elapsed()<milliseconds) {
      robot->step(); application().processEvents(); QThread::msleep(1);
    }
    return condition();
  }
  void launch(bool await_complete=true) {
    runtime->selectMap(0); ASSERT_TRUE(runtime->selected());
    robot->advertise(); robot->grid.info.map_load_time=robot->node->now(); robot->broadcast_grid=true;
    if (await_complete) {
      ASSERT_TRUE(wait([this]{return runtime->readiness().phase==StartupPhase::Complete;}));
      ASSERT_TRUE(wait([this]{return robot->initial->get_subscription_count() && robot->amcl->get_subscription_count();}));
    }
  }
  void localize() {
    ASSERT_TRUE(wait([this]{return robot->initial->get_subscription_count() && robot->amcl->get_subscription_count();}));
    robot->initial->publish(robot->pose());
    ASSERT_TRUE(wait([this]{return runtime->readiness().initial_received.has_value();}));
    auto scan_pose=robot->pose(); scan_pose.header.stamp=robot->node->now()-rclcpp::Duration::from_seconds(.1);
    robot->amcl->publish(scan_pose); ASSERT_TRUE(wait([this]{return runtime->canDraw();}));
  }
  void draw() {
    ASSERT_TRUE(runtime->beginStroke(point(.25,.25)));
    runtime->sampleStroke(point(2.25,.25),true); runtime->finishStroke();
    ASSERT_EQ(runtime->route().state(),RouteState::Finalized);
  }
  void submit() {
    runtime->start(); ASSERT_TRUE(wait([this]{return runtime->route().state()==RouteState::Active;}));
  }
};

TEST_F(Integration, LocalizedRoutePublishesOriginalRedMarkerAndSuccessRequiresReset) {
  ASSERT_NO_FATAL_FAILURE(launch()); EXPECT_FALSE(runtime->canDraw());
  ASSERT_NO_FATAL_FAILURE(localize());
  ASSERT_NO_FATAL_FAILURE(draw());
  ASSERT_TRUE(wait([this]{return robot->last_marker.points.size()==2;}));
  const auto &marker=robot->last_marker;
  EXPECT_EQ(marker.ns,"route_marker"); EXPECT_EQ(marker.id,0); EXPECT_EQ(marker.type,marker.LINE_STRIP);
  EXPECT_DOUBLE_EQ(marker.scale.x,.03); EXPECT_FLOAT_EQ(marker.color.r,1); EXPECT_FLOAT_EQ(marker.color.a,1);
  EXPECT_DOUBLE_EQ(marker.points.front().z,.02);
  ASSERT_NO_FATAL_FAILURE(submit()); EXPECT_EQ(robot->goal_count,1);
  ASSERT_GE(robot->received_poses.size(),2u); EXPECT_EQ(robot->received_poses[0].header.frame_id,"map");
  robot->active->succeed(std::make_shared<Action::Result>());
  ASSERT_TRUE(wait([this]{return runtime->route().state()==RouteState::Succeeded;}));
  EXPECT_EQ(runtime->status(),"Route completed! Reset to start again");
  runtime->start(); runtime->stop(); EXPECT_EQ(robot->goal_count,1);
  runtime->reset(); ASSERT_TRUE(wait([this]{return robot->last_marker.action==robot->last_marker.DELETE;}));
  EXPECT_TRUE(runtime->canDraw()); EXPECT_TRUE(runtime->selected());
}
TEST_F(Integration, ParameterResponseSlowerThanTwoSecondsCanVerifyDuringStartup) {
  robot->parameter_delay=std::chrono::milliseconds(2600);
  ASSERT_NO_FATAL_FAILURE(launch()); EXPECT_TRUE(runtime->readiness().mapVerified());
  EXPECT_EQ(runtime->readiness().observed_yaml,robot->yaml);
  ASSERT_NO_FATAL_FAILURE(localize());
}
TEST_F(Integration, MismatchedAndMalformedParameterRepliesExposeActualReason) {
  robot->yaml="/wrong/map.yaml";
  ASSERT_NO_FATAL_FAILURE(launch(false));
  ASSERT_TRUE(wait([this]{return runtime->readiness().yaml==YamlState::WrongPath;}));
  EXPECT_TRUE(runtime->status().contains("/wrong/map.yaml")); EXPECT_TRUE(runtime->diagnostic().contains("/slam/maps/lab.yaml"));
  EXPECT_FALSE(runtime->canDraw());
  robot->yaml_type=0; ASSERT_TRUE(wait([this]{return runtime->readiness().yaml==YamlState::WrongType;}));
  EXPECT_TRUE(runtime->status().contains("not a string"));
  robot->yaml_type=4; robot->yaml="/home/ubuntu/ros2_ws/src/slam/maps/./lab.yaml";
  ASSERT_TRUE(wait([this]{return runtime->readiness().phase==StartupPhase::Complete;}));
  ASSERT_NO_FATAL_FAILURE(localize());
}
TEST_F(Integration, OldMapTimestampIsReportedSeparatelyFromVerifiedYaml) {
  ASSERT_NO_FATAL_FAILURE(launch()); robot->grid.info.map_load_time.sec-=60;
  ASSERT_TRUE(wait([this]{return !runtime->readiness().grid_valid;}));
  EXPECT_EQ(runtime->readiness().yaml,YamlState::Matched); EXPECT_TRUE(runtime->status().contains("timestamp precedes"));
  robot->grid.info.map_load_time=robot->node->now(); ASSERT_TRUE(wait([this]{return runtime->readiness().grid_valid;}));
  ASSERT_NO_FATAL_FAILURE(localize());
}
TEST_F(Integration, ExistingStackRefusesSelectionAndOwnsNoLaunchOrCleanup) {
  robot->advertise(); ASSERT_TRUE(wait([this]{return runtime->readiness().action_available;}));
  runtime->selectMap(0); EXPECT_FALSE(runtime->selected()); EXPECT_TRUE(runtime->status().contains("already running"));
  runtime.reset(); EXPECT_EQ(transport->recorded().size(),2);
}
TEST_F(Integration, AManualEstimateNeedsFreshAmclReceiptAndNoMotionReplyIsNotConfirmation) {
  ASSERT_NO_FATAL_FAILURE(launch()); robot->amcl->publish(robot->pose());
  EXPECT_FALSE(wait([this]{return runtime->canDraw();},200));
  robot->enableNoMotion(); robot->initial->publish(robot->pose());
  ASSERT_TRUE(wait([this]{return robot->update_count>0;})); EXPECT_FALSE(runtime->canDraw());
  robot->amcl->publish(robot->pose()); ASSERT_TRUE(wait([this]{return runtime->canDraw();}));
  robot->initial->publish(robot->pose()); ASSERT_TRUE(wait([this]{return !runtime->readiness().localized;}));
  EXPECT_FALSE(runtime->canDraw()); robot->amcl->publish(robot->pose()); ASSERT_TRUE(wait([this]{return runtime->canDraw();}));
}
TEST_F(Integration, StationaryAmclUsesExistingNoMotionServiceWithoutMovingRobot) {
  ASSERT_NO_FATAL_FAILURE(launch()); robot->confirm_on_update=true; robot->enableNoMotion();
  robot->initial->publish(robot->pose()); ASSERT_TRUE(wait([this]{return runtime->canDraw();}));
  EXPECT_GE(robot->update_count,1); EXPECT_EQ(robot->goal_count,0);
}
TEST_F(Integration, CurrentTransformIsRequiredAndOptionalLifecycleServicesCanDisappear) {
  robot->broadcast_tf=false;
  ASSERT_NO_FATAL_FAILURE(launch());
  robot->initial->publish(robot->pose()); ASSERT_TRUE(wait([this]{return runtime->readiness().initial_received.has_value();}));
  robot->amcl->publish(robot->pose()); ASSERT_TRUE(wait([this]{return runtime->readiness().localized;}));
  EXPECT_FALSE(runtime->canDraw()); robot->broadcast_tf=true; ASSERT_TRUE(wait([this]{return runtime->canDraw();}));
  robot->life_state[1]=2; ASSERT_TRUE(wait([this]{return !runtime->canDraw();}));
  robot->life[1].reset(); ASSERT_TRUE(wait([this]{return runtime->canDraw();}));
}
TEST_F(Integration, StartReprocessesTheDrawingUsingUpdatedGrid) {
  ASSERT_NO_FATAL_FAILURE(launch());
  ASSERT_NO_FATAL_FAILURE(localize());
  ASSERT_NO_FATAL_FAILURE(draw());
  robot->grid.data[202]=100;
  ASSERT_TRUE(wait([this]{return runtime->grid()->data[202]==100;})); runtime->start();
  EXPECT_EQ(runtime->route().state(),RouteState::Invalid); EXPECT_EQ(robot->goal_count,0); EXPECT_TRUE(runtime->route().canReset());
}
TEST_F(Integration, PendingStopAndCancellationAcknowledgementKeepResetLocked) {
  ASSERT_NO_FATAL_FAILURE(launch());
  ASSERT_NO_FATAL_FAILURE(localize());
  ASSERT_NO_FATAL_FAILURE(draw());
  runtime->start(); runtime->stop(); ASSERT_TRUE(wait([this]{return robot->active && robot->active->is_canceling();}));
  EXPECT_EQ(runtime->route().state(),RouteState::Canceling); runtime->reset(); EXPECT_FALSE(runtime->route().canReset());
  robot->active->canceled(std::make_shared<Action::Result>());
  ASSERT_TRUE(wait([this]{return runtime->route().state()==RouteState::Canceled;})); EXPECT_EQ(robot->goal_count,1);
}
TEST_F(Integration, RejectedCancellationCanBeRetriedAndActualSuccessWins) {
  ASSERT_NO_FATAL_FAILURE(launch());
  ASSERT_NO_FATAL_FAILURE(localize());
  ASSERT_NO_FATAL_FAILURE(draw());
  ASSERT_NO_FATAL_FAILURE(submit());
  robot->reject_cancel=true; runtime->stop();
  ASSERT_TRUE(wait([this]{return runtime->route().state()==RouteState::CancelRejected;})); EXPECT_FALSE(runtime->route().canReset());
  robot->reject_cancel=false; runtime->stop(); ASSERT_TRUE(wait([this]{return robot->active->is_canceling();}));
  robot->active->succeed(std::make_shared<Action::Result>());
  ASSERT_TRUE(wait([this]{return runtime->route().state()==RouteState::Succeeded;}));
}
TEST_F(Integration, GoalRejectionRequiresResetAndDoesNotReplay) {
  ASSERT_NO_FATAL_FAILURE(launch());
  ASSERT_NO_FATAL_FAILURE(localize());
  ASSERT_NO_FATAL_FAILURE(draw());
  robot->reject_goal=true; runtime->start();
  ASSERT_TRUE(wait([this]{return runtime->route().state()==RouteState::Rejected;}));
  runtime->start(); EXPECT_EQ(robot->goal_count,1); EXPECT_TRUE(runtime->route().canReset());
}
class PointerTool : public DrawingTool {
public:
  void press(double x,double y) {input(Pointer::Press,point(x,y),true);}
  void move(double x,double y) {input(Pointer::Move,point(x,y),true);}
  void release(double x,double y) {input(Pointer::Release,point(x,y),false);}
  void failedProjection() {input(Pointer::Move,std::nullopt,true);}
};
TEST_F(Integration, InterruptedPointerStrokeCannotJoinAnotherStrokeOrSubmit) {
  ASSERT_NO_FATAL_FAILURE(launch());
  ASSERT_NO_FATAL_FAILURE(localize());
  PointerTool tool; tool.onInitialize(); tool.press(.25,.25); tool.move(1.25,.25);
  tool.press(2.25,.25); tool.move(3.25,.25); tool.release(3.25,.25);
  EXPECT_EQ(runtime->route().state(),RouteState::Invalid); ASSERT_EQ(runtime->route().drawing().size(),2u);
  EXPECT_DOUBLE_EQ(runtime->route().drawing().back().x,1.25); runtime->start(); EXPECT_EQ(robot->goal_count,0);
  runtime->reset(); tool.press(.25,.25); tool.failedProjection(); tool.release(2.25,.25);
  EXPECT_EQ(runtime->route().state(),RouteState::Invalid);
}
TEST_F(Integration, PanelAndExportedPluginsShareRuntimeAndKeepButtonsEnabledAfterSelection) {
  pluginlib::ClassLoader<rviz_common::Panel> panels("rviz_common","rviz_common::Panel");
  auto panel=panels.createSharedInstance("rosetch_rviz/ControlPanel"); panel->onInitialize();
  EXPECT_EQ(panel->findChild<QLineEdit *>("pi_host")->text(),"mentorpi");
  EXPECT_EQ(panel->findChild<QLineEdit *>("pi_user")->text(),"operator");
  auto *password=panel->findChild<QLineEdit *>("pi_password"); EXPECT_EQ(password->echoMode(),QLineEdit::Password);
  EXPECT_TRUE(password->text().isEmpty());
  for (const char *name:{"start","stop","reset"}) EXPECT_FALSE(panel->findChild<QPushButton *>(name)->isEnabled());
  password->setText("test"); panel->findChild<QPushButton *>("connect")->click(); EXPECT_TRUE(password->text().isEmpty());
  ASSERT_TRUE(wait([this]{return !runtime->maps().empty();}));
  ASSERT_NO_FATAL_FAILURE(launch());
  for (const char *name:{"start","stop","reset"}) EXPECT_TRUE(panel->findChild<QPushButton *>(name)->isEnabled());
  EXPECT_FALSE(panel->findChild<QPushButton *>("connect")->isEnabled());
  panel->findChild<QPushButton *>("start")->click(); EXPECT_EQ(robot->goal_count,0);
  pluginlib::ClassLoader<rviz_common::Tool> tools("rviz_common","rviz_common::Tool");
  auto tool=tools.createSharedInstance("rosetch_rviz/DrawingTool");
  auto *drawing=dynamic_cast<DrawingTool *>(tool.get());
  ASSERT_NE(drawing,nullptr);
  drawing->onInitialize(); EXPECT_EQ(tool->getName(),"Draw Route");
}
TEST_F(Integration, WatchdogRecoveryUsesOneLongPollAndRetainedUuidWithoutResubmission) {
  robot->raw=true;
  ASSERT_NO_FATAL_FAILURE(launch());
  ASSERT_NO_FATAL_FAILURE(localize());
  ASSERT_NO_FATAL_FAILURE(draw());
  ASSERT_NO_FATAL_FAILURE(submit()); ASSERT_TRUE(wait([this]{return robot->result_requests.size()==1;}));
  runtime->stop();
  ASSERT_TRUE(wait([this]{return runtime->route().state()==RouteState::CancelRejected;}));
  EXPECT_FALSE(wait([this]{return robot->result_requests.size()>1;},2300));
  const auto id=runtime->route().goalId(); robot->life[0].reset();
  ASSERT_TRUE(wait([this]{return runtime->readiness().communication_lost;},9000));
  EXPECT_EQ(runtime->route().state(),RouteState::Unknown); EXPECT_FALSE(runtime->route().canReset());
  robot->createLife(0); ASSERT_TRUE(wait([this]{return robot->result_requests.size()==2;}));
  EXPECT_FALSE(wait([this]{return robot->result_requests.size()>2;},2400)); EXPECT_EQ(runtime->route().goalId(),id);
  robot->life[0].reset();
  ASSERT_TRUE(wait([this]{return runtime->readiness().communication_lost;},9000));
  robot->createLife(0); ASSERT_TRUE(wait([this]{return robot->result_requests.size()==3;}));
  robot->replyResult(1,action_msgs::msg::GoalStatus::STATUS_SUCCEEDED);
  EXPECT_FALSE(wait([this]{return runtime->route().state()==RouteState::Succeeded;},200));
  robot->replyResult(2,action_msgs::msg::GoalStatus::STATUS_SUCCEEDED);
  ASSERT_TRUE(wait([this]{return runtime->route().state()==RouteState::Succeeded;})); EXPECT_EQ(robot->goal_count,1);
}
TEST_F(Integration, UnknownGoalRecoveryExplainsReloadAndKeepsEditingLocked) {
  robot->raw=true;
  ASSERT_NO_FATAL_FAILURE(launch());
  ASSERT_NO_FATAL_FAILURE(localize());
  ASSERT_NO_FATAL_FAILURE(draw());
  ASSERT_NO_FATAL_FAILURE(submit());
  robot->life[0].reset(); ASSERT_TRUE(wait([this]{return runtime->readiness().communication_lost;},9000));
  robot->createLife(0); ASSERT_TRUE(wait([this]{return robot->result_requests.size()==2;}));
  robot->replyResult(1,action_msgs::msg::GoalStatus::STATUS_UNKNOWN);
  ASSERT_TRUE(wait([this]{return runtime->status().contains("Terminate and reload");}));
  runtime->reset(); runtime->start(); EXPECT_EQ(runtime->route().state(),RouteState::Unknown); EXPECT_EQ(robot->goal_count,1);
  robot->replyResult(0,action_msgs::msg::GoalStatus::STATUS_ABORTED);
  ASSERT_TRUE(wait([this]{return runtime->route().state()==RouteState::Aborted;}));
}
TEST_F(Integration, SigintCleansOwnedSessionBeforeQtExitWhilePluginsRetainRuntime) {
  ASSERT_NO_FATAL_FAILURE(launch());
  ASSERT_EQ(transport->recorded().size(),3);
  transport->cleanup_delay_ms=150;
  ASSERT_EQ(std::raise(SIGINT),0);
  QElapsedTimer elapsed; elapsed.start();
  // Do not process Qt events: ROS shutdown must clean the remote session even
  // while the GUI and its plugins still retain the runtime.
  while (transport->recorded().size()<4 && elapsed.elapsed()<3000) QThread::msleep(1);
  EXPECT_EQ(transport->recorded().size(),4);
  // Overlap GUI shutdown with the still-pending signal-thread cleanup.
  runtime->shutdown();
  EXPECT_EQ(transport->recorded().size(),4);
  elapsed.restart();
  while (rclcpp::ok() && elapsed.elapsed()<3000) QThread::msleep(1);
  EXPECT_FALSE(rclcpp::ok());
}
TEST_F(Integration, ApplicationExitCleansOwnedSessionExactlyOnceWhilePluginsRetainRuntime) {
  ASSERT_NO_FATAL_FAILURE(launch());
  ASSERT_TRUE(QMetaObject::invokeMethod(&application(),"aboutToQuit",Qt::DirectConnection));
  EXPECT_EQ(transport->recorded().size(),4); runtime->shutdown(); EXPECT_EQ(transport->recorded().size(),4);
  EXPECT_FALSE(runtime->canConnect()); EXPECT_FALSE(runtime->beginStroke(point(1,1)));
}
TEST_F(Integration, StartupDeadlineLogsSpecificYamlFailureAndStaysFailedAfterLateRecovery) {
  robot->yaml="/maps/unexpected.yaml";
  ASSERT_NO_FATAL_FAILURE(launch(false));
  ASSERT_TRUE(wait([this]{return runtime->readiness().phase==StartupPhase::Failed;},32000));
  EXPECT_TRUE(runtime->status().startsWith("ERROR: Map failed to load"));
  EXPECT_TRUE(runtime->status().contains("/maps/unexpected.yaml"));
  robot->yaml="/home/ubuntu/ros2_ws/src/slam/maps/lab.yaml";
  EXPECT_FALSE(wait([this]{return runtime->canDraw();},250));
  EXPECT_FALSE(runtime->canConnect()); EXPECT_TRUE(runtime->selected());
  ControlPanel panel; panel.onInitialize();
  for (const char *name:{"start","stop","reset"}) EXPECT_TRUE(panel.findChild<QPushButton *>(name)->isEnabled());
}
}
