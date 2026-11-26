#include "rosetch_rviz/navigation_client.hpp"
#include "fake_ssh_worker.hpp"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <QThread>
#include <functional>
#include <gtest/gtest.h>
#include <tf2_ros/transform_broadcaster.h>

namespace rosetch_rviz {
namespace {
using State = RouteModel::State;
using Action = NavigationClient::Action;
using ServerHandle = rclcpp_action::ServerGoalHandle<Action>;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Lifecycle = lifecycle_msgs::srv::GetState;
using Parameters = rcl_interfaces::srv::GetParameters;

QCoreApplication *application() {
  static int argc = 1;
  static char name[] = "runtime_tests";
  static char *argv[] = {name, nullptr};
  static QCoreApplication app(argc, argv);
  return &app;
}

class RuntimeTest : public testing::Test {
protected:
  QTemporaryDir temporary;
  QByteArray old_path, old_config;
  std::shared_ptr<NavigationClient> runtime;
  rclcpp::Node::SharedPtr robot;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  rclcpp_action::Server<Action>::SharedPtr server;
  std::shared_ptr<ServerHandle> goal;
  std::vector<rclcpp::Service<Lifecycle>::SharedPtr> lifecycle;
  rclcpp::Service<Parameters>::SharedPtr parameters;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr maps;
  rclcpp::Publisher<Pose>::SharedPtr initial, amcl;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr
      marker_subscription;
  std::unique_ptr<tf2_ros::TransformBroadcaster> transforms;
  nav_msgs::msg::OccupancyGrid map;
  std::string yaml_path{"/maps/room.yaml"};
  bool publish_map{false}, publish_tf{true}, reject{false};
  int marker_action{-1};

  void write(const QString &path, const QByteArray &contents) {
    QFile file(path);
    ASSERT_TRUE(file.open(QIODevice::WriteOnly));
    ASSERT_EQ(file.write(contents), contents.size());
  }
  void SetUp() override {
    application();
    old_path = qgetenv("PATH");
    old_config = qgetenv("ROSETCH_CONFIG");
    qputenv("PATH", temporary.path().toUtf8() + ":" + old_path);
    qputenv("ROSETCH_CONFIG", (temporary.path() + "/deployment.json").toUtf8());
    qputenv("ROS_LOG_DIR", (temporary.path() + "/logs").toUtf8());
    const int domain = qEnvironmentVariableIntValue("ROS_DOMAIN_ID");
    QJsonObject deployment{{"ssh_endpoint", "test@fake-robot"},
                           {"ros_domain_id", domain}};
    write(temporary.path() + "/deployment.json",
          QJsonDocument(deployment).toJson());
    write(temporary.path() + "/ssh", R"PY(#!/usr/bin/python3
import sys
if 'python3 -c' in sys.argv[-1]:
    print('ROSETCH_MAPS=[{"name":"room","yaml_path":"/maps/room.yaml"}]')
)PY");
    ASSERT_TRUE(QFile::setPermissions(temporary.path() + "/ssh",
                                      QFile::ReadOwner | QFile::WriteOwner |
                                          QFile::ExeOwner));
    if (!rclcpp::ok())
      rclcpp::init(0, nullptr);
    robot = std::make_shared<rclcpp::Node>("rosetch_fake_robot");
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(robot);
    for (const auto &name : {"/bt_navigator/get_state", "/amcl/get_state",
                             "/map_server/get_state"})
      lifecycle.push_back(robot->create_service<Lifecycle>(
          name, [](Lifecycle::Request::SharedPtr,
                   Lifecycle::Response::SharedPtr response) {
            response->current_state.id = 3;
          }));
    parameters = robot->create_service<Parameters>(
        "/map_server/get_parameters",
        [this](Parameters::Request::SharedPtr request,
               Parameters::Response::SharedPtr response) {
          EXPECT_EQ(request->names, std::vector<std::string>{"yaml_filename"});
          rcl_interfaces::msg::ParameterValue value;
          value.type = 4;
          value.string_value = yaml_path;
          response->values.push_back(value);
        });
    server = rclcpp_action::create_server<Action>(
        robot, "/navigate_through_poses",
        [this](const rclcpp_action::GoalUUID &,
               std::shared_ptr<const Action::Goal>) {
          return reject ? rclcpp_action::GoalResponse::REJECT
                        : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](std::shared_ptr<ServerHandle>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](std::shared_ptr<ServerHandle> handle) { goal = handle; });
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    maps =
        robot->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", latched);
    initial = robot->create_publisher<Pose>("/initialpose", 10);
    amcl = robot->create_publisher<Pose>("/amcl_pose", 10);
    marker_subscription =
        robot->create_subscription<visualization_msgs::msg::Marker>(
            "/rosetch/route", latched,
            [this](visualization_msgs::msg::Marker::ConstSharedPtr marker) {
              EXPECT_EQ(marker->ns, "route_marker");
              EXPECT_EQ(marker->id, 0);
              marker_action = marker->action;
            });
    transforms = std::make_unique<tf2_ros::TransformBroadcaster>(robot);
    map.header.frame_id = "map";
    map.info.width = map.info.height = 100;
    map.info.resolution = .1F;
    map.info.origin.orientation.w = 1;
    map.data.assign(10000, 0);
    runtime = NavigationClient::acquire(new FakeSshWorker);
    runtime->connectToRobot("fake-robot", 22, "test", "test");
    ASSERT_TRUE(waitFor([this] { return !runtime->maps().empty(); }));
    runtime->selectMap(0);
    map.info.map_load_time = robot->now();
    publish_map = true;
  }
  void TearDown() override {
    if (goal && goal->is_active())
      goal->abort(std::make_shared<Action::Result>());
    if (runtime)
      waitFor([this] { return !runtime->model().unresolved(); }, 1000);
    runtime.reset();
    if (executor && robot)
      executor->remove_node(robot);
    qputenv("PATH", old_path);
    qputenv("ROSETCH_CONFIG", old_config);
  }
  bool waitFor(const std::function<bool()> &predicate,
               int milliseconds = 6000) {
    QElapsedTimer timer, publish_timer;
    timer.start();
    publish_timer.start();
    while (!predicate() && timer.elapsed() < milliseconds) {
      if (publish_timer.elapsed() > 40) {
        if (publish_map) {
          map.header.stamp = robot->now();
          maps->publish(map);
        }
        if (publish_tf) {
          geometry_msgs::msg::TransformStamped transform;
          transform.header.frame_id = "map";
          transform.child_frame_id = "base_footprint";
          transform.header.stamp = robot->now();
          transform.transform.rotation.w = 1;
          transforms->sendTransform(transform);
        }
        publish_timer.restart();
      }
      executor->spin_some();
      application()->processEvents();
      QThread::msleep(1);
    }
    return predicate();
  }
  void localize() {
    ASSERT_TRUE(waitFor([this] {
      return runtime->model().server_available && runtime->map() &&
             initial->get_subscription_count() &&
             amcl->get_subscription_count() &&
             runtime->status().contains("Set the initial pose");
    }));
    Pose pose;
    pose.header.frame_id = "map";
    pose.pose.pose.orientation.w = 1;
    pose.header.stamp = robot->now();
    initial->publish(pose);
    ASSERT_TRUE(waitFor(
        [this] { return runtime->status().contains("Waiting for AMCL"); }));
    pose.header.stamp = robot->now();
    amcl->publish(pose);
    ASSERT_TRUE(waitFor([this] { return runtime->model().ready; }));
  }
  void draw() {
    auto &m = runtime->model();
    geometry_msgs::msg::Point start, end;
    start.x = start.y = end.y = .15;
    end.x = 2.15;
    ASSERT_TRUE(m.beginDrawing(start));
    m.appendPoint(end, true);
    m.finishDrawing(*runtime->map());
    ASSERT_TRUE(m.canStart());
    runtime->routeChanged();
  }
};

TEST_F(RuntimeTest, ManualLocalizationThenOneGoalAndSuccessReset) {
  EXPECT_FALSE(runtime->model().ready);
  EXPECT_FALSE(runtime->model().canDraw());
  localize();
  draw();
  runtime->start();
  ASSERT_TRUE(waitFor(
      [this] { return goal && runtime->model().state == State::Active; }));
  EXPECT_TRUE(goal->get_goal()->behavior_tree.empty());
  ASSERT_GE(goal->get_goal()->poses.size(), 2U);
  EXPECT_EQ(goal->get_goal()->poses.front().header.frame_id, "map");
  EXPECT_FALSE(runtime->model().goal_id.empty());
  EXPECT_FALSE(runtime->model().canReset());
  goal->succeed(std::make_shared<Action::Result>());
  ASSERT_TRUE(
      waitFor([this] { return runtime->model().state == State::Succeeded; }));
  EXPECT_EQ(runtime->status(), "Route completed! Reset to start again.");
  EXPECT_FALSE(runtime->model().drawing.empty());
  runtime->reset();
  ASSERT_TRUE(waitFor([this] {
    return marker_action == visualization_msgs::msg::Marker::DELETE;
  }));
  EXPECT_EQ(runtime->model().state, State::Empty);
  EXPECT_TRUE(runtime->model().goal_id.empty());
  EXPECT_EQ(runtime->model().selected_map, "room");
}
TEST_F(RuntimeTest, CancellationAcknowledgementWaitsForTerminalCanceled) {
  localize();
  draw();
  runtime->start();
  ASSERT_TRUE(waitFor(
      [this] { return goal && runtime->model().state == State::Active; }));
  runtime->stop();
  ASSERT_TRUE(waitFor([this] { return goal->is_canceling(); }));
  EXPECT_EQ(runtime->model().state, State::Canceling);
  runtime->reset();
  EXPECT_EQ(runtime->model().state, State::Canceling);
  goal->canceled(std::make_shared<Action::Result>());
  ASSERT_TRUE(
      waitFor([this] { return runtime->model().state == State::Canceled; }));
  EXPECT_TRUE(runtime->model().canReset());
  EXPECT_FALSE(runtime->model().canStart());
}
TEST_F(RuntimeTest, RejectedGoalCannotBeResubmittedWithoutReset) {
  localize();
  draw();
  reject = true;
  runtime->start();
  ASSERT_TRUE(
      waitFor([this] { return runtime->model().state == State::Rejected; }));
  EXPECT_TRUE(runtime->model().canReset());
  EXPECT_FALSE(runtime->model().canStart());
  EXPECT_FALSE(runtime->model().submitted.empty());
}
TEST_F(RuntimeTest, WrongMapIdentityBlocksDrawingUntilVerified) {
  yaml_path = "/maps/wrong.yaml";
  ASSERT_TRUE(waitFor(
      [this] { return runtime->map() && runtime->model().server_available; }));
  EXPECT_FALSE(runtime->model().canDraw());
  yaml_path = "/maps/room.yaml";
  localize();
  EXPECT_TRUE(runtime->model().canDraw());
}
TEST_F(RuntimeTest, ThreeMissedLifecycleRepliesRetainActiveGoal) {
  localize();
  draw();
  runtime->start();
  ASSERT_TRUE(waitFor(
      [this] { return goal && runtime->model().state == State::Active; }));
  auto identity = runtime->model().goal_id;
  lifecycle.front().reset();
  ASSERT_TRUE(waitFor(
      [this] { return runtime->model().state == State::Unknown; }, 9000));
  EXPECT_EQ(runtime->model().goal_id, identity);
  EXPECT_FALSE(runtime->model().canReset());
  EXPECT_FALSE(runtime->model().canStart());
  lifecycle.front() = robot->create_service<Lifecycle>(
      "/bt_navigator/get_state", [](Lifecycle::Request::SharedPtr,
                                    Lifecycle::Response::SharedPtr response) {
        response->current_state.id = 3;
      });
  goal->succeed(std::make_shared<Action::Result>());
  ASSERT_TRUE(
      waitFor([this] { return runtime->model().state == State::Succeeded; }));
}
} // namespace
} // namespace rosetch_rviz
