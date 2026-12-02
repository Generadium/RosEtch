#include <gtest/gtest.h>
#include "rosetch_rviz/config.hpp"
#include "rosetch_rviz/route_model.hpp"
#include "rosetch_rviz/remote_commands.hpp"
#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <cmath>
#include <limits>
using namespace rosetch_rviz;
namespace {
Point point(double x, double y) { Point p; p.x=x; p.y=y; return p; }
nav_msgs::msg::OccupancyGrid grid() {
  nav_msgs::msg::OccupancyGrid m; m.header.frame_id="map"; m.info.width=20; m.info.height=20; m.info.resolution=0.25; m.info.origin.orientation.w=1; m.data.assign(400,0); return m;
}
}
TEST(Config, ValidDefaultsAndEndpoint) {
  auto c=Config::parse("{}",0); EXPECT_EQ(c.container,"MentorPi"); EXPECT_EQ(c.username,"ubuntu");
  c=Config::parse(R"({"ssh_endpoint":" pi.local ","ssh_port":2222})",0); EXPECT_EQ(c.host,"pi.local"); EXPECT_TRUE(c.username.isEmpty()); EXPECT_EQ(c.ssh_port,2222);
}
TEST(Config, RejectsMalformedAndInvalidValues) {
  for (auto json : {"", "[]", "null", "{", R"({"ssh_port":0})", R"({"ssh_port":65536})", R"({"ssh_port":22.5})", R"({"need_compile":"false"})", R"({"map_topic":"map"})", R"({"map_frame":" "})", R"({"setup_files":[]})", R"({"container_exec":["docker",""]})", R"({"lifecycle_services":["/one"]})", R"({"remote_environment":{"PATH":"/tmp"}})", R"({"remote_environment":{"HOST":false}})", R"({"ssh_endpoint":"@pi"})", R"({"ssh_endpoint":"u@"})", R"({"ssh_endpoint":"-x@host"})", R"({"ssh_identity_file":""})"}) EXPECT_THROW(Config::parse(json,0), std::runtime_error) << json;
  EXPECT_THROW(Config::parse(R"({"ros_domain_id":1})",0),std::runtime_error);
  EXPECT_EQ(Config::parse(R"({"ros_domain_id":232,"ignored":1,"stop_in_container":false})",232).ros_domain_id,232);
}
TEST(Remote, QuotingAndDiscoveryProtocol) {
  EXPECT_EQ(shellQuote("a'b $x"),"'a'\"'\"'b $x'");
  auto maps=parseMaps("setup banner\nROSETCH_MAPS=[{\"name\":\"lab west\",\"yaml\":\"/maps/lab west.yaml\"},{\"name\":\"bad\",\"yaml\":\"relative.yaml\"}]\nnoise\n");
  ASSERT_EQ(maps.size(),1); EXPECT_EQ(maps[0].yaml,"/maps/lab west.yaml");
  EXPECT_THROW(parseMaps("noise"),std::runtime_error);
  EXPECT_THROW(parseMaps("ROSETCH_MAPS={}\n"),std::runtime_error);
}
TEST(Remote, ExactCleanupConfirmation) {
  EXPECT_TRUE(cleanupConfirmed(0,"banner\nROSETCH_STOPPED=abc\nnoise","abc"));
  for (auto output : {"ROSETCH_STOPPED=abc", "prefixROSETCH_STOPPED=abc\n", "ROSETCH_STOPPED=abcd\n", "ROSETCH_STOPPED=abc\r\n"}) EXPECT_FALSE(cleanupConfirmed(0,output,"abc"));
  EXPECT_FALSE(cleanupConfirmed(1,"ROSETCH_STOPPED=abc\n","abc"));
}
TEST(Route, ResamplingAndHeadings) {
  auto m=grid(); auto r=RouteProcessor::process({point(.125,.125),point(1.325,.125)},m);
  ASSERT_TRUE(r) << r.error; ASSERT_EQ(r.poses.size(),4u);
  EXPECT_NEAR(r.poses[1].pose.position.x,.525,1e-12);
  EXPECT_NEAR(r.poses.back().pose.position.x,1.325,1e-12);
  for (const auto &p:r.poses) { EXPECT_DOUBLE_EQ(p.pose.orientation.w,1); EXPECT_DOUBLE_EQ(p.pose.orientation.z,0); }
}
TEST(Route, RdpFiniteSegmentAndStrictTolerance) {
  auto m=grid();
  auto straight=RouteProcessor::process({point(.125,.125),point(.625,.225),point(1.125,.125)},m);
  ASSERT_TRUE(straight); EXPECT_EQ(straight.poses.size(),3u);
  auto bend=RouteProcessor::process({point(.125,.125),point(.625,.226),point(1.125,.125)},m);
  ASSERT_TRUE(bend); EXPECT_EQ(bend.poses.size(),5u);
  auto backtrack=RouteProcessor::process({point(1,.125),point(.125,.125),point(1.5,.125)},m); ASSERT_TRUE(backtrack); EXPECT_LT(backtrack.poses[2].pose.position.x,1);
}
TEST(Route, RejectsInvalidOriginalAndEndpoints) {
  auto m=grid(); EXPECT_FALSE(RouteProcessor::process({point(-.1,.1),point(1,.1)},m));
  EXPECT_FALSE(RouteProcessor::process({point(.1,.1),point(5,.1)},m));
  EXPECT_FALSE(RouteProcessor::process({point(.1,.1),point(1,.1)},m,false));
  EXPECT_FALSE(RouteProcessor::process({point(.1,.1),point(.1,.1)},m));
  EXPECT_FALSE(RouteProcessor::process({point(.1,.1),point(std::numeric_limits<double>::infinity(),1)},m));
  m.data[0]=100; EXPECT_FALSE(RouteProcessor::process({point(.1,.1),point(1,.1)},m));
}
TEST(Route, OccupiedCrossingsAllowedAndWaypointsRemoved) {
  auto m=grid(); m.data[2]=100;
  auto r=RouteProcessor::process({point(.125,.125),point(1.125,.125)},m);
  ASSERT_TRUE(r) << r.error; ASSERT_EQ(r.poses.size(),2u); EXPECT_DOUBLE_EQ(r.poses.back().pose.position.x,1.125);
  m.data[1]=-1; EXPECT_FALSE(RouteProcessor::process({point(.125,.125),point(1.125,.125)},m));
}
TEST(Route, SimplificationShortcutRechecked) {
  auto m=grid(); m.info.resolution=.025; m.info.width=200; m.info.height=200; m.data.assign(40000,0);
  m.data[4*200+20]=-1;
  EXPECT_FALSE(RouteProcessor::process({point(.1,.1125),point(.5,.21),point(.9,.1125)},m));
}
TEST(Route, CornerAndGridBoundarySupercover) {
  auto m=grid(); m.info.resolution=1;
  m.data[1]=-1; EXPECT_FALSE(RouteProcessor::process({point(.5,.5),point(1.5,1.5)},m));
  m=grid(); m.info.resolution=1; m.data[20]=-1;
  auto r=RouteProcessor::process({point(std::nextafter(2.0,0.0),1.25),point(std::nextafter(2.0,0.0),1.75)},m);
  EXPECT_TRUE(r) << r.error;
  m.data[21]=-1; EXPECT_FALSE(RouteProcessor::process({point(2,1.25),point(2,1.75)},m));
}
TEST(Route, RotatedOriginAndNormalizedHeadings) {
  auto m=grid(); m.info.origin.position.x=10; m.info.origin.position.y=10;
  m.info.origin.orientation.z=std::sqrt(.5); m.info.origin.orientation.w=std::sqrt(.5);
  auto r=RouteProcessor::process({point(9.875,10.125),point(9.875,11.125)},m);
  ASSERT_TRUE(r) << r.error;
  for(auto &p:r.poses) { EXPECT_NEAR(p.pose.orientation.z,std::sqrt(.5),1e-10); EXPECT_NEAR(p.pose.orientation.w,std::sqrt(.5),1e-10); }
}
TEST(Model, SamplingReleaseAndReset) {
  RouteModel model; model.ready=true; ASSERT_TRUE(model.begin(point(.125,.125)));
  model.sample(point(.13,.125)); EXPECT_EQ(model.drawing.size(),1u);
  model.sample(point(.625,.125)); EXPECT_EQ(model.drawing.size(),2u);
  model.release(point(.625,.125),grid()); EXPECT_EQ(model.drawing.size(),3u); EXPECT_EQ(model.execution.state,RouteState::Finalized);
  EXPECT_FALSE(model.begin(point(.125,.125))); EXPECT_TRUE(model.reset()); EXPECT_TRUE(model.drawing.empty());
}
TEST(Model, InterruptionRequiresResetAndStartRevalidates) {
  RouteModel model; model.ready=true; model.begin(point(.125,.125)); model.sample(point(.625,.125)); model.ready=false;
  model.release(point(1.125,.125),grid()); EXPECT_EQ(model.execution.state,RouteState::Invalid); EXPECT_FALSE(model.canDraw()); EXPECT_TRUE(model.reset());
  model.ready=true; model.begin(point(.125,.125)); model.release(point(1.125,.125),grid());
  auto m=grid(); m.data[0]=100; EXPECT_FALSE(model.revalidate(m)); EXPECT_EQ(model.execution.state,RouteState::Invalid);
}
TEST(State, AcceptanceDeadlineAndLateResolution) {
  NavigationState state; auto t=SteadyClock::now(); state.state=RouteState::Finalized; ASSERT_TRUE(state.submit(t));
  EXPECT_FALSE(state.canReset()); state.tick(t+std::chrono::seconds(10)); EXPECT_EQ(state.state,RouteState::Unknown);
  state.accepted(true); EXPECT_EQ(state.state,RouteState::Unknown); state.terminal(action_msgs::msg::GoalStatus::STATUS_SUCCEEDED); EXPECT_EQ(state.state,RouteState::Succeeded); EXPECT_TRUE(state.canReset());
}
TEST(State, MissingGoalHandlePromptsRestartAfterRecoveryWindow) {
  NavigationState state; const auto t=SteadyClock::now(); state.state=RouteState::Finalized; ASSERT_TRUE(state.submit(t));
  state.tick(t+std::chrono::seconds(10)); ASSERT_EQ(state.state,RouteState::Unknown);
  EXPECT_EQ(state.status(t+std::chrono::seconds(39)),"Execution unknown");
  EXPECT_NE(state.status(t+std::chrono::seconds(40)).find("restart RosEtch"),std::string::npos);
  EXPECT_FALSE(state.canReset()); EXPECT_FALSE(state.submit(t+std::chrono::seconds(40)));
  state.accepted(true);
  EXPECT_EQ(state.status(t+std::chrono::seconds(41)),"Execution unknown");
  EXPECT_FALSE(state.canReset());
  state.terminal(action_msgs::msg::GoalStatus::STATUS_SUCCEEDED); EXPECT_TRUE(state.canReset());
}
TEST(State, MissingHandleCanStillResolveThroughLateRejection) {
  NavigationState state; const auto t=SteadyClock::now(); state.state=RouteState::Finalized; ASSERT_TRUE(state.submit(t));
  state.tick(t+std::chrono::seconds(40)); ASSERT_EQ(state.state,RouteState::Unknown);
  state.accepted(false); EXPECT_EQ(state.state,RouteState::Rejected); EXPECT_TRUE(state.canReset());
}
TEST(State, PendingStopAndCancelNeedsTerminalResult) {
  NavigationState state; auto t=SteadyClock::now(); state.state=RouteState::Finalized; state.submit(t);
  EXPECT_FALSE(state.stop(t,false,true)); EXPECT_TRUE(state.cancel_requested); state.accepted(true); EXPECT_TRUE(state.stop(t,true,true));
  state.cancelReply(action_msgs::srv::CancelGoal::Response::ERROR_NONE); EXPECT_EQ(state.state,RouteState::Canceling); EXPECT_FALSE(state.canReset());
  state.tick(t+std::chrono::seconds(10)); EXPECT_EQ(state.state,RouteState::Unknown);
  state.terminal(action_msgs::msg::GoalStatus::STATUS_CANCELED); EXPECT_TRUE(state.canReset());
}
TEST(State, RejectedCancellationRetryAndUnknownGoalRecovery) {
  NavigationState state; auto t=SteadyClock::now(); state.state=RouteState::Active; EXPECT_TRUE(state.stop(t,true,true));
  state.cancelReply(action_msgs::srv::CancelGoal::Response::ERROR_REJECTED); EXPECT_EQ(state.state,RouteState::CancelRejected); EXPECT_FALSE(state.canReset());
  EXPECT_TRUE(state.stop(t,true,true)); state.cancelReply(action_msgs::srv::CancelGoal::Response::ERROR_GOAL_TERMINATED); EXPECT_EQ(state.state,RouteState::Unknown);
  state.cancelReply(action_msgs::srv::CancelGoal::Response::ERROR_UNKNOWN_GOAL_ID); EXPECT_EQ(state.state,RouteState::Unknown); EXPECT_FALSE(state.canReset());
  state.terminal(action_msgs::msg::GoalStatus::STATUS_ABORTED); EXPECT_TRUE(state.canReset());
}
TEST(State, ActiveStopAttemptsCancellationDuringDiscoveryLoss) {
  NavigationState state; state.state=RouteState::Active;
  EXPECT_TRUE(state.stop(SteadyClock::now(),true,false));
  state.state=RouteState::Unknown;
  EXPECT_FALSE(state.stop(SteadyClock::now(),true,false));
}
