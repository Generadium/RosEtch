#include "rosetch_rviz/navigation_state.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

using namespace rosetch_rviz;
namespace {
Point point(double x,double y,double z=0) {Point p; p.x=x; p.y=y; p.z=z; return p;}
nav_msgs::msg::OccupancyGrid map(unsigned size=30,float scale=1) {
  nav_msgs::msg::OccupancyGrid m;
  m.header.frame_id="map"; m.info.width=m.info.height=size; m.info.resolution=scale;
  m.info.origin.orientation.w=1; m.data.resize(size*size,0); m.info.map_load_time.sec=101;
  return m;
}
void setCell(nav_msgs::msg::OccupancyGrid &grid,unsigned x,unsigned y,int8_t value) {
  grid.data.at(y*grid.info.width+x)=value;
}
geometry_msgs::msg::PoseWithCovarianceStamped estimate(int seconds=101) {
  geometry_msgs::msg::PoseWithCovarianceStamped p;
  p.header.frame_id="map"; p.header.stamp.sec=seconds; p.pose.pose.orientation.w=1; return p;
}
RouteModel finalized() {
  RouteModel r; r.begin(point(.25,.25),true); r.sample(point(3.25,.25),true); r.finish(map()); return r;
}
NavigationState loaded(Instant now) {
  NavigationState s; s.select("/maps/lab.yaml",100000000000LL,now);
  s.yaml=YamlState::Matched; s.receiveGrid(map()); s.action_available=true;
  s.lifecycle.fill(true); s.transform_valid=true; s.refresh(now); return s;
}
TEST(Geometry, EqualSubdivisionsAndPerSegmentHeadings) {
  auto result=RouteProcessor::generate({point(.25,.25),point(1.5,.25),point(1.5,1)},map());
  ASSERT_TRUE(result)<<result.error;
  ASSERT_EQ(result.poses.size(),6u);
  EXPECT_DOUBLE_EQ(result.poses[1].pose.position.x,.25+1.25/3);
  EXPECT_DOUBLE_EQ(result.poses[4].pose.position.y,.625);
  EXPECT_DOUBLE_EQ(result.poses.back().pose.position.y,1);
  for (const auto &pose:result.poses) {
    const auto &q=pose.pose.orientation;
    EXPECT_NEAR(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w,1,1e-14);
    EXPECT_EQ(pose.header.frame_id,"map");
  }
  EXPECT_NEAR(result.poses.back().pose.orientation.z,std::sqrt(.5),1e-14);
}
TEST(Geometry, SimplificationStrictToleranceTiesAndFiniteSegments) {
  auto equal=RouteProcessor::generate({point(1,0),point(1.25,.1),point(1.5,0)},map());
  ASSERT_TRUE(equal); EXPECT_EQ(equal.poses.size(),2u);
  auto greater=RouteProcessor::generate({point(1,0),point(1.25,std::nextafter(.1,1.)),point(1.5,0)},map());
  ASSERT_TRUE(greater); EXPECT_EQ(greater.poses.size(),3u);
  auto tied=RouteProcessor::generate({point(2,2),point(2.2,2.11),point(2.3,2.11),point(2.5,2)},map());
  ASSERT_TRUE(tied); ASSERT_EQ(tied.poses.size(),3u); EXPECT_DOUBLE_EQ(tied.poses[1].pose.position.x,2.2);
  auto backtrack=RouteProcessor::generate({point(2,2),point(3,2),point(2.5,2)},map());
  ASSERT_TRUE(backtrack); ASSERT_EQ(backtrack.poses.size(),4u);
  EXPECT_DOUBLE_EQ(backtrack.poses[2].pose.position.x,3);
}
TEST(Geometry, RejectsInvalidCoordinatesGridAndProjection) {
  const auto grid=map();
  for (const auto &stroke:std::vector<std::vector<Point>>{{},{point(1,1)},
      {point(1,1),point(1,1)},{point(1,1),point(-.1,1)},
      {point(1,1),point(30,1)},{point(1,1),point(INFINITY,1)},
      {point(1,1),point(2,1,NAN)}}) EXPECT_FALSE(RouteProcessor::generate(stroke,grid));
  EXPECT_FALSE(RouteProcessor::generate({point(1,1),point(2,1)},grid,true));
  auto broken=grid; broken.data.pop_back(); EXPECT_FALSE(RouteProcessor::validGrid(broken));
  broken=grid; broken.info.resolution=0; EXPECT_FALSE(RouteProcessor::validGrid(broken));
  broken=grid; broken.info.origin.orientation.w=0; EXPECT_FALSE(RouteProcessor::validGrid(broken));
  broken=grid; broken.data.back()=42; EXPECT_FALSE(RouteProcessor::validGrid(broken));
}
TEST(Geometry, OriginalAndSimplifiedLinesBothMustBeKnown) {
  auto grid=map(100,.01F);
  const std::vector<Point> stroke{point(.105,.105),point(.305,.185),point(.505,.105)};
  setCell(grid,30,18,-1); EXPECT_FALSE(RouteProcessor::generate(stroke,grid));
  setCell(grid,30,18,0); setCell(grid,30,10,-1);
  EXPECT_FALSE(RouteProcessor::generate(stroke,grid));
}
TEST(Geometry, SupercoverIncludesEdgesAndCornersWithoutAnUnrelatedColumn) {
  auto grid=map(); setCell(grid,1,0,-1);
  EXPECT_FALSE(RouteProcessor::generate({point(.5,.5),point(2.5,2.5)},grid));
  grid=map(); setCell(grid,0,2,-1);
  EXPECT_FALSE(RouteProcessor::generate({point(1,1.5),point(1,3.5)},grid));
  grid=map(); setCell(grid,0,1,-1);
  const double x=std::nextafter(2.,0.);
  EXPECT_TRUE(RouteProcessor::generate({point(x,1.25),point(x,1.75)},grid));
  setCell(grid,2,1,-1);
  EXPECT_FALSE(RouteProcessor::generate({point(x,1.25),point(x,1.75)},grid));
}
TEST(Geometry, OccupiedInteriorCandidatesRemovedWithoutResampling) {
  auto grid=map(100,.1F);
  for (int x=4;x<=18;++x) setCell(grid,x,2,100);
  auto result=RouteProcessor::generate({point(.25,.25),point(2.25,.25)},grid);
  ASSERT_TRUE(result)<<result.error; EXPECT_EQ(result.poses.size(),2u);
  setCell(grid,2,2,100); EXPECT_FALSE(RouteProcessor::generate({point(.25,.25),point(2.25,.25)},grid));
}
TEST(Geometry, RotatedAndTranslatedOriginIsApplied) {
  auto grid=map(); grid.info.origin.position=point(10,10);
  grid.info.origin.orientation.z=grid.info.origin.orientation.w=std::sqrt(.5);
  const std::vector<Point> stroke{point(9.75,10.25),point(9.75,13.25)};
  EXPECT_TRUE(RouteProcessor::generate(stroke,grid));
  setCell(grid,2,0,-1); EXPECT_FALSE(RouteProcessor::generate(stroke,grid));
}
TEST(RouteLifecycle, SamplesXYAndIncludesDuplicateRelease) {
  RouteModel r; EXPECT_FALSE(r.begin(point(1,1),false)); ASSERT_TRUE(r.begin(point(1,1),true));
  r.sample(point(1.02,1,2)); EXPECT_EQ(r.drawing().size(),1u);
  r.sample(point(1.06,1)); r.sample(point(1.06,1),true);
  EXPECT_EQ(r.drawing().size(),3u); r.finish(map()); EXPECT_EQ(r.state(),RouteState::Finalized);
  EXPECT_TRUE(r.reset()); EXPECT_TRUE(r.drawing().empty());
}
TEST(RouteLifecycle, RevalidatesCurrentGridAndNeverOverwritesSubmittedSnapshot) {
  auto r=finalized(); auto grid=map(); setCell(grid,0,0,100);
  EXPECT_FALSE(r.prepare(grid,true,Instant{})); EXPECT_EQ(r.state(),RouteState::Invalid);
  EXPECT_TRUE(r.reset());
  r=finalized(); ASSERT_TRUE(r.prepare(map(),true,Instant{}));
  EXPECT_FALSE(r.prepare(map(),true,Instant{})); EXPECT_FALSE(r.reset());
  EXPECT_FALSE(r.submitted().empty()); EXPECT_FALSE(r.begin(point(1,1),true));
}
TEST(RouteLifecycle, StopPendingAndLateAcceptanceAlwaysRequestCancellation) {
  for (bool explicit_stop:{false,true}) {
    auto r=finalized(); const auto now=Instant{};
    ASSERT_TRUE(r.prepare(map(),true,now));
    if (explicit_stop) {EXPECT_FALSE(r.requestStop(true,now));}
    r.expire(now+std::chrono::seconds(10)); EXPECT_EQ(r.state(),RouteState::Unknown);
    EXPECT_TRUE(r.accept("uuid",now+std::chrono::seconds(11)));
    EXPECT_EQ(r.state(),RouteState::Canceling); EXPECT_FALSE(r.reset());
  }
}
TEST(RouteLifecycle, CancelAcknowledgementIsNotTerminationAndRejectionAllowsRetry) {
  auto r=finalized(); const auto now=Instant{};
  r.prepare(map(),true,now); r.accept("uuid",now);
  ASSERT_TRUE(r.requestStop(true,now)); r.cancelReply(true);
  EXPECT_EQ(r.state(),RouteState::Canceling); EXPECT_FALSE(r.reset());
  r.cancelReply(false); EXPECT_EQ(r.state(),RouteState::CancelRejected);
  EXPECT_TRUE(r.requestStop(true,now));
  r.expire(now+std::chrono::seconds(10)); EXPECT_EQ(r.state(),RouteState::Unknown);
  EXPECT_FALSE(r.requestStop(false,now)); EXPECT_EQ(r.goalId(),"uuid");
  r.resolve(RouteState::Succeeded); EXPECT_EQ(r.message(),"Route completed! Reset to start again");
  EXPECT_FALSE(r.prepare(map(),true,now)); EXPECT_TRUE(r.reset()); EXPECT_TRUE(r.goalId().empty());
}
TEST(RouteLifecycle, AllTerminalOutcomesRetainRouteUntilResetAndIgnoreLateReplies) {
  for (auto state:{RouteState::Succeeded,RouteState::Canceled,RouteState::Aborted,RouteState::Rejected}) {
    auto r=finalized(); r.prepare(map(),true,Instant{}); r.accept("uuid",Instant{}); r.resolve(state);
    r.cancelReply(false); r.loseCommunication(); r.accept("late",Instant{});
    EXPECT_EQ(r.state(),state); EXPECT_FALSE(r.drawing().empty()); EXPECT_TRUE(r.reset());
    EXPECT_TRUE(r.waypoints().empty()); EXPECT_TRUE(r.submitted().empty());
  }
}
TEST(Readiness, MapPathFrameContentsFreshnessAndActionAreIndependentGates) {
  const auto now=Instant{}; auto s=loaded(now);
  EXPECT_EQ(s.phase,StartupPhase::Complete); EXPECT_FALSE(s.ready());
  s.localized=true; EXPECT_TRUE(s.ready());
  s.yaml=YamlState::WrongPath; s.observed_yaml="/wrong.yaml";
  EXPECT_FALSE(s.ready()); EXPECT_NE(s.mapReason().find("/wrong.yaml"),std::string::npos);
  s.yaml=YamlState::Matched;
  auto grid=map(); grid.header.frame_id="odom"; s.receiveGrid(grid); EXPECT_FALSE(s.ready());
  grid=map(); grid.info.map_load_time.sec=99; s.receiveGrid(grid); EXPECT_FALSE(s.ready());
  grid=map(); s.receiveGrid(grid); s.action_available=false; EXPECT_FALSE(s.ready());
}
TEST(Readiness, ExactlyThirtySecondsFailsAndCannotRecoverWithoutNewRuntime) {
  const auto now=Instant{}; NavigationState s; s.select("/maps/lab.yaml",100000000000LL,now);
  s.refresh(now+std::chrono::seconds(30)); EXPECT_EQ(s.phase,StartupPhase::Failed);
  s.yaml=YamlState::Matched; s.receiveGrid(map()); s.action_available=s.localized=s.transform_valid=true;
  s.lifecycle.fill(true); s.refresh(now+std::chrono::seconds(31)); EXPECT_FALSE(s.ready());
}
TEST(Readiness, InitialPoseReceiptStartsWindowAndScanMayPrecedeIt) {
  const auto now=Instant{}; auto s=loaded(now);
  EXPECT_FALSE(s.amclPose(estimate(),now,101000000000LL));
  auto initial=estimate(1); initial.pose.covariance.fill(1e20);
  ASSERT_TRUE(s.initialPose(initial,now));
  EXPECT_FALSE(s.amclPose(estimate(),now-std::chrono::nanoseconds(1),101000000000LL));
  ASSERT_TRUE(s.amclPose(estimate(95),now+std::chrono::seconds(10),101000000000LL));
  EXPECT_TRUE(s.ready());
  ASSERT_TRUE(s.initialPose(estimate(),now+std::chrono::seconds(11))); EXPECT_FALSE(s.ready());
}
TEST(Readiness, BadEstimatesAndClockSkewNeverConfirmAndTimeoutRequiresNewInitialPose) {
  const auto now=Instant{}; auto s=loaded(now); s.initialPose(estimate(),now);
  auto bad=estimate(); bad.pose.covariance[5]=NAN;
  EXPECT_FALSE(s.amclPose(bad,now,101000000000LL));
  bad=estimate(); bad.pose.pose.orientation.w=2; EXPECT_FALSE(s.amclPose(bad,now,101000000000LL));
  EXPECT_FALSE(s.amclPose(estimate(80),now,101000000000LL));
  EXPECT_FALSE(s.amclPose(estimate(120),now,101000000000LL));
  s.refresh(now+std::chrono::seconds(11)); EXPECT_FALSE(s.initial_received);
  EXPECT_FALSE(s.amclPose(estimate(),now+std::chrono::seconds(11),101000000000LL));
  EXPECT_FALSE(s.ready());
}
TEST(Readiness, ThreeMissedBTRepliesProduceOneLossEventAndRepliesRestoreCommunication) {
  auto s=loaded(Instant{}); s.localized=true;
  s.lifecycleTimeout(0); s.lifecycleTimeout(0); EXPECT_FALSE(s.communication_lost);
  s.lifecycleTimeout(0); EXPECT_TRUE(s.communication_lost); EXPECT_EQ(s.communication_epoch,1u);
  s.lifecycleTimeout(0); EXPECT_EQ(s.communication_epoch,1u);
  s.lifecycleReply(0,true); EXPECT_FALSE(s.communication_lost); EXPECT_TRUE(s.ready());
  s.lifecycleTimeout(1); EXPECT_FALSE(s.ready()); s.lifecycle[1]=true; EXPECT_TRUE(s.ready());
}
}
