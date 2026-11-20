#include "rosetch_rviz/route_model.hpp"
#include <cmath>
#include <gtest/gtest.h>
#include <limits>

namespace rosetch_rviz {
namespace {
using Point = geometry_msgs::msg::Point;
using State = RouteModel::State;
using Clock = RouteModel::Clock;
Point p(double x, double y, double z = 0) {
  Point point;
  point.x = x;
  point.y = y;
  point.z = z;
  return point;
}
nav_msgs::msg::OccupancyGrid grid(unsigned width = 100, unsigned height = 100,
                                  float resolution = 0.1F) {
  nav_msgs::msg::OccupancyGrid map;
  map.header.frame_id = "map";
  map.info.width = width;
  map.info.height = height;
  map.info.resolution = resolution;
  map.info.origin.orientation.w = 1;
  map.data.assign(width * height, 0);
  return map;
}
void cell(nav_msgs::msg::OccupancyGrid &map, unsigned x, unsigned y,
          int8_t value) {
  map.data[y * map.info.width + x] = value;
}
RouteModel finalized() {
  RouteModel model;
  model.ready = model.server_available = true;
  model.beginDrawing(p(0.15, 0.15));
  model.appendPoint(p(2.15, 0.15), true);
  model.finishDrawing(grid());
  return model;
}
TEST(RouteProcessor, ResamplesPreservingEndpointsAndNormalizedHeadings) {
  auto result = RouteProcessor::process({p(.15, .15), p(2.35, .15)}, grid());
  ASSERT_TRUE(result) << result.error;
  EXPECT_DOUBLE_EQ(result.poses.front().pose.position.x, .15);
  EXPECT_DOUBLE_EQ(result.poses.back().pose.position.x, 2.35);
  for (size_t i = 0; i < result.poses.size(); ++i) {
    const auto &pose = result.poses[i];
    EXPECT_EQ(pose.header.frame_id, "map");
    EXPECT_DOUBLE_EQ(pose.pose.orientation.w, 1);
    if (i) {
      EXPECT_LE(pose.pose.position.x - result.poses[i - 1].pose.position.x,
                .5 + 1e-9);
    }
  }
}
TEST(RouteProcessor, LastHeadingFollowsLastNonzeroSegment) {
  auto result = RouteProcessor::process(
      {p(.15, .15), p(1.15, .15), p(1.15, 1.15)}, grid());
  ASSERT_TRUE(result) << result.error;
  const auto &q = result.poses.back().pose.orientation;
  EXPECT_NEAR(q.z, std::sqrt(.5), 1e-9);
  EXPECT_NEAR(q.w, std::sqrt(.5), 1e-9);
}
TEST(RouteProcessor, RemovesOccupiedIntermediateWaypointsWithoutResampling) {
  auto map = grid();
  for (unsigned x = 4; x < 18; ++x)
    cell(map, x, 1, 100);
  auto result = RouteProcessor::process({p(.15, .15), p(2.15, .15)}, map);
  ASSERT_TRUE(result) << result.error;
  ASSERT_EQ(result.poses.size(), 2U);
  EXPECT_NEAR(result.poses.back().pose.position.x -
                  result.poses.front().pose.position.x,
              2, 1e-9);
}
TEST(RouteProcessor, RejectsOccupiedEndpoints) {
  auto map = grid();
  cell(map, 1, 1, 100);
  EXPECT_FALSE(RouteProcessor::process({p(.15, .15), p(2.15, .15)}, map));
  EXPECT_FALSE(RouteProcessor::process({p(2.15, .15), p(.15, .15)}, map));
}
TEST(RouteProcessor, DetectsUnknownBetweenSamplesAndCandidates) {
  auto map = grid();
  cell(map, 7, 1, -1);
  EXPECT_FALSE(RouteProcessor::process({p(.15, .15), p(2.15, .15)}, map));
}
TEST(RouteProcessor, OriginalDrawingValidatedBeforeSimplification) {
  auto map = grid(100, 100, .01F);
  cell(map, 30, 18, -1);
  // The short excursion is inside the RDP tolerance but must still be rejected.
  EXPECT_FALSE(RouteProcessor::process(
      {p(.105, .105), p(.305, .185), p(.505, .105)}, map));
}
TEST(RouteProcessor, SimplificationCannotShortcutUnknownSpace) {
  auto map = grid(100, 100, .01F);
  cell(map, 30, 10, -1);
  // The drawn detour is known; the simplified horizontal chord is unknown.
  EXPECT_FALSE(RouteProcessor::process(
      {p(.105, .105), p(.305, .185), p(.505, .105)}, map));
}
TEST(RouteProcessor, ChecksNewSegmentsAfterOccupiedCandidateRemoval) {
  auto map = grid(100, 100, .1F);
  cell(map, 11, 1, 100);
  cell(map, 9, 4, -1);
  EXPECT_FALSE(
      RouteProcessor::process({p(.15, .15), p(1.15, .15), p(1.15, 1.15)}, map));
}
TEST(RouteProcessor, CornerAndGridlineSupercoverIncludesTouchingCells) {
  auto map = grid(10, 10, 1);
  cell(map, 1, 0, -1);
  EXPECT_FALSE(RouteProcessor::process({p(.5, .5), p(2.5, 2.5)}, map));
  map = grid(10, 10, 1);
  cell(map, 0, 1, -1);
  EXPECT_FALSE(RouteProcessor::process({p(1, .5), p(1, 3.5)}, map));
}
TEST(RouteProcessor, BoundaryEndpointsWorkInBothDirections) {
  auto map = grid(10, 10, 1);
  for (const auto &points :
       std::vector<std::vector<Point>>{{p(.5, .5), p(3, 2)},
                                       {p(3, 2), p(.5, .5)},
                                       {p(.5, 3), p(3, .5)},
                                       {p(3, .5), p(.5, 3)},
                                       {p(0, 0), p(3, 3)},
                                       {p(3, 3), p(0, 0)}}) {
    auto result = RouteProcessor::process(points, map);
    EXPECT_TRUE(result) << result.error;
  }
}
TEST(RouteProcessor, RejectsUnsupportedOccupancyValues) {
  auto map = grid();
  cell(map, 5, 1, 50);
  EXPECT_FALSE(RouteProcessor::process({p(.15, .15), p(1.15, .15)}, map));
}
TEST(RouteProcessor, RejectsInvalidCoordinatesAndFailedProjection) {
  auto map = grid();
  EXPECT_FALSE(RouteProcessor::process({p(-.01, .15), p(1, .15)}, map));
  const double right_edge =
      map.info.width * static_cast<double>(map.info.resolution);
  EXPECT_FALSE(RouteProcessor::process({p(.15, .15), p(right_edge, .15)}, map));
  EXPECT_FALSE(RouteProcessor::process(
      {p(.15, .15), p(std::numeric_limits<double>::quiet_NaN(), 1)}, map));
  EXPECT_FALSE(RouteProcessor::process({p(.15, .15), p(1, .15)}, map, true));
}
TEST(RouteProcessor, RejectsEmptyDegenerateOrMalformedInput) {
  EXPECT_FALSE(RouteProcessor::process({}, grid()));
  EXPECT_FALSE(RouteProcessor::process({p(.15, .15)}, grid()));
  EXPECT_FALSE(RouteProcessor::process({p(.15, .15), p(.15, .15)}, grid()));
  auto map = grid();
  map.data.pop_back();
  EXPECT_FALSE(RouteProcessor::process({p(.15, .15), p(1, .15)}, map));
  map = grid();
  map.info.resolution = 0;
  EXPECT_FALSE(RouteProcessor::validMap(map));
  map = grid();
  map.info.origin.orientation.w = 0;
  EXPECT_FALSE(RouteProcessor::validMap(map));
}
TEST(RouteProcessor, SupportsTranslatedAndRotatedMapOrigins) {
  auto map = grid();
  map.info.origin.position = p(5, 7);
  map.info.origin.orientation.z = std::sqrt(.5);
  map.info.origin.orientation.w = std::sqrt(.5);
  auto result = RouteProcessor::process({p(4.85, 7.15), p(4.85, 9.15)}, map);
  ASSERT_TRUE(result) << result.error;
  cell(map, 7, 1, -1);
  EXPECT_FALSE(RouteProcessor::process({p(4.85, 7.15), p(4.85, 9.15)}, map));
}
TEST(RouteModel, RequiresReadinessThenResetBeforeAnotherDrawing) {
  RouteModel m;
  EXPECT_FALSE(m.beginDrawing(p(.15, .15)));
  m.ready = true;
  ASSERT_TRUE(m.beginDrawing(p(.15, .15)));
  EXPECT_FALSE(m.canStart());
  m.appendPoint(p(1, .15), true);
  m.finishDrawing(grid());
  EXPECT_TRUE(m.canStart());
  EXPECT_TRUE(m.canReset());
  EXPECT_FALSE(m.canDraw());
  ASSERT_TRUE(m.reset());
  EXPECT_TRUE(m.canDraw());
  EXPECT_TRUE(m.drawing.empty());
}
TEST(RouteModel, SamplesAtFiveCentimetersAndAlwaysRecordsRelease) {
  RouteModel m;
  m.ready = true;
  m.beginDrawing(p(.15, .15));
  m.appendPoint(p(.17, .15));
  EXPECT_EQ(m.drawing.size(), 1U);
  m.appendPoint(p(.21, .15));
  EXPECT_EQ(m.drawing.size(), 2U);
  m.appendPoint(p(.22, .15), true);
  EXPECT_EQ(m.drawing.size(), 3U);
}
TEST(RouteModel, HoldsSubmittedSnapshotAndLocksAllEditing) {
  auto m = finalized();
  ASSERT_TRUE(m.submit());
  EXPECT_EQ(m.submitted.size(), m.waypoints.size());
  EXPECT_TRUE(m.unresolved());
  EXPECT_TRUE(m.canStop());
  EXPECT_FALSE(m.canReset());
  EXPECT_FALSE(m.canStart());
  EXPECT_FALSE(m.canDraw());
}
TEST(RouteModel, StopBeforeAcceptanceDefersCancellation) {
  auto m = finalized();
  const auto now = Clock::now();
  ASSERT_TRUE(m.submit(now));
  EXPECT_FALSE(m.stop(now));
  EXPECT_TRUE(m.cancel_requested);
  EXPECT_TRUE(m.accepted(true, now));
  EXPECT_EQ(m.state, State::Canceling);
  EXPECT_FALSE(m.canStop());
  EXPECT_FALSE(m.canReset());
}
TEST(RouteModel, LateAcceptanceIsCanceledWithoutResubmission) {
  auto m = finalized();
  auto now = Clock::now();
  m.submit(now);
  m.tick(now + std::chrono::seconds(10));
  EXPECT_EQ(m.state, State::Unknown);
  EXPECT_FALSE(m.canReset());
  EXPECT_FALSE(m.canStart());
  ASSERT_TRUE(m.accepted(true, now + std::chrono::seconds(11)));
  EXPECT_EQ(m.state, State::Canceling);
}
TEST(RouteModel, AcceptanceCallbackEnforcesDeadlineEvenBeforeTimerTick) {
  auto m = finalized();
  auto now = Clock::now();
  m.submit(now);
  EXPECT_TRUE(m.accepted(true, now + std::chrono::seconds(11)));
  EXPECT_EQ(m.state, State::Canceling);
}
TEST(RouteModel, CancelAcknowledgementDoesNotMeanStopped) {
  auto m = finalized();
  m.submit();
  m.accepted(true);
  ASSERT_TRUE(m.stop());
  m.cancelResponse(true);
  EXPECT_EQ(m.state, State::Canceling);
  EXPECT_FALSE(m.canReset());
  m.terminal(State::Canceled);
  EXPECT_TRUE(m.canReset());
  EXPECT_FALSE(m.canStart());
  EXPECT_FALSE(m.drawing.empty());
}
TEST(RouteModel, CancelDeadlineRetainsHandleAndAllowsStopAgain) {
  auto m = finalized();
  auto now = Clock::now();
  m.submit(now);
  m.accepted(true, now);
  m.stop(now);
  m.tick(now + std::chrono::seconds(10));
  EXPECT_EQ(m.state, State::Unknown);
  EXPECT_TRUE(m.has_handle);
  EXPECT_TRUE(m.canStop());
  EXPECT_FALSE(m.canReset());
}
TEST(RouteModel, RejectedCancellationCanBeRetried) {
  auto m = finalized();
  m.submit();
  m.accepted(true);
  m.stop();
  m.cancelResponse(false);
  EXPECT_EQ(m.state, State::CancelRejected);
  EXPECT_TRUE(m.canStop());
  EXPECT_FALSE(m.canReset());
  EXPECT_TRUE(m.stop());
  EXPECT_EQ(m.state, State::Canceling);
}
TEST(RouteModel, ReportsActualTerminalResultDuringCancellation) {
  for (auto outcome : {State::Succeeded, State::Aborted, State::Canceled}) {
    auto m = finalized();
    m.submit();
    m.accepted(true);
    m.stop();
    m.terminal(outcome);
    EXPECT_EQ(m.state, outcome);
    EXPECT_TRUE(m.canReset());
    EXPECT_FALSE(m.canStop());
    EXPECT_FALSE(m.canStart());
  }
}
TEST(RouteModel, SuccessKeepsDrawingUntilResetAndCannotReplay) {
  auto m = finalized();
  m.submit();
  m.accepted(true);
  m.terminal(State::Succeeded);
  EXPECT_EQ(m.message, "Route completed! Reset to start again.");
  EXPECT_FALSE(m.drawing.empty());
  EXPECT_FALSE(m.submitted.empty());
  EXPECT_FALSE(m.submit());
  m.goal_id = "retained";
  ASSERT_TRUE(m.reset());
  EXPECT_TRUE(m.drawing.empty());
  EXPECT_TRUE(m.waypoints.empty());
  EXPECT_TRUE(m.submitted.empty());
  EXPECT_TRUE(m.goal_id.empty());
}
TEST(RouteModel, RejectionAndAbortRequireReset) {
  auto m = finalized();
  m.submit();
  m.accepted(false);
  EXPECT_EQ(m.state, State::Rejected);
  EXPECT_TRUE(m.canReset());
  EXPECT_FALSE(m.canStart());
}
TEST(RouteModel, CommunicationLossRetainsUnresolvedExecution) {
  auto m = finalized();
  m.submit();
  m.accepted(true);
  m.goal_id = "identity";
  m.connectionLost();
  EXPECT_EQ(m.state, State::Unknown);
  EXPECT_EQ(m.goal_id, "identity");
  EXPECT_FALSE(m.reset());
  EXPECT_FALSE(m.submit());
  m.server_available = false;
  EXPECT_FALSE(m.canStop());
  m.server_available = true;
  EXPECT_TRUE(m.canStop());
  m.terminal(State::Succeeded);
  EXPECT_TRUE(m.canReset());
}
TEST(RouteModel, LateCallbacksCannotReopenResolvedRoute) {
  auto m = finalized();
  m.submit();
  m.accepted(true);
  m.terminal(State::Succeeded);
  m.cancelResponse(false);
  m.connectionLost();
  m.accepted(true);
  EXPECT_EQ(m.state, State::Succeeded);
}
TEST(RouteModel, LossOfReadinessPreventsStartingFinalizedRoute) {
  auto m = finalized();
  m.ready = false;
  EXPECT_FALSE(m.canStart());
  EXPECT_FALSE(m.submit());
  EXPECT_TRUE(m.canReset());
}
} // namespace
} // namespace rosetch_rviz
