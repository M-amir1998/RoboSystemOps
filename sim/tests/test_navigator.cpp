// Navigation stand-in + mission manager on an ideal unicycle (no plant): planning, tracking,
// blocked-edge replanning, unreachable goals, and mission policy (queue, duplicates, cancel,
// safety abort). Closed-loop behaviour with the firmware is covered by the SIL scenarios.
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "rso_host/mission.hpp"
#include "rso_sim/roadmap_navigator.hpp"

using namespace rso::sim;
using namespace rso::host;

namespace {

RoadmapNavigator square() {
  // a(0,0) - b(4,0) - c(4,4) and a - d(0,4) - c; e(10,10) isolated.
  return RoadmapNavigator({{"a", 0, 0}, {"b", 4, 0}, {"c", 4, 4}, {"d", 0, 4}, {"e", 10, 10}},
                          {{0, 1}, {1, 2}, {0, 3}, {3, 2}});
}

// Ideal unicycle integration at 50 Hz; `blocked(next)` rejects a translation into an
// obstacle region (the robot can still rotate and back away from it).
NavStatus drive(Navigator& nav, Pose2D& pose, double seconds, SteadyTime& t,
                bool (*blocked)(const Pose2D&) = nullptr) {
  NavStatus st = NavStatus::kRunning;
  for (int i = 0; i < static_cast<int>(seconds * 50) && st == NavStatus::kRunning; ++i) {
    Twist2D cmd;
    st = nav.update(t, pose, cmd);
    Pose2D next = pose;
    next.x += cmd.v * std::cos(pose.yaw) * 0.02;
    next.y += cmd.v * std::sin(pose.yaw) * 0.02;
    if (!(blocked && blocked(next))) {
      pose.x = next.x;
      pose.y = next.y;
    }
    pose.yaw = wrap_angle(pose.yaw + cmd.w * 0.02);
    t += 20ms;
  }
  return st;
}

}  // namespace

TEST(RoadmapNavigator, ReachesGoalWithPositionAndHeadingTolerance) {
  auto nav = square();
  Pose2D pose{0, 0, 0};
  SteadyTime t{};
  nav.start({4, 4, std::numbers::pi / 2}, t);
  EXPECT_EQ(drive(nav, pose, 60, t), NavStatus::kSucceeded);
  EXPECT_NEAR(pose.x, 4.0, 0.12);
  EXPECT_NEAR(pose.y, 4.0, 0.12);
  EXPECT_NEAR(wrap_angle(pose.yaw - std::numbers::pi / 2), 0.0, 0.1);
}

TEST(RoadmapNavigator, PlansFromMidEdgeBeyondNodeAttachRadius) {
  // (2, 0) is 2 m from both a and b (attach radius 1.6 m): it must attach through the edge,
  // e.g. after a safety stop between two roadmap nodes.
  auto nav = square();
  Pose2D pose{2.0, 0.0, 0.0};
  SteadyTime t{};
  nav.start({4, 4, std::numbers::pi / 2}, t);
  EXPECT_EQ(drive(nav, pose, 60, t), NavStatus::kSucceeded);
}

TEST(RoadmapNavigator, UnconnectedGoalFailsWithNoPath) {
  auto nav = square();
  Pose2D pose{0, 0, 0};
  SteadyTime t{};
  nav.start({10, 10, 0}, t);
  EXPECT_EQ(drive(nav, pose, 5, t), NavStatus::kFailedNoPath);
}

TEST(RoadmapNavigator, GoalFarFromRoadmapFailsWithNoPath) {
  auto nav = square();
  Pose2D pose{0, 0, 0};
  SteadyTime t{};
  nav.start({30, -30, 0}, t);
  EXPECT_EQ(drive(nav, pose, 5, t), NavStatus::kFailedNoPath);
}

TEST(RoadmapNavigator, BlockedEdgeTriggersReplanThroughAlternative) {
  auto nav = square();
  Pose2D pose{0, 0, 0};
  SteadyTime t{};
  nav.start({4, 4, 0}, t);
  // An obstacle stops the robot on the a-b edge: it must replan via d.
  static auto blocked = [](const Pose2D& p) { return p.y < 0.5 && p.x > 2.5 && p.x < 3.5; };
  const auto st = drive(nav, pose, 120, t, +[](const Pose2D& p) { return blocked(p); });
  EXPECT_EQ(st, NavStatus::kSucceeded);
  EXPECT_GE(nav.replans(), 1u);
}

TEST(RoadmapNavigator, PermanentBlockageFailsAfterBoundedReplans) {
  auto nav = square();
  Pose2D pose{0, 0, 0};
  SteadyTime t{};
  nav.start({4, 4, 0}, t);
  const auto st = drive(nav, pose, 300, t, +[](const Pose2D&) { return true; });
  EXPECT_TRUE(st == NavStatus::kFailedBlocked || st == NavStatus::kFailedNoPath);
}

namespace {
Mission mission(const std::string& id, std::size_t n = 2) {
  Mission m{id, {}};
  for (std::size_t i = 0; i < n; ++i)
    m.waypoints.push_back({"s" + std::to_string(i), {4, 4, 0}, 0.5});
  return m;
}
}  // namespace

TEST(MissionManager, ValidatesAndRejectsDuplicates) {
  auto nav = square();
  MissionManager mm(nav);
  EXPECT_EQ(mm.submit(mission("A"), 0ms), SubmitResult::kAccepted);
  EXPECT_EQ(mm.submit(mission("A"), 0ms), SubmitResult::kDuplicateId);
  EXPECT_EQ(mm.submit(mission(""), 0ms), SubmitResult::kInvalidId);
  EXPECT_EQ(mm.submit(mission("B", 0), 0ms), SubmitResult::kEmptyMission);
  auto bad = mission("C");
  bad.waypoints[0].pose.x = std::nan("");
  EXPECT_EQ(mm.submit(bad, 0ms), SubmitResult::kInvalidWaypoint);
  bad = mission("D");
  bad.waypoints[0].dwell_s = -1;
  EXPECT_EQ(mm.submit(bad, 0ms), SubmitResult::kInvalidWaypoint);
}

TEST(MissionManager, QueueIsBounded) {
  auto nav = square();
  MissionConfig cfg;
  cfg.queue_capacity = 3;
  MissionManager mm(nav, cfg);
  for (int i = 0; i < 3; ++i)
    EXPECT_EQ(mm.submit(mission("Q" + std::to_string(i)), 0ms), SubmitResult::kAccepted);
  EXPECT_EQ(mm.submit(mission("Q9"), 0ms), SubmitResult::kQueueFull);
}

TEST(MissionManager, DoesNotStartWithoutAuthorityOrLocalization) {
  auto nav = square();
  MissionManager mm(nav);
  mm.submit(mission("A"), 0ms);
  mm.update(20ms, {0, 0, 0}, false, true);
  EXPECT_FALSE(mm.active().has_value());
  mm.update(40ms, {0, 0, 0}, true, false);
  EXPECT_FALSE(mm.active().has_value()) << "no mission activation without localization";
  mm.update(60ms, {0, 0, 0}, true, true);
  EXPECT_TRUE(mm.active().has_value());
}

TEST(MissionManager, CompletesMultiWaypointMission) {
  auto nav = square();
  MissionManager mm(nav);
  Mission m{"M", {{"b", {4, 0, 0}, 0.2}, {"c", {4, 4, std::numbers::pi / 2}, 0.2}}};
  ASSERT_EQ(mm.submit(m, 0ms), SubmitResult::kAccepted);
  Pose2D pose{0, 0, 0};
  SteadyTime t{};
  for (int i = 0; i < 50 * 120 && !mm.history().size(); ++i) {
    const auto cmd = mm.update(t, pose, true, true);
    pose.x += cmd.v * std::cos(pose.yaw) * 0.02;
    pose.y += cmd.v * std::sin(pose.yaw) * 0.02;
    pose.yaw = wrap_angle(pose.yaw + cmd.w * 0.02);
    t += 20ms;
  }
  ASSERT_EQ(mm.history().size(), 1u);
  EXPECT_EQ(mm.history().back().state, MissionState::kCompleted);
  EXPECT_EQ(mm.history().back().waypoint_index, 2u) << "index == count once completed";
}

TEST(MissionManager, LosingAuthorityAbortsAndNeverResumes) {
  auto nav = square();
  MissionManager mm(nav);
  mm.submit(mission("A"), 0ms);
  mm.update(20ms, {0, 0, 0}, true, true);
  ASSERT_TRUE(mm.active().has_value());
  const auto cmd = mm.update(40ms, {0, 0, 0}, false, true);
  EXPECT_EQ(cmd.v, 0.0);
  ASSERT_EQ(mm.history().size(), 1u);
  EXPECT_EQ(mm.history().back().error, MissionError::kSafetyAbort);
  const auto later = mm.update(60ms, {0, 0, 0}, true, true);
  EXPECT_FALSE(mm.active().has_value()) << "aborted mission does not restart after re-arm";
  EXPECT_EQ(later.v, 0.0);
}

TEST(MissionManager, CancelActiveAndQueued) {
  auto nav = square();
  MissionManager mm(nav);
  mm.submit(mission("A"), 0ms);
  mm.submit(mission("B"), 0ms);
  mm.update(20ms, {0, 0, 0}, true, true);
  EXPECT_TRUE(mm.cancel("B", 30ms));
  EXPECT_TRUE(mm.cancel("A", 40ms));
  EXPECT_FALSE(mm.cancel("A", 50ms)) << "already finished";
  EXPECT_FALSE(mm.cancel("Z", 50ms));
  ASSERT_EQ(mm.history().size(), 2u);
  for (const auto& h : mm.history()) EXPECT_EQ(h.state, MissionState::kCanceled);
}

TEST(MissionManager, UnreachableGoalFailsExplicitly) {
  auto nav = square();
  MissionManager mm(nav);
  mm.submit(Mission{"U", {{"e", {10, 10, 0}, 0.0}}}, 0ms);
  mm.update(20ms, {0, 0, 0}, true, true);
  mm.update(40ms, {0, 0, 0}, true, true);
  ASSERT_EQ(mm.history().size(), 1u);
  EXPECT_EQ(mm.history().back().error, MissionError::kNavigationNoPath);
}
