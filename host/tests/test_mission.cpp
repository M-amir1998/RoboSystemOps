// MissionManager against a scripted fake Navigator (no geometry): retry policy, waypoint timeout,
// failure categories, dwell timing and event emission. Integration with the roadmap stand-in is in
// sim/tests/test_navigator.cpp.
#include <gtest/gtest.h>

#include <deque>

#include "rso_host/mission.hpp"

using namespace rso::host;

namespace {

struct FakeNav : Navigator {
  std::deque<NavStatus> script;  // consumed one per update after start; then kRunning
  int starts{0};
  int cancels{0};
  void start(const Pose2D&, SteadyTime) override { ++starts; }
  NavStatus update(SteadyTime, const Pose2D&, Twist2D& cmd) override {
    cmd = {0.3, 0.0};
    if (script.empty()) return NavStatus::kRunning;
    const auto s = script.front();
    script.pop_front();
    return s;
  }
  void cancel() override { ++cancels; }
};

Mission two_stops() { return Mission{"M", {{"a", {1, 0, 0}, 1.0}, {"b", {2, 0, 0}, 0.0}}}; }

}  // namespace

TEST(MissionUnit, DwellThenNextWaypointThenComplete) {
  FakeNav nav;
  nav.script = {NavStatus::kSucceeded, NavStatus::kSucceeded};
  MissionManager mm(nav);
  ASSERT_EQ(mm.submit(two_stops(), 0ms), SubmitResult::kAccepted);
  mm.update(20ms, {}, true, true);  // start + arrive at a
  EXPECT_EQ(mm.active()->state, MissionState::kDwelling);
  EXPECT_EQ(mm.update(500ms, {}, true, true).v, 0.0) << "no motion while dwelling";
  mm.update(1100ms, {}, true, true);  // dwell over -> navigate to b
  EXPECT_EQ(nav.starts, 2);
  mm.update(1120ms, {}, true, true);  // arrive at b (dwell 0)
  mm.update(1140ms, {}, true, true);
  ASSERT_EQ(mm.history().size(), 1u);
  EXPECT_EQ(mm.history().back().state, MissionState::kCompleted);
}

TEST(MissionUnit, BlockedIsRetriedBoundedThenFails) {
  FakeNav nav;
  nav.script = {NavStatus::kFailedBlocked, NavStatus::kFailedBlocked, NavStatus::kFailedBlocked};
  MissionManager mm(nav);
  mm.submit(two_stops(), 0ms);
  for (int i = 1; i <= 5; ++i) mm.update(std::chrono::milliseconds(20 * i), {}, true, true);
  ASSERT_EQ(mm.history().size(), 1u);
  EXPECT_EQ(mm.history().back().error, MissionError::kNavigationBlocked);
  EXPECT_EQ(mm.history().back().retries, 2u);
  EXPECT_EQ(nav.starts, 3) << "initial attempt + 2 retries";
}

TEST(MissionUnit, NoPathFailsWithoutRetry) {
  FakeNav nav;
  nav.script = {NavStatus::kFailedNoPath};
  MissionManager mm(nav);
  mm.submit(two_stops(), 0ms);
  mm.update(20ms, {}, true, true);
  ASSERT_EQ(mm.history().size(), 1u);
  EXPECT_EQ(mm.history().back().error, MissionError::kNavigationNoPath);
  EXPECT_EQ(nav.starts, 1);
}

TEST(MissionUnit, WaypointTimeoutFailsAndCancelsNavigation) {
  FakeNav nav;
  MissionConfig cfg;
  cfg.waypoint_timeout = 5s;
  MissionManager mm(nav, cfg);
  mm.submit(two_stops(), 0ms);
  mm.update(20ms, {}, true, true);
  mm.update(6s, {}, true, true);
  ASSERT_EQ(mm.history().size(), 1u);
  EXPECT_EQ(mm.history().back().error, MissionError::kWaypointTimeout);
  EXPECT_GE(nav.cancels, 1);
}

TEST(MissionUnit, QueuedMissionsRunInOrderAndEventsAreEmitted) {
  FakeNav nav;
  nav.script = {NavStatus::kSucceeded, NavStatus::kSucceeded, NavStatus::kSucceeded,
                NavStatus::kSucceeded};
  MissionManager mm(nav);
  mm.submit(Mission{"first", {{"a", {1, 0, 0}, 0.0}}}, 0ms);
  mm.submit(Mission{"second", {{"b", {2, 0, 0}, 0.0}}}, 0ms);
  for (int i = 1; i <= 10; ++i) mm.update(std::chrono::milliseconds(20 * i), {}, true, true);
  ASSERT_EQ(mm.history().size(), 2u);
  EXPECT_EQ(mm.history()[0].id, "first");
  EXPECT_EQ(mm.history()[1].id, "second");
  const auto ev = mm.take_events();
  EXPECT_FALSE(ev.empty());
  EXPECT_TRUE(mm.take_events().empty()) << "events are drained";
}

TEST(MissionUnit, HistoryIsBounded) {
  FakeNav nav;
  MissionConfig cfg;
  cfg.history_capacity = 4;
  MissionManager mm(nav, cfg);
  for (int i = 0; i < 10; ++i) {
    nav.script = {NavStatus::kFailedNoPath};
    mm.submit(Mission{"m" + std::to_string(i), {{"a", {1, 0, 0}, 0.0}}}, 0ms);
    mm.update(std::chrono::milliseconds(20 * (i + 1)), {}, true, true);
  }
  EXPECT_EQ(mm.history().size(), 4u);
  EXPECT_EQ(mm.history().back().id, "m9");
}
