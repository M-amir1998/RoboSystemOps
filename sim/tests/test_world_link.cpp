#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <numbers>
#include <vector>

#include "rso_sim/faulty_link.hpp"
#include "rso_sim/robot_plant.hpp"
#include "rso_sim/world.hpp"

using namespace rso::sim;

namespace {
World corridor() {
  World w;
  w.add_box({"wall_n", 5.0, 2.0, 5.0, 0.1, 0.0});
  w.add_box({"wall_s", 5.0, -2.0, 5.0, 0.1, 0.0});
  w.add_box({"end", 9.0, 0.0, 0.1, 2.0, 0.0});
  return w;
}
}  // namespace

TEST(World, RaycastHitsNearestSurface) {
  const auto w = corridor();
  EXPECT_NEAR(w.raycast({0.0, 0.0}, 0.0, 20.0), 8.9, 1e-9);
  EXPECT_NEAR(w.raycast({0.0, 0.0}, std::numbers::pi / 2.0, 20.0), 1.9, 1e-9);
  EXPECT_TRUE(std::isinf(w.raycast({0.0, 0.0}, std::numbers::pi, 20.0))) << "open end";
  EXPECT_TRUE(std::isinf(w.raycast({0.0, 0.0}, 0.0, 5.0))) << "beyond max range";
}

TEST(World, RotatedBoxRaycast) {
  World w;
  w.add_box({"diamond", 5.0, 0.0, 1.0, 1.0, std::numbers::pi / 4.0});
  EXPECT_NEAR(w.raycast({0.0, 0.0}, 0.0, 20.0), 5.0 - std::sqrt(2.0), 1e-9);
}

TEST(World, CollisionSeparatingAxis) {
  const auto w = corridor();
  const std::vector<Vec2> clear{{0.5, 0.5}, {-0.5, 0.5}, {-0.5, -0.5}, {0.5, -0.5}};
  EXPECT_FALSE(w.collides(clear));
  const std::vector<Vec2> touching{{0.5, 2.0}, {-0.5, 2.0}, {-0.5, 1.5}, {0.5, 1.5}};
  EXPECT_TRUE(w.collides(touching));
}

TEST(World, DynamicObstacleFollowsKeyframes) {
  World w;
  DynamicObstacle d;
  d.box = {"forklift", 0, 0, 0.5, 0.5, 0.0};
  d.path = {{0.0, 0.0, 10.0}, {10.0, 10.0, 10.0}};
  w.add_dynamic(d);
  w.set_time(5.0);
  EXPECT_NEAR(w.dynamic_boxes()[0].cx, 5.0, 1e-12);
  w.set_time(50.0);
  EXPECT_NEAR(w.dynamic_boxes()[0].cx, 10.0, 1e-12) << "clamped after the last keyframe";
  EXPECT_NEAR(w.raycast({10.0, 0.0}, std::numbers::pi / 2.0, 20.0), 9.5, 1e-9);
}

TEST(RobotPlant, CollidingMoveIsRejectedAndCounted) {
  auto w = corridor();
  PlantConfig cfg;
  RobotPlant p(cfg, {8.4, 0.0, 0.0, 0.0, 0.0});
  Prng rng(1);
  for (int i = 0; i < 2000; ++i) p.step(0.6, 0.6, true, 0.001, rng, w);
  EXPECT_GT(p.collision_steps(), 0u);
  EXPECT_LT(p.truth().x + 0.275, 8.9 + 1e-6) << "never penetrates the wall";
}

TEST(RobotPlant, StraightDriveMatchesWheelSpeeds) {
  World w;
  PlantConfig cfg;
  RobotPlant p(cfg, {});
  Prng rng(1);
  for (int i = 0; i < 3000; ++i) p.step(0.5, 0.5, true, 0.001, rng, w);
  const double ws = p.left().speed_rad_s();
  EXPECT_NEAR(p.truth().v, ws * cfg.wheel_radius_m, 1e-9);
  EXPECT_NEAR(p.truth().yaw, 0.0, 1e-12);
}

TEST(RobotPlant, RadiusErrorCausesHeadingDrift) {
  World w;
  PlantConfig cfg;
  cfg.radius_error_left = 0.01;
  RobotPlant p(cfg, {});
  Prng rng(1);
  for (int i = 0; i < 5000; ++i) p.step(0.5, 0.5, true, 0.001, rng, w);
  EXPECT_LT(p.truth().yaw, 0.0) << "larger left wheel turns the robot right";
}

TEST(RobotPlant, LidarSeesWallsWithBoundedNoise) {
  auto w = corridor();
  PlantConfig cfg;
  cfg.lidar.noise_std_m = 0.0;
  RobotPlant p(cfg, {0.0, 0.0, 0.0, 0.0, 0.0});
  Prng rng(1);
  const auto s = p.scan(w, 0.0, rng);
  ASSERT_EQ(s.ranges.size(), 360u);
  const auto ahead = s.ranges[180];  // angle 0
  EXPECT_NEAR(ahead, 8.9 - cfg.lidar.x_m, 1e-4);
  EXPECT_TRUE(std::isinf(s.ranges[0])) << "open end behind: +inf (REP-117)";
}

TEST(FaultyLink, FifoWithLatencyNeverReorders) {
  FaultyLink l(7);
  l.faults().latency_s = 0.01;
  l.faults().jitter_s = 0.02;
  std::vector<std::uint8_t> got;
  for (int i = 0; i < 100; ++i) {
    const std::uint8_t b = static_cast<std::uint8_t>(i);
    l.write(std::span<const std::uint8_t>(&b, 1), i * 0.001);
  }
  l.deliver(1.0,
            [&](std::span<const std::uint8_t> s) { got.insert(got.end(), s.begin(), s.end()); });
  ASSERT_EQ(got.size(), 100u);
  for (int i = 0; i < 100; ++i) EXPECT_EQ(got[static_cast<std::size_t>(i)], i);
}

TEST(FaultyLink, DisconnectAndDropAreCountedAndDeterministic) {
  auto run = [](std::uint64_t seed) {
    FaultyLink l(seed);
    l.faults().drop_probability = 0.3;
    std::size_t delivered = 0;
    for (int i = 0; i < 1000; ++i) {
      const std::uint8_t b = 1;
      l.write(std::span<const std::uint8_t>(&b, 1), 0.0);
    }
    l.deliver(1.0, [&](std::span<const std::uint8_t> s) { delivered += s.size(); });
    return delivered;
  };
  EXPECT_EQ(run(5), run(5));
  EXPECT_NEAR(static_cast<double>(run(5)), 700.0, 60.0);
  FaultyLink l(1);
  l.faults().connected = false;
  const std::uint8_t b = 1;
  l.write(std::span<const std::uint8_t>(&b, 1), 0.0);
  EXPECT_EQ(l.counters().bytes_dropped_disconnected, 1u);
}

TEST(FaultyLink, CorruptionFlipsExactlyOneBitPerAffectedByte) {
  FaultyLink l(3);
  l.faults().corrupt_byte_probability = 1.0;
  std::vector<std::uint8_t> data(64, 0x00);
  l.write(data, 0.0);
  l.deliver(1.0, [&](std::span<const std::uint8_t> s) {
    for (auto v : s) EXPECT_EQ(std::popcount(static_cast<unsigned>(v)), 1);
  });
  EXPECT_EQ(l.counters().bytes_corrupted, 64u);
}
