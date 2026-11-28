#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "rso_fw/vel_estimator.h"

namespace {
constexpr float kRadPerTick = 6.2831853f / 3200.0f;
constexpr uint32_t kPeriodUs = 5000u;
}  // namespace

TEST(VelEstimator, RejectsInvalidConfig) {
  rso_vel_est_t v;
  EXPECT_FALSE(rso_vel_est_init(&v, 0u, kRadPerTick, 1.0f, 50000u));
  EXPECT_FALSE(rso_vel_est_init(&v, RSO_VEL_WINDOW_MAX + 1u, kRadPerTick, 1.0f, 50000u));
  EXPECT_FALSE(rso_vel_est_init(&v, 4u, -1.0f, 1.0f, 50000u));
  EXPECT_FALSE(rso_vel_est_init(&v, 4u, kRadPerTick, 0.0f, 50000u));
  EXPECT_FALSE(
      rso_vel_est_init(&v, 4u, kRadPerTick, std::numeric_limits<float>::quiet_NaN(), 50000u));
  EXPECT_FALSE(rso_vel_est_init(&v, 4u, kRadPerTick, 1.0f, 0u));
}

TEST(VelEstimator, ConstantSpeedIsRecoveredWithinOneTickOfQuantization) {
  rso_vel_est_t v;
  ASSERT_TRUE(rso_vel_est_init(&v, 4u, kRadPerTick, 1.0f, 50000u));
  const double true_rad_s = 8.0;
  uint32_t t = 1000u;
  float est = 0.0f;
  for (int k = 0; k < 200; ++k) {
    const double angle = true_rad_s * (k * kPeriodUs) * 1e-6;
    const auto ticks = static_cast<uint32_t>(std::floor(angle / kRadPerTick));
    est = rso_vel_est_update(&v, ticks, t);
    t += kPeriodUs;
  }
  // One tick over a 4-sample (20 ms) window is ~0.098 rad/s.
  EXPECT_NEAR(est, true_rad_s, 0.1);
}

TEST(VelEstimator, ZeroUntilTwoSamplesAndForZeroMotion) {
  rso_vel_est_t v;
  ASSERT_TRUE(rso_vel_est_init(&v, 4u, kRadPerTick, 0.5f, 50000u));
  EXPECT_EQ(rso_vel_est_update(&v, 100u, 0u), 0.0f);
  for (uint32_t k = 1; k < 20; ++k) {
    EXPECT_EQ(rso_vel_est_update(&v, 100u, k * kPeriodUs), 0.0f);
  }
}

TEST(VelEstimator, MissedSampleUsesRealTimestamps) {
  rso_vel_est_t v;
  ASSERT_TRUE(rso_vel_est_init(&v, 1u, kRadPerTick, 1.0f, 50000u));
  rso_vel_est_update(&v, 0u, 0u);
  // 32 ticks over 10 ms (one sample missed) is still the same speed as 16 ticks / 5 ms.
  const float est = rso_vel_est_update(&v, 32u, 2u * kPeriodUs);
  EXPECT_NEAR(est, 32.0f * kRadPerTick / 0.010f, 1e-3f);
}

TEST(VelEstimator, DuplicateTimestampIgnored) {
  rso_vel_est_t v;
  ASSERT_TRUE(rso_vel_est_init(&v, 1u, kRadPerTick, 1.0f, 50000u));
  rso_vel_est_update(&v, 0u, 0u);
  const float a = rso_vel_est_update(&v, 16u, kPeriodUs);
  const float b = rso_vel_est_update(&v, 999u, kPeriodUs);  // same timestamp: no information
  EXPECT_EQ(a, b);
}

TEST(VelEstimator, LongGapResets) {
  rso_vel_est_t v;
  ASSERT_TRUE(rso_vel_est_init(&v, 2u, kRadPerTick, 1.0f, 50000u));
  rso_vel_est_update(&v, 0u, 0u);
  rso_vel_est_update(&v, 16u, kPeriodUs);
  EXPECT_GT(rso_vel_est_update(&v, 32u, 2u * kPeriodUs), 0.0f);
  // 200 ms gap: old samples are discarded instead of producing a bogus average.
  EXPECT_EQ(rso_vel_est_update(&v, 5000u, 2u * kPeriodUs + 200000u), 0.0f);
  EXPECT_EQ(v.resets, 1u);
}

TEST(VelEstimator, ReverseMotionIsNegative) {
  rso_vel_est_t v;
  ASSERT_TRUE(rso_vel_est_init(&v, 4u, kRadPerTick, 1.0f, 50000u));
  uint32_t pos = 10u;  // runs backwards through the 32-bit wrap
  float est = 0.0f;
  for (uint32_t k = 0; k < 20; ++k) {
    est = rso_vel_est_update(&v, pos, k * kPeriodUs);
    pos -= 8u;
  }
  EXPECT_NEAR(est, -8.0f * kRadPerTick / 0.005f, 1e-3f);
}

TEST(VelEstimator, TimestampWrapIsHandled) {
  rso_vel_est_t v;
  ASSERT_TRUE(rso_vel_est_init(&v, 1u, kRadPerTick, 1.0f, 50000u));
  rso_vel_est_update(&v, 0u, 0xFFFFF000u);
  const float est = rso_vel_est_update(&v, 16u, 0xFFFFF000u + kPeriodUs);  // wraps
  EXPECT_NEAR(est, 16.0f * kRadPerTick / 0.005f, 1e-3f);
}

TEST(VelEstimator, LowPassFilterSmoothsQuantizationNoise) {
  // At 0.5 rad/s one 5 ms sample sees ~1.3 ticks: the raw window-1 estimate jumps between
  // 0 and ~0.79 rad/s; the filtered output must stay much closer to the true value.
  rso_vel_est_t raw, filt;
  ASSERT_TRUE(rso_vel_est_init(&raw, 1u, kRadPerTick, 1.0f, 50000u));
  ASSERT_TRUE(rso_vel_est_init(&filt, 1u, kRadPerTick, 0.1f, 50000u));
  double err_raw = 0.0, err_filt = 0.0;
  for (int k = 0; k < 400; ++k) {
    const double angle = 0.5 * (k * kPeriodUs) * 1e-6;
    const auto ticks = static_cast<uint32_t>(std::floor(angle / kRadPerTick));
    const float a = rso_vel_est_update(&raw, ticks, static_cast<uint32_t>(k) * kPeriodUs);
    const float b = rso_vel_est_update(&filt, ticks, static_cast<uint32_t>(k) * kPeriodUs);
    if (k > 100) {
      err_raw += std::abs(a - 0.5);
      err_filt += std::abs(b - 0.5);
    }
  }
  EXPECT_LT(err_filt, 0.5 * err_raw);
}
