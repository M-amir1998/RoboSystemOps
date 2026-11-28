#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <limits>

#include "rso_hal/fake_hal.h"

TEST(FakeHal, BindsAllEntries) {
  rso_fake_hal_t f;
  rso_hal_t h;
  rso_fake_hal_init(&f, &h);
  EXPECT_TRUE(rso_hal_valid(&h));
  EXPECT_FALSE(rso_hal_valid(nullptr));
}

TEST(FakeHal, ClockAdvancesAndWraps) {
  rso_fake_hal_t f;
  rso_hal_t h;
  rso_fake_hal_init(&f, &h);
  f.now_us = 0xFFFFFFF0u;
  rso_fake_hal_advance_us(&f, 0x20u);
  EXPECT_EQ(h.now_us(h.ctx), 0x10u);
}

TEST(FakeHal, MotorOutputGatedByEnableAndClamped) {
  rso_fake_hal_t f;
  rso_hal_t h;
  rso_fake_hal_init(&f, &h);
  h.motor_set(h.ctx, RSO_WHEEL_LEFT, 0.5f);
  EXPECT_EQ(f.duty[RSO_WHEEL_LEFT], 0.0f) << "disabled driver ignores duty";
  h.motor_enable(h.ctx, true);
  h.motor_set(h.ctx, RSO_WHEEL_LEFT, 2.0f);
  h.motor_set(h.ctx, RSO_WHEEL_RIGHT, std::numeric_limits<float>::quiet_NaN());
  EXPECT_EQ(f.duty[RSO_WHEEL_LEFT], 1.0f);
  EXPECT_EQ(f.duty[RSO_WHEEL_RIGHT], 0.0f);
  h.motor_enable(h.ctx, false);
  EXPECT_EQ(f.duty[RSO_WHEEL_LEFT], 0.0f) << "disable zeroes outputs";
  EXPECT_EQ(f.enable_transitions, 2u);
}

TEST(FakeHal, TxIsBoundedAndPartialWritesReported) {
  rso_fake_hal_t f;
  rso_hal_t h;
  rso_fake_hal_init(&f, &h);
  std::array<uint8_t, 100> data{};
  f.tx_limit_per_call = 10u;
  EXPECT_EQ(h.tx_write(h.ctx, data.data(), data.size()), 10u);
  EXPECT_EQ(f.tx_dropped, 90u);
  f.tx_limit_per_call = 0u;
  size_t total = 10u;
  while (total < RSO_FAKE_TX_CAPACITY) {
    total += h.tx_write(h.ctx, data.data(), data.size());
  }
  EXPECT_EQ(h.tx_write(h.ctx, data.data(), data.size()), 0u) << "full buffer accepts nothing";
  std::array<uint8_t, 64> out{};
  EXPECT_EQ(rso_fake_hal_take_tx(&f, out.data(), out.size()), 64u);
  EXPECT_EQ(f.tx_len, RSO_FAKE_TX_CAPACITY - 64u);
}
