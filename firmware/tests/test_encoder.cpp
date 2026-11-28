#include <gtest/gtest.h>

#include <cstdint>

#include "rso_fw/encoder.h"
#include "rso_fw/rso_time.h"

TEST(Encoder, RejectsInvalidPolarity) {
  rso_encoder_t e;
  EXPECT_FALSE(rso_encoder_init(&e, 0));
  EXPECT_FALSE(rso_encoder_init(&e, 2));
  EXPECT_EQ(rso_encoder_update(&e, 100u), 0);
  EXPECT_EQ(rso_encoder_update(&e, 200u), 0) << "disabled encoder must not report motion";
}

TEST(Encoder, FirstSampleEstablishesReference) {
  rso_encoder_t e;
  ASSERT_TRUE(rso_encoder_init(&e, 1));
  EXPECT_EQ(rso_encoder_update(&e, 40000u), 0);
  EXPECT_EQ(e.position, 0u);
  EXPECT_EQ(rso_encoder_update(&e, 40010u), 10);
  EXPECT_EQ(e.position, 10u);
}

TEST(Encoder, ForwardRolloverOf16BitCounter) {
  rso_encoder_t e;
  ASSERT_TRUE(rso_encoder_init(&e, 1));
  rso_encoder_update(&e, 0xFFF0u);
  EXPECT_EQ(rso_encoder_update(&e, 0x0010u), 32);
  EXPECT_EQ(rso_wrap_diff_u32(e.position, 0u), 32);
}

TEST(Encoder, BackwardRolloverOf16BitCounter) {
  rso_encoder_t e;
  ASSERT_TRUE(rso_encoder_init(&e, 1));
  rso_encoder_update(&e, 0x0005u);
  EXPECT_EQ(rso_encoder_update(&e, 0xFFFBu), -10);
  EXPECT_EQ(rso_wrap_diff_u32(e.position, 0u), -10);
}

TEST(Encoder, NegativePolarityFlipsDirection) {
  rso_encoder_t e;
  ASSERT_TRUE(rso_encoder_init(&e, -1));
  rso_encoder_update(&e, 1000u);
  EXPECT_EQ(rso_encoder_update(&e, 990u), 10) << "counting down = forward with polarity -1";
}

TEST(Encoder, AccumulatedPositionWrapsModulo32Bit) {
  rso_encoder_t e;
  ASSERT_TRUE(rso_encoder_init(&e, 1));
  rso_encoder_update(&e, 0u);
  e.position = 0xFFFFFFF0u;  // near the 32-bit wrap
  const uint32_t before = e.position;
  uint16_t raw = 0u;
  for (int i = 0; i < 10; ++i) {
    raw = static_cast<uint16_t>(raw + 5u);
    rso_encoder_update(&e, raw);
  }
  EXPECT_EQ(rso_wrap_diff_u32(e.position, before), 50) << "consumers difference positions";
}

TEST(Encoder, ZeroMotionGivesZeroDelta) {
  rso_encoder_t e;
  ASSERT_TRUE(rso_encoder_init(&e, 1));
  rso_encoder_update(&e, 1234u);
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(rso_encoder_update(&e, 1234u), 0);
  }
}

TEST(Encoder, LongRandomWalkMatchesReference) {
  // Independent reference: integrate true ticks in 64-bit and compare with the accumulator.
  rso_encoder_t e;
  ASSERT_TRUE(rso_encoder_init(&e, 1));
  int64_t truth = 0;
  rso_encoder_update(&e, 0u);
  uint32_t state = 12345u;
  for (int i = 0; i < 20000; ++i) {
    state = state * 1664525u + 1013904223u;
    const int32_t step = static_cast<int32_t>(state >> 20) % 400 - 200;  // |step| < 32768
    truth += step;
    rso_encoder_update(&e, static_cast<uint16_t>(static_cast<uint64_t>(truth) & 0xFFFFu));
  }
  EXPECT_EQ(static_cast<uint32_t>(static_cast<uint64_t>(truth)), e.position);
}
