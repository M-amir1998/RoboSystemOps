#include <gtest/gtest.h>

#include <cstdint>

#include "rso_fw/rso_time.h"

TEST(Time, ElapsedAcrossWrap) {
  EXPECT_EQ(rso_elapsed_us(100u, 40u), 60u);
  EXPECT_EQ(rso_elapsed_us(5u, 0xFFFFFFF0u), 21u);  // wrapped once
  EXPECT_EQ(rso_elapsed_us(0u, 0u), 0u);
}

TEST(Time, DeadlineReachedAcrossWrap) {
  EXPECT_FALSE(rso_deadline_reached(0xFFFFFF00u, 0x00000010u));  // deadline after the wrap
  EXPECT_TRUE(rso_deadline_reached(0x00000010u, 0x00000010u));
  EXPECT_TRUE(rso_deadline_reached(0x00000020u, 0xFFFFFFF0u));
  EXPECT_FALSE(rso_deadline_reached(1000u, 2000u));
  EXPECT_TRUE(rso_deadline_reached(2000u, 1000u));
}

TEST(Time, WrapDiffU32IsExactForAllSigns) {
  EXPECT_EQ(rso_wrap_diff_u32(10u, 3u), 7);
  EXPECT_EQ(rso_wrap_diff_u32(3u, 10u), -7);
  EXPECT_EQ(rso_wrap_diff_u32(2u, 0xFFFFFFFEu), 4);
  EXPECT_EQ(rso_wrap_diff_u32(0xFFFFFFFEu, 2u), -4);
  EXPECT_EQ(rso_wrap_diff_u32(0x80000000u, 0u), INT32_MIN);
  EXPECT_EQ(rso_wrap_diff_u32(0x7FFFFFFFu, 0u), INT32_MAX);
}

TEST(Time, WrapDiffU16) {
  EXPECT_EQ(rso_wrap_diff_u16(5u, 0xFFFEu), 7);
  EXPECT_EQ(rso_wrap_diff_u16(0xFFFEu, 5u), -7);
  EXPECT_EQ(rso_wrap_diff_u16(0x8000u, 0u), -32768);
  EXPECT_EQ(rso_wrap_diff_u16(0x7FFFu, 0u), 32767);
}
