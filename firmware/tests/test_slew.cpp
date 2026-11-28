#include <gtest/gtest.h>

#include <limits>

#include "rso_fw/slew.h"

TEST(Slew, RampsAtMaxRateThenHolds) {
  rso_slew_t s;
  ASSERT_TRUE(rso_slew_init(&s, 20.0f, 0.0f));
  for (int i = 0; i < 10; ++i) {
    rso_slew_step(&s, 8.0f, 0.005f);
  }
  EXPECT_NEAR(s.value, 1.0f, 1e-5f);  // 20 rad/s^2 * 0.05 s
  for (int i = 0; i < 200; ++i) {
    rso_slew_step(&s, 8.0f, 0.005f);
  }
  EXPECT_EQ(s.value, 8.0f) << "reaches the target exactly without overshoot";
}

TEST(Slew, SymmetricForDeceleration) {
  rso_slew_t s;
  ASSERT_TRUE(rso_slew_init(&s, 10.0f, 5.0f));
  rso_slew_step(&s, -5.0f, 0.1f);
  EXPECT_NEAR(s.value, 4.0f, 1e-6f);
}

TEST(Slew, InvalidInputsLeaveValueUnchanged) {
  rso_slew_t s;
  ASSERT_TRUE(rso_slew_init(&s, 10.0f, 2.0f));
  EXPECT_EQ(rso_slew_step(&s, std::numeric_limits<float>::quiet_NaN(), 0.1f), 2.0f);
  EXPECT_EQ(rso_slew_step(&s, 5.0f, -0.1f), 2.0f);
  EXPECT_EQ(rso_slew_step(&s, 5.0f, 0.0f), 2.0f);
}

TEST(Slew, InvalidRateFreezesOutput) {
  rso_slew_t s;
  EXPECT_FALSE(rso_slew_init(&s, -1.0f, 0.0f));
  EXPECT_EQ(rso_slew_step(&s, 5.0f, 0.1f), 0.0f);
}
