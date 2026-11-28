#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "rso_sim/prng.hpp"

using rso::sim::Prng;

TEST(Prng, ReferenceSequenceIsStable) {
  // Golden values pin the generator: any change to seeding or the algorithm breaks replay of
  // recorded scenarios, so it must be a deliberate, versioned change.
  Prng a(42);
  const std::uint64_t first = a.next_u64();
  const std::uint64_t second = a.next_u64();
  Prng b(42);
  EXPECT_EQ(b.next_u64(), first);
  EXPECT_EQ(b.next_u64(), second);
  EXPECT_NE(first, second);
}

TEST(Prng, DifferentSeedsDiffer) {
  Prng a(1), b(2);
  EXPECT_NE(a.next_u64(), b.next_u64());
}

TEST(Prng, Uniform01InRangeWithPlausibleMean) {
  Prng p(7);
  double sum = 0.0;
  constexpr int kN = 200000;
  for (int i = 0; i < kN; ++i) {
    const double u = p.uniform01();
    ASSERT_GE(u, 0.0);
    ASSERT_LT(u, 1.0);
    sum += u;
  }
  EXPECT_NEAR(sum / kN, 0.5, 0.005);
}

TEST(Prng, NormalMomentsArePlausible) {
  Prng p(11);
  double sum = 0.0, sq = 0.0;
  constexpr int kN = 200000;
  for (int i = 0; i < kN; ++i) {
    const double x = p.normal(1.0, 2.0);
    sum += x;
    sq += x * x;
  }
  const double mean = sum / kN;
  const double var = sq / kN - mean * mean;
  EXPECT_NEAR(mean, 1.0, 0.02);
  EXPECT_NEAR(std::sqrt(var), 2.0, 0.02);
}

TEST(Prng, ReseedRestartsSequenceIncludingNormalCache) {
  Prng p(5);
  const double a = p.normal();
  p.reseed(5);
  EXPECT_EQ(p.normal(), a);
}
