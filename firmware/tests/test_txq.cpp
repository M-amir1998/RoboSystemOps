#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "rso_fw/txq.h"

namespace {
std::vector<uint8_t> drain(rso_txq_t& q, size_t max_per_peek = 1000) {
  std::vector<uint8_t> out;
  const uint8_t* d = nullptr;
  size_t n;
  while ((n = rso_txq_peek(&q, &d)) > 0) {
    const size_t take = n < max_per_peek ? n : max_per_peek;
    out.insert(out.end(), d, d + take);
    rso_txq_consume(&q, take);
  }
  return out;
}
}  // namespace

TEST(TxQueue, FifoOrderAcrossWrap) {
  rso_txq_t q;
  rso_txq_init(&q);
  std::vector<uint8_t> expected;
  uint8_t value = 0;
  for (int round = 0; round < 50; ++round) {
    std::vector<uint8_t> frame(37);
    for (auto& b : frame) b = value++;
    ASSERT_TRUE(rso_txq_push(&q, frame.data(), frame.size()));
    expected.insert(expected.end(), frame.begin(), frame.end());
    if (round % 3 == 2) {
      const auto got = drain(q, 11);  // partial consumption, like a busy UART
      ASSERT_EQ(got, expected);
      expected.clear();
    }
  }
  EXPECT_EQ(drain(q), expected);
}

TEST(TxQueue, DropsWholeFramesWhenFull) {
  rso_txq_t q;
  rso_txq_init(&q);
  std::vector<uint8_t> frame(100, 0xAA);
  int pushed = 0;
  while (rso_txq_push(&q, frame.data(), frame.size())) ++pushed;
  EXPECT_EQ(pushed, static_cast<int>(RSO_TXQ_CAPACITY / 100));
  EXPECT_EQ(q.dropped_frames, 1u);
  EXPECT_EQ(q.len, static_cast<size_t>(pushed) * 100u) << "no partial frame enqueued";
}

TEST(TxQueue, ConsumeIsBounded) {
  rso_txq_t q;
  rso_txq_init(&q);
  const uint8_t b[3] = {1, 2, 3};
  rso_txq_push(&q, b, 3);
  rso_txq_consume(&q, 100);
  EXPECT_EQ(q.len, 0u);
  const uint8_t* d = nullptr;
  EXPECT_EQ(rso_txq_peek(&q, &d), 0u);
}
