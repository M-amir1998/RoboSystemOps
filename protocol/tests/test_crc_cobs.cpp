#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>

#include "golden_vectors.inc"
#include "rso_proto/cobs.h"
#include "rso_proto/crc32c.h"

namespace {
std::uint32_t lcg(std::uint32_t& s) { return s = s * 1664525u + 1013904223u; }
}  // namespace

TEST(Crc32c, PublishedCheckValue) {
  const char* s = "123456789";
  EXPECT_EQ(rso_crc32c(reinterpret_cast<const std::uint8_t*>(s), 9), golden::kCrcCheck);
  EXPECT_EQ(golden::kCrcCheck, 0xE3069283u);
}

TEST(Crc32c, EmptyAndNull) {
  EXPECT_EQ(rso_crc32c(nullptr, 0), 0u);
  const std::uint8_t b = 0;
  EXPECT_EQ(rso_crc32c(&b, 0), 0u);
}

TEST(Crc32c, DetectsEverySingleBitErrorInMaxPacket) {
  std::vector<std::uint8_t> data(53);
  std::uint32_t s = 1;
  for (auto& b : data) b = static_cast<std::uint8_t>(lcg(s) >> 24);
  const std::uint32_t ref = rso_crc32c(data.data(), data.size());
  for (std::size_t i = 0; i < data.size(); ++i) {
    for (int bit = 0; bit < 8; ++bit) {
      data[i] ^= static_cast<std::uint8_t>(1u << bit);
      ASSERT_NE(rso_crc32c(data.data(), data.size()), ref) << "byte " << i << " bit " << bit;
      data[i] ^= static_cast<std::uint8_t>(1u << bit);
    }
  }
}

TEST(Crc32c, DetectsBurstErrorsUpTo32Bits) {
  std::vector<std::uint8_t> data(53, 0x5A);
  const std::uint32_t ref = rso_crc32c(data.data(), data.size());
  std::uint32_t s = 7;
  for (int trial = 0; trial < 5000; ++trial) {
    auto copy = data;
    const std::size_t start = lcg(s) % (copy.size() - 4);
    std::uint32_t pattern = lcg(s) | 1u;  // non-zero burst within 4 bytes
    for (int k = 0; k < 4; ++k) copy[start + k] ^= static_cast<std::uint8_t>(pattern >> (8 * k));
    ASSERT_NE(rso_crc32c(copy.data(), copy.size()), ref);
  }
}

TEST(Cobs, GoldenVectorsEncodeAndDecode) {
  for (const auto& c : golden::kCobs) {
    std::vector<std::uint8_t> enc(RSO_COBS_MAX_ENCODED(c.decoded.size()));
    const std::size_t n =
        rso_cobs_encode(c.decoded.data(), c.decoded.size(), enc.data(), enc.size());
    enc.resize(n);
    EXPECT_EQ(enc, c.encoded);
    std::vector<std::uint8_t> dec(c.decoded.size() + 1);
    std::size_t m = 0;
    ASSERT_TRUE(rso_cobs_decode(c.encoded.data(), c.encoded.size(), dec.data(), dec.size(), &m));
    dec.resize(m);
    EXPECT_EQ(dec, c.decoded);
  }
}

TEST(Cobs, AcceptsCanonicalShortFormOfFullBlock) {
  // Some encoders omit the trailing code after a final full block; both forms decode the same.
  std::vector<std::uint8_t> enc{0xFF};
  for (int i = 1; i < 255; ++i) enc.push_back(static_cast<std::uint8_t>(i));
  std::vector<std::uint8_t> dec(300);
  std::size_t m = 0;
  ASSERT_TRUE(rso_cobs_decode(enc.data(), enc.size(), dec.data(), dec.size(), &m));
  EXPECT_EQ(m, 254u);
}

TEST(Cobs, RejectsMalformedInput) {
  std::uint8_t out[64];
  std::size_t m = 0;
  const std::uint8_t zero_code[] = {0x00, 0x11};
  const std::uint8_t overrun[] = {0x05, 0x11, 0x22};
  const std::uint8_t zero_inside[] = {0x03, 0x11, 0x00};
  EXPECT_FALSE(rso_cobs_decode(zero_code, sizeof zero_code, out, sizeof out, &m));
  EXPECT_FALSE(rso_cobs_decode(overrun, sizeof overrun, out, sizeof out, &m));
  EXPECT_FALSE(rso_cobs_decode(zero_inside, sizeof zero_inside, out, sizeof out, &m));
  const std::uint8_t ok[] = {0x03, 0x11, 0x22, 0x02, 0x33};
  EXPECT_FALSE(rso_cobs_decode(ok, sizeof ok, out, 3, &m)) << "output capacity enforced";
  EXPECT_FALSE(rso_cobs_decode(nullptr, 0, out, sizeof out, &m));
}

TEST(Cobs, EncoderRejectsSmallBuffer) {
  const std::uint8_t in[10] = {1, 2, 3};
  std::uint8_t out[10];
  EXPECT_EQ(rso_cobs_encode(in, sizeof in, out, sizeof out), 0u);
}

TEST(Cobs, RandomRoundTripsNeverContainZero) {
  std::uint32_t s = 99;
  for (int trial = 0; trial < 2000; ++trial) {
    std::vector<std::uint8_t> in(lcg(s) % 600);
    for (auto& b : in) b = (lcg(s) % 4 == 0) ? 0 : static_cast<std::uint8_t>(lcg(s) >> 24);
    std::vector<std::uint8_t> enc(RSO_COBS_MAX_ENCODED(in.size()));
    const std::size_t n = rso_cobs_encode(in.data(), in.size(), enc.data(), enc.size());
    ASSERT_GT(n, 0u);
    ASSERT_LE(n, RSO_COBS_MAX_ENCODED(in.size()));
    ASSERT_TRUE(std::none_of(enc.begin(), enc.begin() + static_cast<long>(n),
                             [](std::uint8_t b) { return b == 0; }));
    std::vector<std::uint8_t> dec(in.size() + 1);
    std::size_t m = 0;
    ASSERT_TRUE(rso_cobs_decode(enc.data(), n, dec.data(), dec.size(), &m));
    dec.resize(m);
    ASSERT_EQ(dec, in);
  }
}
