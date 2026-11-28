#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <vector>

#include "golden_vectors.inc"
#include "rso_proto/wire.h"

namespace {

std::uint32_t lcg(std::uint32_t& s) { return s = s * 1664525u + 1013904223u; }

rso_packet_t make_packet(std::uint8_t type, std::uint16_t seq, std::uint8_t len,
                         std::uint8_t fill) {
  rso_packet_t p{};
  p.version = RSO_PROTO_VERSION;
  p.type = type;
  p.seq = seq;
  p.len = len;
  for (std::uint8_t i = 0; i < len; ++i) p.payload[i] = static_cast<std::uint8_t>(fill + i);
  return p;
}

std::vector<std::uint8_t> encode(const rso_packet_t& p) {
  std::vector<std::uint8_t> f(RSO_MAX_FRAME);
  f.resize(rso_frame_encode(&p, f.data(), f.size()));
  return f;
}

struct Feed {
  std::vector<rso_packet_t> packets;
  std::vector<rso_dec_result_t> errors;
};

Feed feed(rso_decoder_t& d, const std::vector<std::uint8_t>& bytes) {
  Feed out;
  for (std::uint8_t b : bytes) {
    rso_packet_t p{};
    const rso_dec_result_t r = rso_decoder_feed(&d, b, &p);
    if (r == RSO_DEC_PACKET) {
      out.packets.push_back(p);
    } else if (r != RSO_DEC_NONE) {
      out.errors.push_back(r);
    }
    EXPECT_LE(d.len, sizeof d.buf);
  }
  return out;
}

bool same(const rso_packet_t& a, const rso_packet_t& b) {
  return a.type == b.type && a.seq == b.seq && a.len == b.len &&
         std::memcmp(a.payload, b.payload, a.len) == 0;
}

}  // namespace

TEST(Wire, SizesAreBounded) {
  EXPECT_EQ(RSO_MAX_PACKET, 57u);
  EXPECT_EQ(RSO_MAX_ENCODED, 58u);
  EXPECT_EQ(RSO_MAX_FRAME, 59u);
}

TEST(Wire, RoundTripAllPayloadLengths) {
  for (std::uint8_t len = 0; len <= RSO_MAX_PAYLOAD; ++len) {
    const auto p = make_packet(0x10, static_cast<std::uint16_t>(len * 1000u), len, 0);
    const auto f = encode(p);
    ASSERT_FALSE(f.empty());
    ASSERT_LE(f.size(), RSO_MAX_FRAME);
    ASSERT_EQ(f.back(), 0u);
    rso_decoder_t d;
    rso_decoder_init(&d);
    const auto r = feed(d, f);
    ASSERT_EQ(r.packets.size(), 1u);
    EXPECT_TRUE(same(r.packets[0], p));
    EXPECT_TRUE(r.errors.empty());
  }
}

TEST(Wire, EncoderRejectsInvalidPackets) {
  std::uint8_t buf[RSO_MAX_FRAME];
  auto p = make_packet(0x10, 1, 10, 0);
  p.len = RSO_MAX_PAYLOAD + 1;
  EXPECT_EQ(rso_frame_encode(&p, buf, sizeof buf), 0u);
  p = make_packet(0x10, 1, 10, 0);
  p.version = 2;
  EXPECT_EQ(rso_frame_encode(&p, buf, sizeof buf), 0u);
  p = make_packet(0x10, 1, 10, 0);
  EXPECT_EQ(rso_frame_encode(&p, buf, 5), 0u) << "capacity enforced";
}

TEST(Wire, ResynchronizesAfterGarbage) {
  rso_decoder_t d;
  rso_decoder_init(&d);
  std::vector<std::uint8_t> stream{0x37, 0x99, 0x01, 0x42};  // garbage, no delimiter
  const auto p = make_packet(0x11, 7, 8, 3);
  auto f = encode(p);
  stream.push_back(0x00);  // sender-side flush delimiter
  stream.insert(stream.end(), f.begin(), f.end());
  const auto r = feed(d, stream);
  ASSERT_EQ(r.packets.size(), 1u);
  EXPECT_TRUE(same(r.packets[0], p));
  EXPECT_EQ(r.errors.size(), 1u) << "the garbage run is reported once";
}

TEST(Wire, OversizeRunIsDiscardedUntilDelimiter) {
  rso_decoder_t d;
  rso_decoder_init(&d);
  std::vector<std::uint8_t> stream(500, 0xAB);  // no delimiter for 500 bytes
  stream.push_back(0x00);
  const auto p = make_packet(0x10, 3, 14, 9);
  const auto f = encode(p);
  stream.insert(stream.end(), f.begin(), f.end());
  const auto r = feed(d, stream);
  ASSERT_EQ(r.errors.size(), 1u);
  EXPECT_EQ(r.errors[0], RSO_DEC_ERR_OVERSIZE);
  ASSERT_EQ(r.packets.size(), 1u);
  EXPECT_TRUE(same(r.packets[0], p));
  EXPECT_EQ(d.stats.oversize, 1u);
}

TEST(Wire, PartialReadsInRandomChunks) {
  std::vector<rso_packet_t> sent;
  std::vector<std::uint8_t> stream;
  std::uint32_t s = 5;
  for (int i = 0; i < 300; ++i) {
    const auto p = make_packet(0x90, static_cast<std::uint16_t>(i),
                               static_cast<std::uint8_t>(lcg(s) % (RSO_MAX_PAYLOAD + 1)),
                               static_cast<std::uint8_t>(lcg(s)));
    sent.push_back(p);
    const auto f = encode(p);
    stream.insert(stream.end(), f.begin(), f.end());
  }
  rso_decoder_t d;
  rso_decoder_init(&d);
  std::vector<rso_packet_t> got;
  std::size_t i = 0;
  while (i < stream.size()) {
    const std::size_t chunk = 1 + lcg(s) % 17;
    std::vector<std::uint8_t> part(
        stream.begin() + static_cast<long>(i),
        stream.begin() + static_cast<long>(std::min(stream.size(), i + chunk)));
    const auto r = feed(d, part);
    got.insert(got.end(), r.packets.begin(), r.packets.end());
    ASSERT_TRUE(r.errors.empty());
    i += chunk;
  }
  ASSERT_EQ(got.size(), sent.size());
  for (std::size_t k = 0; k < sent.size(); ++k) EXPECT_TRUE(same(got[k], sent[k]));
}

TEST(Wire, EmptyFramesAreHarmless) {
  rso_decoder_t d;
  rso_decoder_init(&d);
  const auto r = feed(d, {0x00, 0x00, 0x00});
  EXPECT_TRUE(r.packets.empty());
  EXPECT_TRUE(r.errors.empty());
  EXPECT_EQ(d.stats.empty_frames, 3u);
}

TEST(Wire, TruncatedFrameDoesNotPoisonTheNext) {
  const auto a = encode(make_packet(0x10, 1, 14, 1));
  const auto b = make_packet(0x10, 2, 14, 2);
  const auto fb = encode(b);
  std::vector<std::uint8_t> stream(a.begin(), a.begin() + 8);  // cut mid-frame
  stream.push_back(0x00);
  stream.insert(stream.end(), fb.begin(), fb.end());
  rso_decoder_t d;
  rso_decoder_init(&d);
  const auto r = feed(d, stream);
  ASSERT_EQ(r.packets.size(), 1u);
  EXPECT_TRUE(same(r.packets[0], b));
  EXPECT_EQ(r.errors.size(), 1u);
}

TEST(Wire, EverySingleBitCorruptionIsRejected) {
  const auto p = make_packet(0x10, 0xBEEF, 14, 0x40);
  const auto f = encode(p);
  for (std::size_t i = 0; i + 1 < f.size(); ++i) {  // keep the delimiter
    for (int bit = 0; bit < 8; ++bit) {
      auto g = f;
      g[i] ^= static_cast<std::uint8_t>(1u << bit);
      rso_decoder_t d;
      rso_decoder_init(&d);
      const auto r = feed(d, g);
      ASSERT_TRUE(r.packets.empty()) << "byte " << i << " bit " << bit;
    }
  }
}

TEST(Wire, GoldenInvalidFramesGiveExpectedError) {
  for (const auto& c : golden::kInvalid) {
    rso_decoder_t d;
    rso_decoder_init(&d);
    const auto r = feed(d, c.frame);
    EXPECT_TRUE(r.packets.empty()) << c.name;
    ASSERT_FALSE(r.errors.empty()) << c.name;
    EXPECT_EQ(r.errors[0], c.expect) << c.name;
  }
}

TEST(Wire, SequenceComparisonIsSerialArithmetic) {
  EXPECT_TRUE(rso_seq_newer(1, 0));
  EXPECT_FALSE(rso_seq_newer(0, 1));
  EXPECT_FALSE(rso_seq_newer(5, 5)) << "duplicate";
  EXPECT_TRUE(rso_seq_newer(0, 0xFFFF)) << "wrap";
  EXPECT_TRUE(rso_seq_newer(10, 0xFFF0));
  EXPECT_FALSE(rso_seq_newer(0xFFF0, 10));
  EXPECT_TRUE(rso_seq_newer(0x7FFF, 0));
  EXPECT_FALSE(rso_seq_newer(0x8000, 0)) << "half-range: treated as old";
}

TEST(Wire, FieldConversionsAreTwosComplement) {
  EXPECT_EQ(rso_u32_to_i32(0xFFFFFFFFu), -1);
  EXPECT_EQ(rso_u32_to_i32(0x80000000u), INT32_MIN);
  EXPECT_EQ(rso_i32_to_u32(-1), 0xFFFFFFFFu);
  EXPECT_EQ(rso_u16_to_i16(0x8000u), INT16_MIN);
  EXPECT_EQ(rso_i16_to_u16(-950), static_cast<std::uint16_t>(65536 - 950));
  std::uint8_t b[4];
  rso_put_u32(b, 0x11223344u);
  EXPECT_EQ(b[0], 0x44) << "little-endian";
  EXPECT_EQ(rso_get_u32(b), 0x11223344u);
}
