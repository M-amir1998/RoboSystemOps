// Deterministic mutation fuzz smoke test for the streaming decoder (runs in every build; the
// optional libFuzzer target in protocol/fuzz/ explores further). Invariants checked per byte:
//   * the decoder's buffer never exceeds its capacity;
//   * every reported packet is version 1, has len <= RSO_MAX_PAYLOAD and a matching CRC (implied
//     by RSO_DEC_PACKET) - mutated frames are never silently accepted as their original;
//   * after any garbage, one delimiter restores synchronization for the next valid frame.
#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <vector>

#include "golden_vectors.inc"
#include "rso_proto/wire.h"

namespace {

struct Rng {
  std::uint64_t s;
  std::uint32_t next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<std::uint32_t>(s >> 11);
  }
  std::uint32_t below(std::uint32_t n) { return n ? next() % n : 0; }
};

void mutate(std::vector<std::uint8_t>& f, Rng& r) {
  switch (r.below(6)) {
    case 0:  // bit flip
      if (!f.empty())
        f[r.below(static_cast<std::uint32_t>(f.size()))] ^=
            static_cast<std::uint8_t>(1u << r.below(8));
      break;
    case 1:  // random byte
      if (!f.empty())
        f[r.below(static_cast<std::uint32_t>(f.size()))] = static_cast<std::uint8_t>(r.next());
      break;
    case 2:  // insert
      f.insert(f.begin() + r.below(static_cast<std::uint32_t>(f.size() + 1)),
               static_cast<std::uint8_t>(r.next()));
      break;
    case 3:  // delete
      if (!f.empty()) f.erase(f.begin() + r.below(static_cast<std::uint32_t>(f.size())));
      break;
    case 4:  // truncate
      f.resize(r.below(static_cast<std::uint32_t>(f.size() + 1)));
      break;
    default:  // duplicate a segment (models retransmission/echo)
      if (f.size() > 2) {
        const auto a = r.below(static_cast<std::uint32_t>(f.size() - 1));
        const auto len = 1 + r.below(static_cast<std::uint32_t>(f.size() - a));
        std::vector<std::uint8_t> seg(f.begin() + a, f.begin() + a + len);
        f.insert(f.end(), seg.begin(), seg.end());
      }
  }
}

}  // namespace

TEST(Fuzz, MutatedGoldenFramesNeverBreakInvariants) {
  rso_packet_t sentinel{};
  sentinel.version = RSO_PROTO_VERSION;
  sentinel.type = 0x11;
  sentinel.seq = 4242;
  sentinel.len = 8;
  std::memset(sentinel.payload, 0x5C, sentinel.len);
  std::vector<std::uint8_t> sframe(RSO_MAX_FRAME);
  sframe.resize(rso_frame_encode(&sentinel, sframe.data(), sframe.size()));

  Rng rng{0x9E3779B97F4A7C15ull};
  rso_decoder_t d;
  rso_decoder_init(&d);
  std::uint64_t accepted_mutants = 0;
  constexpr int kIterations = 30000;
  for (int it = 0; it < kIterations; ++it) {
    const auto& base =
        golden::kMessages[rng.below(static_cast<std::uint32_t>(golden::kMessages.size()))].frame;
    auto f = base;
    const auto n_mut = 1 + rng.below(4);
    for (std::uint32_t k = 0; k < n_mut; ++k) mutate(f, rng);
    rso_packet_t p{};
    for (std::uint8_t b : f) {
      if (rso_decoder_feed(&d, b, &p) == RSO_DEC_PACKET) {
        ASSERT_EQ(p.version, RSO_PROTO_VERSION);
        ASSERT_LE(p.len, RSO_MAX_PAYLOAD);
        ++accepted_mutants;  // only possible if the mutation reproduced some valid frame
      }
      ASSERT_LE(d.len, sizeof d.buf);
    }
    // Resynchronize and verify the next good frame always gets through.
    rso_decoder_feed(&d, 0x00, &p);
    int got = 0;
    for (std::uint8_t b : sframe) {
      if (rso_decoder_feed(&d, b, &p) == RSO_DEC_PACKET) {
        ++got;
        ASSERT_EQ(p.seq, sentinel.seq);
        ASSERT_EQ(std::memcmp(p.payload, sentinel.payload, sentinel.len), 0);
      }
    }
    ASSERT_EQ(got, 1) << "iteration " << it;
  }
  // Mutations such as "duplicate a whole frame" legitimately re-create valid frames; anything
  // else would need a CRC-32C collision. Record the count for visibility.
  RecordProperty("accepted_mutants", static_cast<int>(accepted_mutants));
  EXPECT_LT(accepted_mutants, static_cast<std::uint64_t>(kIterations / 10));
}

TEST(Fuzz, PureNoiseStreamYieldsNoPackets) {
  Rng rng{12345};
  rso_decoder_t d;
  rso_decoder_init(&d);
  std::uint32_t packets = 0;
  for (int i = 0; i < 1'000'000; ++i) {
    rso_packet_t p{};
    // Bias towards 0x00 so that many short candidate frames are formed and validated.
    const std::uint8_t b = (rng.below(16) == 0) ? 0 : static_cast<std::uint8_t>(rng.next());
    if (rso_decoder_feed(&d, b, &p) == RSO_DEC_PACKET) ++packets;
  }
  EXPECT_EQ(packets, 0u) << "random noise must not produce CRC-valid packets";
  EXPECT_GT(d.stats.crc_errors + d.stats.short_frames + d.stats.cobs_errors, 1000u);
}
