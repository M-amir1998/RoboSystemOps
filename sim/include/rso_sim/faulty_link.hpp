// One direction of a byte link (host->MCU or MCU->host) with deterministic fault injection:
// latency + jitter (FIFO, never reordered, like a UART), whole-chunk loss, per-byte corruption,
// disconnect windows, and raw injection (garbage, oversized runs, replayed frames).
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <span>
#include <vector>

#include "rso_sim/prng.hpp"

namespace rso::sim {

struct LinkFaults {
  double latency_s{0.0005};
  double jitter_s{0.0};
  double drop_probability{0.0};          // per written chunk (a frame, typically)
  double corrupt_byte_probability{0.0};  // per byte: one random bit flipped
  bool connected{true};
};

struct LinkCounters {
  std::uint64_t bytes_written{0};
  std::uint64_t bytes_delivered{0};
  std::uint64_t chunks_dropped{0};
  std::uint64_t bytes_dropped_disconnected{0};
  std::uint64_t bytes_corrupted{0};
  std::uint64_t bytes_injected{0};
};

class FaultyLink {
 public:
  explicit FaultyLink(std::uint64_t seed) : rng_(seed) {}

  void write(std::span<const std::uint8_t> bytes, double now_s);
  /// Bytes that bypass the fault model (scenario injection of hostile/garbage traffic).
  void inject(std::span<const std::uint8_t> bytes, double now_s);
  /// Deliver every chunk due at or before now_s, in order.
  void deliver(double now_s, const std::function<void(std::span<const std::uint8_t>)>& sink);

  LinkFaults& faults() noexcept { return faults_; }
  [[nodiscard]] const LinkCounters& counters() const noexcept { return counters_; }
  [[nodiscard]] std::size_t queued_bytes() const noexcept { return queued_; }

 private:
  struct Chunk {
    double due_s;
    std::vector<std::uint8_t> bytes;
  };
  Prng rng_;
  LinkFaults faults_{};
  LinkCounters counters_{};
  std::deque<Chunk> queue_{};
  double last_due_s_{0.0};
  std::size_t queued_{0};
};

}  // namespace rso::sim
