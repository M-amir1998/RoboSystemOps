#include "rso_sim/faulty_link.hpp"

#include <algorithm>

namespace rso::sim {

void FaultyLink::write(std::span<const std::uint8_t> bytes, double now_s) {
  counters_.bytes_written += bytes.size();
  if (bytes.empty()) return;
  if (!faults_.connected) {
    counters_.bytes_dropped_disconnected += bytes.size();
    return;
  }
  // Random draws happen in a fixed order per write, so a scenario replays exactly.
  const bool drop = faults_.drop_probability > 0.0 && rng_.bernoulli(faults_.drop_probability);
  const double jitter = faults_.jitter_s > 0.0 ? rng_.uniform(0.0, faults_.jitter_s) : 0.0;
  if (drop) {
    ++counters_.chunks_dropped;
    return;
  }
  Chunk c{std::max(last_due_s_, now_s + faults_.latency_s + jitter),
          std::vector<std::uint8_t>(bytes.begin(), bytes.end())};
  if (faults_.corrupt_byte_probability > 0.0) {
    for (auto& b : c.bytes) {
      if (rng_.bernoulli(faults_.corrupt_byte_probability)) {
        b ^= static_cast<std::uint8_t>(1u << (rng_.next_u64() % 8u));
        ++counters_.bytes_corrupted;
      }
    }
  }
  last_due_s_ = c.due_s;
  queued_ += c.bytes.size();
  queue_.push_back(std::move(c));
}

void FaultyLink::inject(std::span<const std::uint8_t> bytes, double now_s) {
  counters_.bytes_injected += bytes.size();
  Chunk c{std::max(last_due_s_, now_s), std::vector<std::uint8_t>(bytes.begin(), bytes.end())};
  last_due_s_ = c.due_s;
  queued_ += c.bytes.size();
  queue_.push_back(std::move(c));
}

void FaultyLink::deliver(double now_s,
                         const std::function<void(std::span<const std::uint8_t>)>& sink) {
  while (!queue_.empty() && queue_.front().due_s <= now_s) {
    Chunk c = std::move(queue_.front());
    queue_.pop_front();
    queued_ -= c.bytes.size();
    counters_.bytes_delivered += c.bytes.size();
    sink(c.bytes);
  }
}

}  // namespace rso::sim
