// Host side of the firmware wire protocol (docs/interfaces/wire_protocol.md).
//
// - Handshake: HELLO with a fresh nonce until a matching HELLO_ACK arrives; protocol version
//   mismatch stops the client (kVersionMismatch) rather than guessing.
// - Liveness: heartbeat at a fixed period; telemetry freshness is judged on *host* steady time of
//   receipt, never by comparing firmware timestamps with host time.
// - Link loss (telemetry timeout) drops to kDisconnected and re-handshakes with a new session.
//   A new session always leaves the firmware DISARMED, and this client never sends ARM on its
//   own: arming is an explicit request from the supervisor/operator.
// - Control requests (ARM, DISARM, CLEAR_FAULTS, ESTOP, CONFIG) are tracked to their ACK or a
//   timeout; results come out of a bounded queue.
#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <vector>

#include "rso_host/kinematics.hpp"
#include "rso_host/types.hpp"
#include "rso_proto/messages.h"
#include "rso_proto/wire.h"

namespace rso::host {

class ByteSink {
 public:
  virtual ~ByteSink() = default;
  virtual void write(std::span<const std::uint8_t> bytes) = 0;
};

struct TransportConfig {
  Duration hello_retry{250ms};
  Duration heartbeat_period{100ms};
  Duration telemetry_timeout{200ms};
  Duration ack_timeout{300ms};
  std::uint16_t command_ttl_ms{150};
  std::int32_t max_wheel_mrad_s{12000};
  std::uint32_t nonce_seed{0x1234ABCDu};
  std::size_t max_pending{8};
  std::size_t max_queued_events{64};
};

enum class LinkState : std::uint8_t {
  kDisconnected = 0,
  kHandshaking = 1,
  kConnected = 2,
  kVersionMismatch = 3,
};

struct ControlResult {
  std::uint8_t type{0};
  std::uint16_t seq{0};
  std::uint8_t result{0xFF};  // rso_ack_result_t, 0xFF when timed out
  bool timed_out{false};
};

struct TransportCounters {
  std::uint64_t tx_frames{0};
  std::uint64_t rx_packets{0};
  std::uint64_t handshakes{0};
  std::uint64_t link_losses{0};
  std::uint64_t commands_sent{0};
  std::uint64_t commands_refused_locally{0};  // non-finite / out of range / not connected
  std::uint64_t unexpected_packets{0};
  std::uint64_t dropped_events{0};
};

struct LinkStatus {
  LinkState state{LinkState::kDisconnected};
  std::uint32_t session_id{0};
  bool telemetry_fresh{false};
  std::optional<rso_msg_telemetry_t> telemetry{};
  SteadyTime telemetry_received{};
  std::optional<rso_msg_hello_ack_t> firmware{};
  std::optional<rso_msg_diag_t> diag{};
  TransportCounters counters{};
  rso_decoder_stats_t rx_stats{};
};

class TransportClient {
 public:
  TransportClient(ByteSink& sink, TransportConfig cfg);

  /// Begin (or restart) the handshake. Any previous session is abandoned.
  void connect(SteadyTime now);
  void on_bytes(std::span<const std::uint8_t> data, SteadyTime now);
  /// Periodic: handshake retries, heartbeats, telemetry freshness, ACK timeouts.
  void tick(SteadyTime now);

  /// Encode and send a wheel command. Returns false (nothing sent) when not connected, when a
  /// value is non-finite or above the configured limit.
  bool send_wheel_speeds(WheelSpeeds s, SteadyTime now);
  /// Send a control message. ESTOP and DISARM are sent even without a session (the firmware
  /// accepts them from any session). Returns the sequence number used, if sent.
  std::optional<std::uint16_t> request(rso_msg_type_t type, SteadyTime now);
  std::optional<std::uint16_t> request_config(std::uint16_t command_timeout_ms,
                                              std::int32_t max_wheel_mrad_s, SteadyTime now);

  std::optional<ControlResult> take_result();
  std::vector<rso_msg_fault_event_t> take_fault_events();
  [[nodiscard]] const LinkStatus& status() const noexcept { return status_; }

 private:
  struct Pending {
    std::uint8_t type;
    std::uint16_t seq;
    SteadyTime deadline;
  };
  void send_packet(rso_packet_t& p);
  void send_hello(SteadyTime now);
  void handle(const rso_packet_t& p, SteadyTime now);
  void lose_link(SteadyTime now);
  template <typename T>
  void push_bounded(std::deque<T>& q, T v);

  ByteSink& sink_;
  TransportConfig cfg_;
  LinkStatus status_{};
  rso_decoder_t rx_{};
  std::uint16_t tx_seq_{1};
  std::uint32_t nonce_{0};
  std::uint32_t pending_nonce_{0};
  SteadyTime next_hello_{};
  SteadyTime next_heartbeat_{};
  std::vector<Pending> pending_{};
  std::deque<ControlResult> results_{};
  std::deque<rso_msg_fault_event_t> faults_{};
};

}  // namespace rso::host
