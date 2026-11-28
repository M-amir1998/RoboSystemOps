#include "rso_host/transport_client.hpp"

#include <array>
#include <cmath>

namespace rso::host {

TransportClient::TransportClient(ByteSink& sink, TransportConfig cfg)
    : sink_(sink), cfg_(cfg), nonce_(cfg.nonce_seed) {
  rso_decoder_init(&rx_);
}

template <typename T>
void TransportClient::push_bounded(std::deque<T>& q, T v) {
  if (q.size() >= cfg_.max_queued_events) {
    q.pop_front();
    ++status_.counters.dropped_events;
  }
  q.push_back(v);
}

void TransportClient::send_packet(rso_packet_t& p) {
  p.seq = tx_seq_++;
  std::array<std::uint8_t, RSO_MAX_FRAME + 1> frame{};
  frame[0] = 0x00;  // leading delimiter flushes any partial frame at the receiver
  const std::size_t n = rso_frame_encode(&p, frame.data() + 1, frame.size() - 1);
  if (n == 0) return;
  sink_.write(std::span<const std::uint8_t>(frame.data(), n + 1));
  ++status_.counters.tx_frames;
}

void TransportClient::send_hello(SteadyTime now) {
  // xorshift32: a new nonce per attempt so a late HELLO_ACK of an old attempt is ignored.
  nonce_ ^= nonce_ << 13;
  nonce_ ^= nonce_ >> 17;
  nonce_ ^= nonce_ << 5;
  pending_nonce_ = nonce_;
  rso_msg_hello_t m{pending_nonce_, static_cast<std::uint8_t>(RSO_PROTO_VERSION)};
  rso_packet_t p;
  rso_msg_hello_encode(&m, &p);
  send_packet(p);
  next_hello_ = now + cfg_.hello_retry;
}

void TransportClient::connect(SteadyTime now) {
  status_.state = LinkState::kHandshaking;
  status_.session_id = 0;
  status_.telemetry_fresh = false;
  rso_decoder_reset(&rx_);
  pending_.clear();
  ++status_.counters.handshakes;
  send_hello(now);
}

void TransportClient::lose_link(SteadyTime now) {
  ++status_.counters.link_losses;
  status_.state = LinkState::kDisconnected;
  status_.session_id = 0;
  status_.telemetry_fresh = false;
  connect(now);  // re-handshake immediately; the firmware will be DISARMED in the new session
}

void TransportClient::on_bytes(std::span<const std::uint8_t> data, SteadyTime now) {
  for (std::uint8_t b : data) {
    rso_packet_t p;
    if (rso_decoder_feed(&rx_, b, &p) == RSO_DEC_PACKET) {
      ++status_.counters.rx_packets;
      handle(p, now);
    }
  }
  status_.rx_stats = rx_.stats;
}

void TransportClient::handle(const rso_packet_t& p, SteadyTime now) {
  switch (p.type) {
    case RSO_MSG_HELLO_ACK: {
      rso_msg_hello_ack_t a;
      if (!rso_msg_hello_ack_decode(&p, &a) || status_.state != LinkState::kHandshaking ||
          a.host_nonce != pending_nonce_) {
        ++status_.counters.unexpected_packets;
        return;
      }
      if (a.proto_version != RSO_PROTO_VERSION) {
        status_.state = LinkState::kVersionMismatch;
        return;
      }
      status_.firmware = a;
      status_.session_id = a.session_id;
      status_.state = LinkState::kConnected;
      status_.telemetry_received = now;  // freshness clock starts at the handshake
      status_.telemetry_fresh = true;
      next_heartbeat_ = now;
      return;
    }
    case RSO_MSG_TELEMETRY: {
      rso_msg_telemetry_t t;
      if (!rso_msg_telemetry_decode(&p, &t)) break;
      status_.telemetry = t;
      status_.telemetry_received = now;
      if (status_.state == LinkState::kConnected) status_.telemetry_fresh = true;
      return;
    }
    case RSO_MSG_DIAG: {
      rso_msg_diag_t d;
      if (!rso_msg_diag_decode(&p, &d)) break;
      status_.diag = d;
      return;
    }
    case RSO_MSG_FAULT_EVENT: {
      rso_msg_fault_event_t e;
      if (!rso_msg_fault_event_decode(&p, &e)) break;
      push_bounded(faults_, e);
      return;
    }
    case RSO_MSG_ACK: {
      rso_msg_ack_t a;
      if (!rso_msg_ack_decode(&p, &a)) break;
      for (auto it = pending_.begin(); it != pending_.end(); ++it) {
        if (it->type == a.acked_type && it->seq == a.acked_seq) {
          push_bounded(results_, ControlResult{a.acked_type, a.acked_seq, a.result, false});
          pending_.erase(it);
          return;
        }
      }
      ++status_.counters.unexpected_packets;  // late ACK after timeout, or for another host
      return;
    }
    default:
      break;
  }
  ++status_.counters.unexpected_packets;
}

void TransportClient::tick(SteadyTime now) {
  switch (status_.state) {
    case LinkState::kDisconnected:
      connect(now);
      break;
    case LinkState::kHandshaking:
      if (now >= next_hello_) send_hello(now);
      break;
    case LinkState::kConnected:
      if (now - status_.telemetry_received > cfg_.telemetry_timeout) {
        lose_link(now);
        break;
      }
      if (now >= next_heartbeat_) {
        rso_msg_heartbeat_t h{
            status_.session_id,
            static_cast<std::uint32_t>(
                std::chrono::duration_cast<std::chrono::milliseconds>(now).count())};
        rso_packet_t p;
        rso_msg_heartbeat_encode(&h, &p);
        send_packet(p);
        next_heartbeat_ = now + cfg_.heartbeat_period;
      }
      break;
    case LinkState::kVersionMismatch:
      break;  // terminal until an operator intervenes
  }
  for (auto it = pending_.begin(); it != pending_.end();) {
    if (now >= it->deadline) {
      push_bounded(results_, ControlResult{it->type, it->seq, 0xFF, true});
      it = pending_.erase(it);
    } else {
      ++it;
    }
  }
}

bool TransportClient::send_wheel_speeds(WheelSpeeds s, SteadyTime now) {
  (void)now;
  if (status_.state != LinkState::kConnected || !std::isfinite(s.left_rad_s) ||
      !std::isfinite(s.right_rad_s)) {
    ++status_.counters.commands_refused_locally;
    return false;
  }
  const double l = std::round(s.left_rad_s * 1000.0);
  const double r = std::round(s.right_rad_s * 1000.0);
  const double lim = static_cast<double>(cfg_.max_wheel_mrad_s);
  if (std::abs(l) > lim || std::abs(r) > lim) {
    ++status_.counters.commands_refused_locally;  // the arbiter must have limited it already
    return false;
  }
  rso_msg_wheel_cmd_t m{status_.session_id, static_cast<std::int32_t>(l),
                        static_cast<std::int32_t>(r), cfg_.command_ttl_ms};
  rso_packet_t p;
  rso_msg_wheel_cmd_encode(&m, &p);
  send_packet(p);
  ++status_.counters.commands_sent;
  return true;
}

std::optional<std::uint16_t> TransportClient::request(rso_msg_type_t type, SteadyTime now) {
  rso_packet_t p;
  switch (type) {
    case RSO_MSG_ESTOP: {
      rso_msg_estop_t m{1};
      rso_msg_estop_encode(&m, &p);
      break;
    }
    case RSO_MSG_ARM:
    case RSO_MSG_CLEAR_FAULTS:
      if (status_.state != LinkState::kConnected) return std::nullopt;
      [[fallthrough]];
    case RSO_MSG_DISARM: {
      rso_msg_session_t m{status_.session_id};
      rso_msg_session_encode(static_cast<std::uint8_t>(type), &m, &p);
      break;
    }
    default:
      return std::nullopt;
  }
  if (pending_.size() >= cfg_.max_pending) pending_.erase(pending_.begin());
  send_packet(p);
  pending_.push_back({p.type, p.seq, now + cfg_.ack_timeout});
  return p.seq;
}

std::optional<std::uint16_t> TransportClient::request_config(std::uint16_t command_timeout_ms,
                                                             std::int32_t max_wheel_mrad_s,
                                                             SteadyTime now) {
  if (status_.state != LinkState::kConnected) return std::nullopt;
  rso_msg_config_set_t m{status_.session_id, command_timeout_ms, max_wheel_mrad_s};
  rso_packet_t p;
  rso_msg_config_set_encode(&m, &p);
  if (pending_.size() >= cfg_.max_pending) pending_.erase(pending_.begin());
  send_packet(p);
  pending_.push_back({p.type, p.seq, now + cfg_.ack_timeout});
  return p.seq;
}

std::optional<ControlResult> TransportClient::take_result() {
  if (results_.empty()) return std::nullopt;
  ControlResult r = results_.front();
  results_.pop_front();
  return r;
}

std::vector<rso_msg_fault_event_t> TransportClient::take_fault_events() {
  std::vector<rso_msg_fault_event_t> out(faults_.begin(), faults_.end());
  faults_.clear();
  return out;
}

}  // namespace rso::host
