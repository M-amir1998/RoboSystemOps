#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <numbers>
#include <optional>
#include <sstream>

#include "rso_fw/firmware.h"
#include "rso_host/arbiter.hpp"
#include "rso_host/kinematics.hpp"
#include "rso_host/mission.hpp"
#include "rso_host/supervisor.hpp"
#include "rso_host/transport_client.hpp"
#include "rso_sim/faulty_link.hpp"
#include "rso_sim/sil.hpp"

namespace rso::sim {
namespace {

using json = nlohmann::json;
using rso::host::ArbiterConfig;
using rso::host::ArbiterOutput;
using rso::host::CommandArbiter;
using rso::host::CommandSource;
using rso::host::Inhibits;
using rso::host::LinkState;
using rso::host::Mission;
using rso::host::MissionManager;
using rso::host::OperatorRequest;
using rso::host::Pose2D;
using rso::host::SafetySupervisor;
using rso::host::SteadyTime;
using rso::host::SupervisorInputs;
using rso::host::TransportClient;
using rso::host::TransportConfig;
using rso::host::Twist2D;
using rso::host::WheelOdometry;

// ---- firmware HAL bound to the plant and the MCU->host link --------------------------------
struct HalCtx {
  std::int64_t t_us{0};
  std::uint32_t offset_us{0};
  double now_s{0.0};
  double duty[2]{0.0, 0.0};
  bool enabled{false};
  bool estop{false};
  RobotPlant* plant{nullptr};
  FaultyLink* f2h{nullptr};
};

std::uint32_t hal_now(void* c) {
  auto* h = static_cast<HalCtx*>(c);
  return static_cast<std::uint32_t>(static_cast<std::uint64_t>(h->t_us) + h->offset_us);
}
std::uint16_t hal_encoder(void* c, std::uint8_t w) {
  auto* h = static_cast<HalCtx*>(c);
  return w == 0 ? h->plant->left().encoder_raw() : h->plant->right().encoder_raw();
}
void hal_motor(void* c, std::uint8_t w, float d) {
  auto* h = static_cast<HalCtx*>(c);
  if (w < 2) h->duty[w] = std::isfinite(d) ? std::clamp(static_cast<double>(d), -1.0, 1.0) : 0.0;
}
void hal_enable(void* c, bool e) {
  auto* h = static_cast<HalCtx*>(c);
  h->enabled = e;
  if (!e) h->duty[0] = h->duty[1] = 0.0;
}
std::size_t hal_tx(void* c, const std::uint8_t* d, std::size_t n) {
  auto* h = static_cast<HalCtx*>(c);
  h->f2h->write(std::span<const std::uint8_t>(d, n), h->now_s);
  return n;  // the simulated UART accepts everything; loss is modelled in the link
}
bool hal_estop(void* c) { return static_cast<HalCtx*>(c)->estop; }

// Host->MCU byte sink that also keeps the last frames for stale-replay injection.
struct H2FSink final : rso::host::ByteSink {
  FaultyLink* link{nullptr};
  const double* now_s{nullptr};
  std::deque<std::vector<std::uint8_t>> recent;
  void write(std::span<const std::uint8_t> bytes) override {
    link->write(bytes, *now_s);
    recent.emplace_back(bytes.begin(), bytes.end());
    if (recent.size() > 40) recent.pop_front();
  }
};

struct Stats {
  std::vector<double> us;
  json summary() const {
    if (us.empty()) return json{{"n", 0}};
    std::vector<double> s = us;
    std::sort(s.begin(), s.end());
    auto pct = [&](double p) {
      const auto idx = static_cast<std::size_t>(std::clamp(p * static_cast<double>(s.size() - 1),
                                                           0.0, static_cast<double>(s.size() - 1)));
      return s[idx];
    };
    return json{{"n", s.size()},
                {"p50_us", pct(0.50)},
                {"p95_us", pct(0.95)},
                {"p99_us", pct(0.99)},
                {"max_us", s.back()}};
  }
};

Pose2D compose(const Pose2D& a, const Pose2D& b) {
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, rso::host::wrap_angle(a.yaw + b.yaw)};
}
Pose2D correction_from(const Pose2D& map_pose, const Pose2D& odom_pose) {
  // T_map_odom = T_map_base * inverse(T_odom_base)
  const double yaw = rso::host::wrap_angle(map_pose.yaw - odom_pose.yaw);
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {map_pose.x - (c * odom_pose.x - s * odom_pose.y),
          map_pose.y - (s * odom_pose.x + c * odom_pose.y), yaw};
}

const char* fw_state_name(std::uint8_t s) {
  return rso_fw_state_name(static_cast<rso_fw_state_t>(s));
}

}  // namespace

SilResult run_sil(const SilConfig& cfg, const std::filesystem::path& out_dir) {
  SilResult result;
  const auto wall_start = std::chrono::steady_clock::now();
  std::filesystem::create_directories(out_dir);
  std::ofstream trace(out_dir / "trace.csv");
  std::ofstream scans(out_dir / "scans.jsonl");
  std::ofstream events(out_dir / "events.jsonl");
  if (!trace || !scans || !events) {
    result.ok = false;
    result.error = "cannot open output files in " + out_dir.string();
    return result;
  }

  // ---- simulation objects ------------------------------------------------------------------
  World world = cfg.world;
  Prng plant_rng(cfg.seed ^ 0x1111);
  Prng sensor_rng(cfg.seed ^ 0x2222);
  Prng loc_rng(cfg.seed ^ 0x3333);
  Prng inject_rng(cfg.seed ^ 0x4444);
  RobotPlant plant(cfg.plant, cfg.start);
  FaultyLink h2f(cfg.seed ^ 0x5555), f2h(cfg.seed ^ 0x6666);
  const LinkFaults nominal_link = h2f.faults();

  HalCtx hal_ctx;
  hal_ctx.offset_us = cfg.fw_clock_offset_us;
  hal_ctx.plant = &plant;
  hal_ctx.f2h = &f2h;
  rso_hal_t hal{};
  hal.ctx = &hal_ctx;
  hal.now_us = hal_now;
  hal.encoder_raw = hal_encoder;
  hal.motor_set = hal_motor;
  hal.motor_enable = hal_enable;
  hal.tx_write = hal_tx;
  hal.estop_asserted = hal_estop;
  rso_fw_config_t fw_cfg;
  rso_fw_default_config(&fw_cfg);
  fw_cfg.boot_id = static_cast<std::uint32_t>(cfg.seed * 2654435761u);
  static rso_fw_t fw;  // large; not on the stack
  if (!rso_fw_init(&fw, &hal, &fw_cfg)) {
    result.ok = false;
    result.error = "firmware init failed";
    return result;
  }

  double now_s = 0.0;
  H2FSink sink;
  sink.link = &h2f;
  sink.now_s = &now_s;
  TransportConfig tcfg;
  tcfg.nonce_seed = static_cast<std::uint32_t>(cfg.seed | 1u);
  TransportClient client(sink, tcfg);
  const rso::host::DiffDriveGeometry geom{cfg.plant.wheel_radius_m, cfg.plant.track_width_m};
  WheelOdometry odom(geom, 2.0 * std::numbers::pi / cfg.plant.motor.counts_per_rev, 2000);
  ArbiterConfig acfg;
  acfg.geometry = geom;
  CommandArbiter arbiter(acfg);
  SafetySupervisor supervisor;
  RoadmapNavigator navigator(cfg.roadmap_nodes, cfg.roadmap_edges, cfg.roadmap);
  MissionManager missions(navigator);
  rso::host::ProtectiveFieldConfig field_cfg;
  field_cfg.sensor_x_m = cfg.plant.lidar.x_m;

  // Host-side state.
  std::optional<Scan> host_scan;
  double host_scan_rx_s = -1e9;
  SteadyTime last_telemetry_rx{};
  Pose2D map_from_odom{cfg.start.x, cfg.start.y, cfg.start.yaw};
  const Pose2D dead_reckoning_frame = map_from_odom;  // fixed at start, never corrected
  // No localization until the first fix arrives (an initial 0 would look 'fresh' at start).
  double last_oracle_s = -std::numeric_limits<double>::infinity();
  double next_oracle_s = 0.0;
  bool host_frozen = false, lidar_dropout = false, loc_lost = false;
  double ros_offset_s = 0.0;
  bool ros_paused = false;
  double ros_time_s = 0.0;
  ArbiterOutput arb_out{};
  rso::host::SupervisorOutputs sup_out{};
  Twist2D mission_cmd{};
  rso::host::FieldResult field{};
  std::size_t next_action = 0;
  struct Teleop {
    double until_s{-1.0};
    Twist2D cmd{};
  } teleop;
  bool teleop_flood = false;
  std::vector<std::vector<std::uint8_t>> captured_h2f;
  rso::host::SupervisorState last_sup_state = rso::host::SupervisorState::kBoot;
  std::vector<bool> fault_active(cfg.faults.size(), false);

  auto event = [&](const std::string& kind, json extra) {
    extra["t"] = std::round(now_s * 1e6) / 1e6;
    extra["kind"] = kind;
    events << extra.dump() << "\n";
  };

  Stats fw_exec, host_exec;
  std::uint8_t last_fw_state = 255;
  std::uint32_t fw_faults_union = 0;
  LinkState last_link = LinkState::kDisconnected;
  rso::host::InhibitReason last_inhibit = rso::host::InhibitReason::kNone;
  double path_length = 0.0, max_dr_error = 0.0, min_clearance = 1e9;
  std::uint64_t collision_onsets = 0;
  bool was_colliding = false;
  double max_abs_wheel_cmd = 0.0;
  GroundTruth prev_truth = plant.truth();

  trace << "t,ros_time,truth_x,truth_y,truth_yaw,truth_v,truth_w,dr_x,dr_y,dr_yaw,loc_x,loc_y,"
           "loc_yaw,mission_v,mission_w,cmd_v,cmd_w,wheel_cmd_l,wheel_cmd_r,fw_setpoint_l,"
           "fw_setpoint_r,fw_meas_l,fw_meas_r,duty_l,duty_r,drive_enabled,fw_state,fw_faults,"
           "sup_state,host_faults,mission_id,mission_state,waypoint,field_scale,clearance,"
           "collision,link_state,telemetry_age_ms,arb_source,arb_inhibit\n";

  const std::int64_t duration_us = static_cast<std::int64_t>(cfg.duration_s * 1e6);
  const std::int64_t trace_period_us = static_cast<std::int64_t>(1e6 / cfg.trace_rate_hz);
  const std::int64_t scan_rec_period_us = static_cast<std::int64_t>(1e6 / cfg.scan_record_rate_hz);
  const std::int64_t lidar_period_us = static_cast<std::int64_t>(1e6 / cfg.plant.lidar.rate_hz);
  client.connect(SteadyTime{});

  for (std::int64_t t_us = 0; t_us <= duration_us; t_us += 1000) {
    now_s = static_cast<double>(t_us) * 1e-6;
    const SteadyTime now = std::chrono::microseconds(t_us);
    hal_ctx.t_us = t_us;
    hal_ctx.now_s = now_s;
    world.set_time(now_s);
    if (!ros_paused) ros_time_s = now_s + ros_offset_s;

    // ---- fault schedule ----------------------------------------------------------------------
    for (std::size_t i = 0; i < cfg.faults.size(); ++i) {
      const auto& f = cfg.faults[i];
      const bool active = now_s >= f.t_s && now_s < f.t_s + f.duration_s;
      const bool started = active && !fault_active[i];
      const bool ended = !active && fault_active[i];
      fault_active[i] = active;
      if (started) event("fault_start", {{"type", f.type}, {"value", f.value}});
      if (ended) event("fault_end", {{"type", f.type}});
      if (!started && !ended && !active) continue;
      const std::string& ty = f.type;
      if (ty == "link_disconnect") {
        h2f.faults().connected = !active;
        f2h.faults().connected = !active;
      } else if (ty == "link_h2f_disconnect") {
        h2f.faults().connected = !active;
      } else if (ty == "link_f2h_disconnect") {
        f2h.faults().connected = !active;
      } else if (ty == "link_drop") {
        h2f.faults().drop_probability = active ? f.value : 0.0;
        f2h.faults().drop_probability = active ? f.value : 0.0;
      } else if (ty == "link_corrupt") {
        h2f.faults().corrupt_byte_probability = active ? f.value : 0.0;
        f2h.faults().corrupt_byte_probability = active ? f.value : 0.0;
      } else if (ty == "link_latency") {
        h2f.faults().latency_s = active ? f.value : nominal_link.latency_s;
        f2h.faults().latency_s = active ? f.value : nominal_link.latency_s;
        h2f.faults().jitter_s = active ? f.value * 0.5 : 0.0;
        f2h.faults().jitter_s = active ? f.value * 0.5 : 0.0;
      } else if (ty == "host_freeze") {
        host_frozen = active;
      } else if (ty == "lidar_dropout") {
        lidar_dropout = active;
      } else if (ty == "encoder_freeze_left") {
        plant.left().set_encoder_frozen(active);
      } else if (ty == "encoder_freeze_right") {
        plant.right().set_encoder_frozen(active);
      } else if (ty == "wheel_stall_left") {
        plant.left().set_stalled(active);
      } else if (ty == "localization_loss") {
        loc_lost = active;
      } else if (ty == "ros_clock_jump" && started) {
        ros_offset_s += f.value;
      } else if (ty == "ros_clock_pause") {
        ros_paused = active;
      } else if (ty == "estop_input") {
        hal_ctx.estop = active;
      } else if (ty == "teleop_flood_unauthorized") {
        teleop_flood = active;
      } else if (started && ty == "inject_garbage_h2f") {
        std::vector<std::uint8_t> g(static_cast<std::size_t>(std::max(1.0, f.value)));
        for (auto& b : g) b = static_cast<std::uint8_t>(1u + inject_rng.next_u64() % 255u);
        g.push_back(0x00);
        h2f.inject(g, now_s);
      } else if (started && ty == "inject_oversize_h2f") {
        std::vector<std::uint8_t> g(static_cast<std::size_t>(std::max(64.0, f.value)), 0x5A);
        g.push_back(0x00);
        h2f.inject(g, now_s);
      } else if (started && ty == "inject_bad_crc_h2f") {
        // A full-speed WHEEL_CMD for the current session with a corrupted checksum.
        rso_msg_wheel_cmd_t m{client.status().session_id, 12000, 12000, 150};
        rso_packet_t p;
        rso_msg_wheel_cmd_encode(&m, &p);
        p.seq = 0x7777;
        std::uint8_t frame[RSO_MAX_FRAME];
        const std::size_t n = rso_frame_encode(&p, frame, sizeof frame);
        for (int k = 0; k < std::max(1, static_cast<int>(f.value)); ++k) {
          std::vector<std::uint8_t> bad(frame, frame + n);
          bad[3] ^= 0x01;  // inside the COBS body: CRC must fail
          h2f.inject(bad, now_s);
        }
      } else if (started && ty == "capture_h2f") {
        captured_h2f.assign(sink.recent.begin(), sink.recent.end());  // snapshot for replay
      } else if (started && ty == "replay_stale_h2f") {
        for (const auto& chunk : captured_h2f) h2f.inject(chunk, now_s);
        event("replay", {{"chunks", captured_h2f.size()}});
      }
    }

    // ---- firmware (200 Hz) -------------------------------------------------------------------
    if (t_us % 5000 == 0) {
      h2f.deliver(now_s,
                  [&](std::span<const std::uint8_t> b) { rso_fw_rx(&fw, b.data(), b.size()); });
      const auto w0 = std::chrono::steady_clock::now();
      rso_fw_step(&fw);
      fw_exec.us.push_back(
          std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - w0).count());
      fw_faults_union |= fw.fault_flags;
      if (static_cast<std::uint8_t>(fw.state) != last_fw_state) {
        last_fw_state = static_cast<std::uint8_t>(fw.state);
        event("fw_state", {{"state", fw_state_name(last_fw_state)},
                           {"fault_flags", fw.fault_flags},
                           {"stop_reason", static_cast<int>(fw.last_stop_reason)}});
      }
    }

    // ---- plant (1 kHz) -----------------------------------------------------------------------
    plant.step(hal_ctx.duty[0], hal_ctx.duty[1], hal_ctx.enabled, 0.001, plant_rng, world);
    const auto& truth = plant.truth();
    path_length += std::hypot(truth.x - prev_truth.x, truth.y - prev_truth.y);
    prev_truth = truth;
    if (plant.in_collision() && !was_colliding) {
      ++collision_onsets;
      event("collision", {{"x", truth.x}, {"y", truth.y}});
    }
    was_colliding = plant.in_collision();

    // ---- LiDAR (10 Hz) -----------------------------------------------------------------------
    if (t_us % lidar_period_us == 0) {
      Scan s = plant.scan(world, ros_time_s, sensor_rng);
      if (!lidar_dropout) {
        host_scan = std::move(s);
        host_scan_rx_s = now_s;
      }
      if (t_us % scan_rec_period_us == 0 && host_scan && host_scan_rx_s == now_s) {
        json r = json::array();
        for (std::size_t i = 0; i < host_scan->ranges.size();
             i += static_cast<std::size_t>(cfg.scan_record_stride)) {
          const double v = static_cast<double>(host_scan->ranges[i]);
          r.push_back(std::isfinite(v) ? std::round(v * 1000.0) / 1000.0 : -1.0);
        }
        scans << json{{"t", now_s},
                      {"truth", {truth.x, truth.y, truth.yaw}},
                      {"angle_min", host_scan->angle_min},
                      {"angle_increment", host_scan->angle_increment * cfg.scan_record_stride},
                      {"ranges", r}}
                     .dump()
              << "\n";
      }
    }

    // ---- host cycle (50 Hz) ------------------------------------------------------------------
    if (t_us % 20000 == 0 && !host_frozen) {
      const auto w0 = std::chrono::steady_clock::now();
      f2h.deliver(now_s, [&](std::span<const std::uint8_t> b) { client.on_bytes(b, now); });
      client.tick(now);
      const auto& st = client.status();
      if (st.state != last_link) {
        event("link_state", {{"state", static_cast<int>(st.state)}, {"session", st.session_id}});
        last_link = st.state;
      }
      for (const auto& fe : client.take_fault_events()) {
        event("fw_fault_event", {{"code", fe.fault_code}, {"flags", fe.fault_flags}});
      }
      if (st.telemetry && st.telemetry_received != last_telemetry_rx) {
        last_telemetry_rx = st.telemetry_received;
        odom.update(st.telemetry->left_pos_ticks, st.telemetry->right_pos_ticks,
                    st.telemetry_received);
      }
      // Localization: oracle stand-in (noisy ground truth -> map->odom correction) or none.
      bool localization_ok = true;
      if (cfg.localization.mode == "oracle") {
        if (!loc_lost && now_s >= next_oracle_s && odom.initialized()) {
          const Pose2D measured{
              truth.x + loc_rng.normal(0.0, cfg.localization.noise_m),
              truth.y + loc_rng.normal(0.0, cfg.localization.noise_m),
              rso::host::wrap_angle(truth.yaw +
                                    loc_rng.normal(0.0, cfg.localization.noise_yaw_rad))};
          map_from_odom = correction_from(measured, odom.pose());
          last_oracle_s = now_s;
          next_oracle_s = now_s + 1.0 / cfg.localization.rate_hz;
        }
        localization_ok = (now_s - last_oracle_s) <= cfg.localization.timeout_s;
      }
      const Pose2D loc = compose(map_from_odom, odom.pose());

      // Operator script.
      OperatorRequest op{};
      while (next_action < cfg.operator_actions.size() &&
             cfg.operator_actions[next_action].t_s <= now_s) {
        const auto& a = cfg.operator_actions[next_action++];
        json ev{{"action", a.action}};
        if (a.action == "arm")
          op.arm = true;
        else if (a.action == "disarm")
          op.disarm = true;
        else if (a.action == "clear")
          op.clear = true;
        else if (a.action == "estop")
          op.estop = true;
        else if (a.action == "cancel_mission")
          ev["accepted"] = missions.cancel(a.mission_id, now);
        else if (a.action == "teleop") {
          teleop.until_s = now_s + a.duration_s;
          teleop.cmd = {a.v, a.w};
          arbiter.set_teleop_authorized(a.authorized);
        } else if (a.action == "submit_mission") {
          Mission m;
          m.id = a.mission_id;
          bool known = true;
          for (const auto& name : a.stations) {
            const Station* s = world.station(name);
            if (!s) {
              known = false;
              break;
            }
            m.waypoints.push_back({name, Pose2D{s->x, s->y, s->yaw}, a.dwell_s});
          }
          ev["mission_id"] = a.mission_id;
          ev["result"] = known ? std::string(rso::host::to_string(missions.submit(m, now)))
                               : std::string("UNKNOWN_STATION");
        }
        event("operator", ev);
      }

      SupervisorInputs in;
      in.link_connected = st.state == LinkState::kConnected;
      in.version_mismatch = st.state == LinkState::kVersionMismatch;
      in.telemetry_fresh = st.telemetry_fresh;
      in.fw_state = st.telemetry ? st.telemetry->state : 0;
      in.fw_faults = st.telemetry ? st.telemetry->fault_flags : 0;
      in.lidar_fresh = (now_s - host_scan_rx_s) <= 0.3;
      in.odometry_fresh =
          odom.initialized() && (now - odom.last_update()) <= std::chrono::milliseconds(200);
      in.localization_ok = localization_ok;
      in.protective_scale = field.scale;
      sup_out = supervisor.update(now, in, op);
      for (auto req : sup_out.transport_requests) {
        const auto seq = client.request(req, now);
        event("transport_request", {{"type", static_cast<int>(req)}, {"sent", seq.has_value()}});
      }
      if (supervisor.state() != last_sup_state && !supervisor.transitions().empty()) {
        const auto& tr = supervisor.transitions().back();
        event("supervisor", {{"from", std::string(rso::host::to_string(last_sup_state))},
                             {"to", std::string(rso::host::to_string(supervisor.state()))},
                             {"reason", std::string(tr.reason)}});
        last_sup_state = supervisor.state();
      }

      mission_cmd = missions.update(now, loc, sup_out.motion_authority, localization_ok);
      for (const auto& me : missions.take_events()) {
        event("mission", {{"id", me.id},
                          {"state", std::string(rso::host::to_string(me.state))},
                          {"error", std::string(rso::host::to_string(me.error))},
                          {"waypoint", me.waypoint_index},
                          {"detail", me.detail}});
      }
      if (missions.active()) arbiter.submit(CommandSource::kMission, mission_cmd, now);
      if (now_s < teleop.until_s) arbiter.submit(CommandSource::kTeleop, teleop.cmd, now);
      if (teleop_flood) arbiter.submit(CommandSource::kTeleop, {1.5, 2.0}, now);

      // Protective field from the latest host-side scan, in the direction of travel.
      field = {};
      if (host_scan) {
        const double dir = mission_cmd.v != 0.0 ? mission_cmd.v : arb_out.twist.v;
        const rso::host::ScanView view{host_scan->ranges.data(), host_scan->ranges.size(),
                                       host_scan->angle_min,     host_scan->angle_increment,
                                       host_scan->range_min,     host_scan->range_max};
        field = rso::host::evaluate_protective_field(field_cfg, view,
                                                     dir > 0 ? 1.0 : (dir < 0 ? -1.0 : 0.0));
      }
      Inhibits inh{sup_out.estop_inhibit, sup_out.fault_inhibit, sup_out.motion_authority,
                   std::min(sup_out.velocity_scale, field.scale)};
      arb_out = arbiter.update(now, inh);
      if (arb_out.inhibit != last_inhibit) {
        event("arbiter", {{"inhibit", static_cast<int>(arb_out.inhibit)}});
        last_inhibit = arb_out.inhibit;
      }
      // Stream commands (zeros when inhibited) while the firmware reports ACTIVE.
      if (st.state == LinkState::kConnected && st.telemetry &&
          st.telemetry->state == static_cast<std::uint8_t>(RSO_FW_ACTIVE)) {
        client.send_wheel_speeds(arb_out.wheels, now);
        max_abs_wheel_cmd = std::max({max_abs_wheel_cmd, std::abs(arb_out.wheels.left_rad_s),
                                      std::abs(arb_out.wheels.right_rad_s)});
      }
      host_exec.us.push_back(
          std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - w0).count());
    }

    // ---- trace (independent of host freeze) --------------------------------------------------
    if (t_us % trace_period_us == 0) {
      const auto& st = client.status();
      const Pose2D dr = compose(dead_reckoning_frame, odom.pose());
      const Pose2D loc = compose(map_from_odom, odom.pose());
      max_dr_error = std::max(max_dr_error, std::hypot(dr.x - truth.x, dr.y - truth.y));
      const double clearance =
          world.clearance({truth.x, truth.y}) - std::hypot(0.275, 0.21);  // footprint radius
      min_clearance = std::min(min_clearance, clearance);
      const auto& active = missions.active();
      char line[1024];
      (void)std::snprintf(  // truncation only shortens a trace line; 1024 B >> one row
          line, sizeof line,
          "%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
          "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%s,%u,%s,%u,%s,%s,%zu,%.3f,%.3f,%d,%d,%.1f,%"
          "d,%d\n",
          now_s, ros_time_s, truth.x, truth.y, truth.yaw, truth.v, truth.w, dr.x, dr.y, dr.yaw,
          loc.x, loc.y, loc.yaw, mission_cmd.v, mission_cmd.w, arb_out.twist.v, arb_out.twist.w,
          arb_out.wheels.left_rad_s, arb_out.wheels.right_rad_s,
          static_cast<double>(fw.wheel[0].setpoint_rad_s),
          static_cast<double>(fw.wheel[1].setpoint_rad_s),
          st.telemetry ? st.telemetry->left_vel_mrad_s / 1000.0 : 0.0,
          st.telemetry ? st.telemetry->right_vel_mrad_s / 1000.0 : 0.0, hal_ctx.duty[0],
          hal_ctx.duty[1], hal_ctx.enabled ? 1 : 0,
          fw_state_name(static_cast<std::uint8_t>(fw.state)), fw.fault_flags,
          std::string(rso::host::to_string(supervisor.state())).c_str(), supervisor.fault_mask(),
          active ? active->id.c_str() : "",
          active ? std::string(rso::host::to_string(active->state)).c_str() : "IDLE",
          active ? active->waypoint_index : 0u, field.scale, clearance,
          plant.in_collision() ? 1 : 0, static_cast<int>(st.state),
          std::chrono::duration<double, std::milli>(now - st.telemetry_received).count(),
          arb_out.selected ? static_cast<int>(*arb_out.selected) : -1,
          static_cast<int>(arb_out.inhibit));
      trace << line;
    }
  }

  // ---- summary --------------------------------------------------------------------------------
  const auto& st = client.status();
  json missions_json = json::array();
  for (const auto& h : missions.history()) {
    missions_json.push_back(
        {{"id", h.id},
         {"state", std::string(rso::host::to_string(h.state))},
         {"error", std::string(rso::host::to_string(h.error))},
         {"waypoints_reached",
          h.state == rso::host::MissionState::kCompleted ? h.waypoint_count : h.waypoint_index},
         {"waypoint_count", h.waypoint_count},
         {"retries", h.retries},
         {"start_s", h.started ? rso::host::to_seconds(*h.started) : -1.0},
         {"end_s", h.finished ? rso::host::to_seconds(*h.finished) : -1.0}});
  }
  if (missions.active()) {
    missions_json.push_back({{"id", missions.active()->id}, {"state", "UNFINISHED"}});
  }
  json host_faults = json::array();
  for (const auto& f : supervisor.fault_history()) {
    host_faults.push_back({{"t", rso::host::to_seconds(f.t)},
                           {"fault", std::string(rso::host::to_string(f.fault))},
                           {"fw_faults", f.fw_faults}});
  }
  const auto& truth = plant.truth();
  const Pose2D dr = compose(dead_reckoning_frame, odom.pose());
  const double wall =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();
  json summary{
      {"schema_version", 1},
      {"scenario", cfg.name},
      {"seed", cfg.seed},
      {"label",
       "host SIL (deterministic plant; navigation and localization are stand-ins, not Nav2/AMCL)"},
      {"sim_time_s", cfg.duration_s},
      {"wall_time_s", wall},
      {"collisions", collision_onsets},
      {"min_clearance_m", min_clearance},
      {"path_length_m", path_length},
      {"max_abs_wheel_cmd_rad_s", max_abs_wheel_cmd},
      {"missions", missions_json},
      {"firmware",
       {{"final_state", fw_state_name(static_cast<std::uint8_t>(fw.state))},
        {"fault_flags_seen", fw_faults_union},
        {"watchdog_trips", fw.counters.watchdog_trips},
        {"rx_rejected", fw.counters.rx_rejected},
        {"rx_crc_errors", fw.rx.stats.crc_errors},
        {"rx_framing_errors", fw.rx.stats.cobs_errors + fw.rx.stats.oversize +
                                  fw.rx.stats.short_frames + fw.rx.stats.length_errors},
        {"tx_dropped", fw.tx.dropped_frames}}},
      {"supervisor",
       {{"final_state", std::string(rso::host::to_string(supervisor.state()))},
        {"fault_history", host_faults}}},
      {"transport",
       {{"final_state", static_cast<int>(st.state)},
        {"handshakes", st.counters.handshakes},
        {"link_losses", st.counters.link_losses},
        {"commands_sent", st.counters.commands_sent},
        {"rx_crc_errors", st.rx_stats.crc_errors}}},
      {"links",
       {{"h2f",
         {{"chunks_dropped", h2f.counters().chunks_dropped},
          {"bytes_corrupted", h2f.counters().bytes_corrupted},
          {"bytes_injected", h2f.counters().bytes_injected}}},
        {"f2h",
         {{"chunks_dropped", f2h.counters().chunks_dropped},
          {"bytes_corrupted", f2h.counters().bytes_corrupted}}}}},
      {"odometry",
       {{"dead_reckoning_final_error_m", std::hypot(dr.x - truth.x, dr.y - truth.y)},
        {"dead_reckoning_final_yaw_error_rad", rso::host::wrap_angle(dr.yaw - truth.yaw)},
        {"dead_reckoning_max_error_m", max_dr_error},
        {"rejected_samples", odom.rejected()}}},
      {"arbiter", {{"rejected_non_finite", arbiter.rejected_non_finite()}}},
      {"navigator",
       {{"replans_total", navigator.total_replans()}, {"label", "roadmap stand-in, not Nav2"}}},
      {"timing_wall_clock",
       {{"note", "host CPU wall-clock execution time of one step; Windows/WSL is not real-time"},
        {"firmware_step", fw_exec.summary()},
        {"host_cycle", host_exec.summary()}}},
  };
  std::ofstream(out_dir / "summary.json") << summary.dump(2) << "\n";
  result.sim_time_s = cfg.duration_s;
  result.wall_time_s = wall;
  return result;
}

}  // namespace rso::sim
