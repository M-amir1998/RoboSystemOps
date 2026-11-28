// Deterministic closed-loop host SIL: plant + real firmware core + faulty links + host stack.
//
// One integer-microsecond simulation clock drives everything:
//   plant 1 kHz | firmware step 200 Hz | host cycle 50 Hz | LiDAR 10 Hz | localization oracle.
// The firmware sees the plant only through its HAL; the host sees the firmware only through the
// wire protocol; nothing in the control path reads ground truth. Ground truth is written to the
// trace for evaluation only.
#pragma once

#include <cstdint>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#include "rso_sim/roadmap_navigator.hpp"
#include "rso_sim/robot_plant.hpp"
#include "rso_sim/world.hpp"

namespace rso::sim {

struct OperatorAction {
  double t_s{0.0};
  std::string action;  // arm | disarm | clear | estop | submit_mission | cancel_mission | teleop
  std::string mission_id{};
  std::vector<std::string> stations{};
  double dwell_s{0.0};
  double v{0.0}, w{0.0};   // teleop
  double duration_s{0.0};  // teleop
  bool authorized{false};  // teleop override authorization
};

struct FaultSpec {
  std::string type;
  double t_s{0.0};
  double duration_s{std::numeric_limits<double>::infinity()};
  double value{0.0};  // probability / seconds / bytes depending on type
};

struct LocalizationSpec {
  std::string mode{"oracle"};  // oracle | odometry
  double rate_hz{5.0};
  double noise_m{0.02};
  double noise_yaw_rad{0.01};
  double timeout_s{1.0};  // localization_ok becomes false after this long without an update
};

struct SilConfig {
  std::string name{"unnamed"};
  std::uint64_t seed{1};
  double duration_s{60.0};
  std::uint32_t fw_clock_offset_us{0};
  World world{};
  std::vector<RoadmapNode> roadmap_nodes{};
  std::vector<RoadmapEdge> roadmap_edges{};
  RoadmapConfig roadmap{};
  PlantConfig plant{};
  GroundTruth start{};
  LocalizationSpec localization{};
  std::vector<OperatorAction> operator_actions{};
  std::vector<FaultSpec> faults{};
  double trace_rate_hz{25.0};
  double scan_record_rate_hz{5.0};
  int scan_record_stride{4};  // keep every Nth beam in the recorded scans
};

struct SilResult {
  bool ok{true};
  std::string error{};
  double sim_time_s{0.0};
  double wall_time_s{0.0};
};

/// Run the scenario and write trace.csv, scans.jsonl, events.jsonl, summary.json into `out_dir`.
SilResult run_sil(const SilConfig& cfg, const std::filesystem::path& out_dir);

/// Parse a scenario JSON file (world/roadmap referenced relative to the scenario file).
SilConfig load_scenario(const std::filesystem::path& scenario_file);

}  // namespace rso::sim
