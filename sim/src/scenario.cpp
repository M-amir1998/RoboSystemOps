#include <algorithm>
#include <fstream>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <stdexcept>

#include "rso_fw/robot_params.h"
#include "rso_sim/sil.hpp"

namespace rso::sim {
namespace {

using json = nlohmann::json;

json read_json(const std::filesystem::path& p) {
  std::ifstream in(p);
  if (!in) throw std::runtime_error("cannot open " + p.string());
  return json::parse(in, nullptr, /*allow_exceptions=*/true, /*ignore_comments=*/true);
}

template <typename T>
T get_or(const json& j, const char* key, T fallback) {
  return j.contains(key) ? j.at(key).get<T>() : fallback;
}

void load_world(const json& w, SilConfig& cfg) {
  if (w.contains("bounds")) {
    const auto b = w.at("bounds").get<std::vector<double>>();
    if (b.size() == 4) cfg.world.set_bounds(b[0], b[1], b[2], b[3]);
  }
  for (const auto& b : w.value("boxes", json::array())) {
    cfg.world.add_box(Box{b.value("name", "box"), b.at("cx").get<double>(),
                          b.at("cy").get<double>(), b.at("hx").get<double>(),
                          b.at("hy").get<double>(), b.value("yaw", 0.0)});
  }
  for (const auto& s : w.value("stations", json::array())) {
    cfg.world.add_station(Station{s.at("name").get<std::string>(), s.at("x").get<double>(),
                                  s.at("y").get<double>(), s.value("yaw", 0.0)});
  }
  std::map<std::string, std::size_t> index;
  for (const auto& n : w.at("roadmap").at("nodes")) {
    index[n.at("name").get<std::string>()] = cfg.roadmap_nodes.size();
    cfg.roadmap_nodes.push_back(RoadmapNode{n.at("name").get<std::string>(),
                                            n.at("x").get<double>(), n.at("y").get<double>()});
  }
  for (const auto& e : w.at("roadmap").at("edges")) {
    const auto a = e.at(0).get<std::string>();
    const auto b = e.at(1).get<std::string>();
    if (!index.count(a) || !index.count(b)) {
      std::string msg = "roadmap edge to unknown node ";
      msg.append(a).append("-").append(b);
      throw std::runtime_error(msg);
    }
    cfg.roadmap_edges.push_back(RoadmapEdge{index[a], index[b]});
  }
}

}  // namespace

SilConfig load_scenario(const std::filesystem::path& scenario_file) {
  const json j = read_json(scenario_file);
  if (j.value("schema_version", 0) != 1)
    throw std::runtime_error("scenario schema_version must be 1");
  SilConfig cfg;
  cfg.name = j.value("name", scenario_file.stem().string());
  cfg.seed = j.value("seed", std::uint64_t{1});
  cfg.duration_s = j.at("duration_s").get<double>();
  if (!(cfg.duration_s > 0.0 && cfg.duration_s <= 3600.0))
    throw std::runtime_error("duration_s out of range");
  cfg.fw_clock_offset_us = j.value("fw_clock_offset_us", 0u);
  cfg.trace_rate_hz = j.value("trace_rate_hz", 25.0);

  // Plant from the single-source robot parameters (generated header), plus scenario overrides.
  PlantConfig& p = cfg.plant;
  p.wheel_radius_m = static_cast<double>(RSO_P_WHEEL_RADIUS_M);
  p.track_width_m = static_cast<double>(RSO_P_TRACK_WIDTH_M);
  p.motor.no_load_speed_rad_s = static_cast<double>(RSO_P_NO_LOAD_SPEED_RAD_S);
  p.motor.time_constant_s = static_cast<double>(RSO_P_TIME_CONSTANT_S);
  p.motor.deadband_duty = static_cast<double>(RSO_P_DEADBAND_DUTY);
  p.motor.counts_per_rev = RSO_P_COUNTS_PER_WHEEL_REV;
  const json pl = j.value("plant", json::object());
  p.radius_error_left = get_or(pl, "radius_error_left", 0.0);
  p.radius_error_right = get_or(pl, "radius_error_right", 0.0);
  p.slip_std = get_or(pl, "slip_std", 0.0);
  p.lidar.noise_std_m = get_or(pl, "lidar_noise_m", 0.01);

  const auto world_file = scenario_file.parent_path() / j.at("world").get<std::string>();
  load_world(read_json(world_file), cfg);
  for (const auto& d : j.value("dynamic_obstacles", json::array())) {
    DynamicObstacle o;
    o.box = Box{
        d.value("name", "dynamic"), 0.0, 0.0, d.at("hx").get<double>(), d.at("hy").get<double>(),
        d.value("yaw", 0.0)};
    for (const auto& k : d.at("path"))
      o.path.push_back({k.at(0).get<double>(), k.at(1).get<double>(), k.at(2).get<double>()});
    cfg.world.add_dynamic(std::move(o));
  }

  const json& start = j.at("start");
  if (start.contains("station")) {
    const Station* s = cfg.world.station(start.at("station").get<std::string>());
    if (!s) throw std::runtime_error("unknown start station");
    cfg.start = GroundTruth{s->x, s->y, s->yaw, 0.0, 0.0};
  } else {
    cfg.start = GroundTruth{start.at("x").get<double>(), start.at("y").get<double>(),
                            start.value("yaw", 0.0), 0.0, 0.0};
  }

  const json loc = j.value("localization", json::object());
  cfg.localization.mode = loc.value("mode", std::string("oracle"));
  cfg.localization.rate_hz = loc.value("rate_hz", 5.0);
  cfg.localization.noise_m = loc.value("noise_m", 0.02);
  cfg.localization.noise_yaw_rad = loc.value("noise_yaw_rad", 0.01);
  cfg.localization.timeout_s = loc.value("timeout_s", 1.0);
  if (cfg.localization.mode != "oracle" && cfg.localization.mode != "odometry") {
    throw std::runtime_error("localization.mode must be oracle or odometry");
  }

  for (const auto& a : j.value("operator", json::array())) {
    OperatorAction op;
    op.t_s = a.at("t").get<double>();
    op.action = a.at("action").get<std::string>();
    op.mission_id = a.value("id", std::string{});
    op.stations = a.value("stations", std::vector<std::string>{});
    op.dwell_s = a.value("dwell_s", 0.0);
    op.v = a.value("v", 0.0);
    op.w = a.value("w", 0.0);
    op.duration_s = a.value("duration_s", 0.0);
    op.authorized = a.value("authorized", false);
    cfg.operator_actions.push_back(std::move(op));
  }
  std::stable_sort(cfg.operator_actions.begin(), cfg.operator_actions.end(),
                   [](const auto& x, const auto& y) { return x.t_s < y.t_s; });
  for (const auto& f : j.value("faults", json::array())) {
    FaultSpec fs;
    fs.type = f.at("type").get<std::string>();
    fs.t_s = f.at("t").get<double>();
    fs.duration_s = f.value("duration_s", std::numeric_limits<double>::infinity());
    fs.value = f.value("value", 0.0);
    cfg.faults.push_back(std::move(fs));
  }
  return cfg;
}

}  // namespace rso::sim
