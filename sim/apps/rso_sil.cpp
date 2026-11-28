// rso_sil: run one deterministic host-SIL scenario.
//   rso_sil --scenario scenarios/nominal_mission.json --out runs/<id> [--seed N] [--duration S]
// Exit codes: 0 ran to completion (scenario expectations are evaluated by the Python runner),
//             2 usage error, 3 scenario/runtime error.
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>

#include "rso_sim/sil.hpp"

int main(int argc, char** argv) {
  std::string scenario, out;
  long long seed = -1;
  double duration = -1.0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "missing value for %s\n", a.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--scenario")
      scenario = next();
    else if (a == "--out")
      out = next();
    else if (a == "--seed")
      seed = std::stoll(next());
    else if (a == "--duration")
      duration = std::stod(next());
    else if (a == "--help" || a == "-h") {
      std::printf("usage: rso_sil --scenario FILE --out DIR [--seed N] [--duration S]\n");
      return 0;
    } else {
      std::fprintf(stderr, "unknown argument %s\n", a.c_str());
      return 2;
    }
  }
  if (scenario.empty() || out.empty()) {
    std::fprintf(stderr, "usage: rso_sil --scenario FILE --out DIR [--seed N] [--duration S]\n");
    return 2;
  }
  try {
    auto cfg = rso::sim::load_scenario(scenario);
    if (seed >= 0) cfg.seed = static_cast<std::uint64_t>(seed);
    if (duration > 0.0) cfg.duration_s = duration;
    const auto r = rso::sim::run_sil(cfg, out);
    if (!r.ok) {
      std::fprintf(stderr, "error: %s\n", r.error.c_str());
      return 3;
    }
    std::printf("scenario=%s sim_time_s=%.1f wall_time_s=%.2f realtime_factor=%.1f\n",
                cfg.name.c_str(), r.sim_time_s, r.wall_time_s,
                r.wall_time_s > 0 ? r.sim_time_s / r.wall_time_s : 0.0);
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 3;
  }
}
