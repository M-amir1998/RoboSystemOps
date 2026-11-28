// Step-response metrics for a sampled response y(t) to a step from y0 to `target`.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace rso::sim {

struct StepMetrics {
  double rise_time_s{-1.0};        // 10% -> 90% of the step; -1 if never reached
  double overshoot_pct{0.0};       // peak beyond target, percent of step size (>= 0)
  double settling_time_s{-1.0};    // time after which |y - target| <= band * |step|; -1 if never
  double steady_state_error{0.0};  // mean(y - target) over the final window
  double rmse_vs_reference{0.0};   // sqrt(mean((y - ref)^2)) over the whole trace
  double saturation_fraction{0.0};
  std::size_t samples{0};
};

/// t, y, reference and saturated must have equal length; `t` strictly increasing.
StepMetrics compute_step_metrics(std::span<const double> t, std::span<const double> y,
                                 std::span<const double> reference,
                                 std::span<const std::uint8_t> saturated, double y0, double target,
                                 double settle_band = 0.02, double final_window_s = 0.2);

}  // namespace rso::sim
