#include "rso_sim/step_metrics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rso::sim {

StepMetrics compute_step_metrics(std::span<const double> t, std::span<const double> y,
                                 std::span<const double> reference,
                                 std::span<const std::uint8_t> saturated, double y0, double target,
                                 double settle_band, double final_window_s) {
  const std::size_t n = t.size();
  if (n == 0 || y.size() != n || reference.size() != n || saturated.size() != n) {
    throw std::invalid_argument("compute_step_metrics: inconsistent or empty input");
  }
  StepMetrics m;
  m.samples = n;
  const double step = target - y0;
  const double dir = (step >= 0.0) ? 1.0 : -1.0;
  const double mag = std::abs(step);

  if (mag > 0.0) {
    double t10 = -1.0;
    double t90 = -1.0;
    double peak = 0.0;  // progress along the step direction
    for (std::size_t i = 0; i < n; ++i) {
      const double progress = dir * (y[i] - y0) / mag;
      if (t10 < 0.0 && progress >= 0.1) {
        t10 = t[i];
      }
      if (t90 < 0.0 && progress >= 0.9) {
        t90 = t[i];
      }
      peak = std::max(peak, progress);
    }
    m.rise_time_s = (t10 >= 0.0 && t90 >= 0.0) ? t90 - t10 : -1.0;
    m.overshoot_pct = std::max(0.0, (peak - 1.0) * 100.0);

    const double band = settle_band * mag;
    std::size_t last_out = n;  // index of the last sample outside the band
    for (std::size_t i = n; i-- > 0;) {
      if (std::abs(y[i] - target) > band) {
        last_out = i;
        break;
      }
    }
    if (last_out == n) {
      m.settling_time_s = 0.0;
    } else if (last_out + 1 < n) {
      m.settling_time_s = t[last_out + 1] - t[0];
    }
  }

  const double t_end = t[n - 1];
  double err_sum = 0.0;
  std::size_t err_n = 0;
  double sq = 0.0;
  std::size_t sat = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (t[i] >= t_end - final_window_s) {
      err_sum += y[i] - target;
      ++err_n;
    }
    const double e = y[i] - reference[i];
    sq += e * e;
    sat += saturated[i] != 0u ? 1u : 0u;
  }
  m.steady_state_error = err_n ? err_sum / static_cast<double>(err_n) : 0.0;
  m.rmse_vs_reference = std::sqrt(sq / static_cast<double>(n));
  m.saturation_fraction = static_cast<double>(sat) / static_cast<double>(n);
  return m;
}

}  // namespace rso::sim
