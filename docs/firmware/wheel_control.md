# Firmware wheel speed control

Portable C11 code in `firmware/core`. It has no OS, ROS or heap dependency and gets every value
from the generated `rso_fw/robot_params.h` (single source: `robot.yaml`).

## Signal chain (per wheel, every 5 ms at the 200 Hz target rate)

```
encoder raw (uint16, wraps) ──► rso_encoder: signed delta, polarity, uint32 position (wraps)
                                    │
                                    ▼
             rso_vel_est: (pos[k] − pos[k−4]) / (t[k] − t[k−4]), then 1st-order LPF (α = 0.6)
                                    │ measured ω
target ω ─► clamp ±12 rad/s ─► slew 20 rad/s² ─► setpoint ─┐
                                                           ▼
            feedforward u_ff = (ω_sp + τ·dω_sp/dt)·(1−db)/ω_noload + sign(ω_sp)·db
            PI: kp·e + ∫ki·e dt  (conditional integration, |I| ≤ 0.5, output ±0.95)
                                    │
                                    ▼
                         duty × motor polarity ─► HAL motor_set()
```

- **Velocity estimate.** A 4-sample window (20 ms) is used because one encoder tick is
  1.96 mrad. Differencing a single 5 ms sample would quantize speed in steps of 0.39 rad/s. Real
  timestamps are used, so a missed sample widens `dt` instead of biasing the estimate. A gap
  above 50 ms resets the estimator.
- **Feedforward.** This inverts the nominal first-order wheel model `τ dω/dt + ω = K u`, including
  the deadband. The acceleration term `τ·dω_sp/dt` was added after the first closed-loop test
  showed **8.6 % overshoot**: without it, the integrator charged up while the plant lagged the
  setpoint ramp and then overshot when the ramp ended. With the term, overshoot is 4.5 %.
- **PI tuning.** Pole-zero cancellation of τ with a 60 ms closed-loop time constant:
  `kp = τ / (K·t_cl) ≈ 0.094 duty/(rad/s)`, `ki = kp/τ ≈ 1.18 duty/rad`.
- **Anti-windup.** The integrator only advances when that would not push an already saturated
  output further into saturation. It is stored in output units, so changing `ki` causes no bump.
- **Disable semantics.** `rso_wheel_control(enabled=false)` returns 0, resets the PI and the
  setpoint ramp, and keeps sensing. Re-enabling ramps from zero and never resumes a stale command.
- **Invalid input.** Non-finite targets are treated as 0. A non-finite or out-of-range `dt` resets
  the PI and returns 0.

## Fault detection in the wheel channel

| Detector | Condition (defaults) | Catches |
|---|---|---|
| Stall | \|duty\| ≥ 0.35 and \|ω_meas\| < 0.5 rad/s for 300 ms | blocked wheel, frozen encoder, driver not delivering power |
| Tracking | \|ω_sp − ω_meas\| > 3 rad/s for 500 ms | encoder/motor polarity mismatch (runaway), torque deficiency |

Both detectors **latch**. Only `rso_wheel_clear_faults()` clears them, and it is called from the
safety state machine's explicit fault-clear path, never automatically.

## Measured behaviour (host SIL, idealized plant)

Source: `sim/tests/test_wheel_closed_loop.cpp`, MSVC 19.50 Release, 2026-11-28. These numbers come
from the deterministic plant in `sim/` (first-order, deadband, quantized encoder; see
[SIL fidelity](../architecture/sil_fidelity.md)). They are **not** measurements of a real motor.

| Metric | Value | Test bound |
|---|---|---|
| Step 0 → 8 rad/s: 10–90 % rise | 0.31 s (dominated by the 20 rad/s² setpoint ramp) | — |
| Overshoot | 4.5 % | < 5 % |
| 2 % settling time | 0.44 s | < 0.8 s |
| Steady-state error | 0.0007 rad/s | < 0.1 rad/s |
| RMSE vs ramped setpoint | 0.18 rad/s | < 1.0 rad/s |
| Recovery from torque-limited saturation to 3 rad/s (±0.3) | 415 ms | < 500 ms |
| Stall detection latency | 330 ms | ≥ 300 ms (hold), < 600 ms |
| Encoder-freeze detection latency | 330 ms | detected |

The same 69 core and closed-loop tests also pass under AddressSanitizer (MSVC `/fsanitize=address`)
and with Clang 20.1.8. The Clang build compiles the core with `-Wconversion -Wsign-conversion
-Wdouble-promotion -Werror` and reports zero diagnostics. clang-tidy (bugprone, clang-analyzer,
performance, portability) reports no findings.

## Limitations

- Host tests do not validate MCU timing. On ESP32 the loop period, ISR latency and FPU throughput
  must be measured on target.
- The plant ignores motor electrical dynamics, gearbox backlash, temperature, battery sag and
  wheel slip at the wheel level. Real tuning needs measured step responses and must never run
  automatically on hardware.
- The overshoot margin under the test bound is small (4.5 % vs 5 %). It is deterministic, so not
  flaky, but a slower closed-loop target or a lighter velocity filter changes it. Retune with the
  benchmark (stage 10), not by loosening the bound.
