# SIL fidelity: what the host simulation does and does not model

The host SIL exists to exercise the **real** firmware core, wire protocol and host logic in a
closed loop: deterministically, on CPU only, and fast. It is not a physics simulator, and its
results are always labelled *host SIL*.

## Wheel drive (`sim/include/rso_sim/wheel_motor.hpp`)

| Modelled | Not modelled |
|---|---|
| First-order speed response `τ dω/dt + ω = K·u` (exact discretization) | armature inductance, back-EMF/current limits, torque-speed curve beyond the linear map |
| Static deadband (`|u| < db` gives no drive) | stiction/Coulomb friction hysteresis, gearbox backlash |
| Duty saturation at ±1 | PWM ripple, driver dead-time |
| Torque limitation as a speed scale factor (`set_load_factor`) | load-dependent dynamics, battery sag |
| Quantized ×4 encoder, wrapping 16-bit counter | encoder jitter, missing/extra edges, index pulse |
| Wiring sign errors (motor, encoder) | |
| Seeded additive speed noise | correlated disturbances |
| Fault hooks: stalled wheel, frozen encoder | thermal derating, partial failures |

Parameters come from the canonical `robot.yaml`. These are plausible values, not measurements of
any motor.

## Determinism

- Fixed integration steps: plant at 1 kHz, firmware at 200 Hz, both in simulated time.
- One project-owned PRNG (xoshiro256** seeded by SplitMix64). `std::*_distribution` is never used,
  because its output differs between standard libraries.
- The same seed and inputs give bitwise-identical traces on the same build. A test enforces this.
  Across compilers or libm versions, `exp`, `log`, `sin` and `cos` may differ in the last bit.
  Cross-platform comparisons therefore use tolerances, not bitwise equality.

## What SIL results can and cannot claim

| Can claim | Cannot claim |
|---|---|
| The control and safety **logic** behaves as specified for the modelled inputs | real stopping distances, real timing, real motor behaviour |
| Fault detection and latching **logic** (stall, tracking, watchdog, protocol rejects) | that real faults look like the modelled ones |
| Relative comparisons between configurations on the same model | absolute performance on hardware |

Hardware-in-the-loop and physical tests are separate rungs of the verification ladder (rungs 7–8).
They stay `BLOCKED` until hardware exists.
