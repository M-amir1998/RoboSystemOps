# Firmware safety state machine

Implementation: `firmware/core/src/firmware.c`. Tests: `firmware/tests/test_firmware.cpp`, which
drives the real firmware through the wire protocol and the fake HAL.

> **Not certified.** This is safety-*oriented* engineering for a demonstrator. A software stop is
> not a physical emergency stop. A real robot needs an independent, hard-wired power cutoff,
> current-limited motor drivers and a qualified safety assessment. Nothing in this repository
> claims compliance with IEC 61508, ISO 13849, ISO 3691-4 or any other standard.

## States

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> DISARMED: first step (HAL + config valid)
    BOOT --> FAULT_LATCHED: invalid config
    DISARMED --> ACTIVE: ARM (session, fresh heartbeat, no fault)
    ACTIVE --> STOPPING: DISARM / HELLO (reconnect) / CMD_TIMEOUT / BATTERY_LOW
    STOPPING --> DISARMED: stopped (DISARM, reconnect)
    STOPPING --> FAULT_LATCHED: stopped (watchdog, battery) or stop timeout
    ACTIVE --> FAULT_LATCHED: stall / tracking / timing overrun (immediate cut)
    STOPPING --> FAULT_LATCHED: stall / tracking / timing overrun (immediate cut)
    FAULT_LATCHED --> DISARMED: CLEAR_FAULTS (cause gone)
    ESTOP --> DISARMED: CLEAR_FAULTS (input released)
    DISARMED --> ESTOP: ESTOP msg / input
    ACTIVE --> ESTOP: ESTOP msg / input (immediate cut)
    STOPPING --> ESTOP: ESTOP msg / input (immediate cut)
    FAULT_LATCHED --> ESTOP: ESTOP msg / input
```

| State | Drive | Accepts WHEEL_CMD | Leaves by |
|---|---|---|---|
| BOOT | off | no | first control step |
| DISARMED | off (wheels still sensed) | no | ARM, ESTOP, battery fault |
| ACTIVE | on | yes (session, newer seq, in range, ttl ≥ 1) | any stop event |
| STOPPING | on, setpoints ramp to 0 at the wheel acceleration limit | no | wheels stopped, stop timeout (1.5 s), or an immediate event |
| FAULT_LATCHED | off | no | CLEAR_FAULTS with the cause gone, then ARM |
| ESTOP | off | no | CLEAR_FAULTS with the input released, then ARM |

## Stop behaviour by hazard

The behaviour depends on whether the speed loop can still be trusted:

| Event | Detection | Reaction | Rationale |
|---|---|---|---|
| Host silent (frozen, crashed, link lost) | no valid WHEEL_CMD for `command_timeout_ms` (250 ms), monotonic MCU time | **controlled** stop, then latch `CMD_TIMEOUT` | the loop is healthy, so decelerating beats coasting a moving mass |
| Command TTL expired, host still alive | `ttl_ms` (≤ timeout) elapsed | hold zero velocity, **stay ACTIVE** | short gaps are tolerated without a fault |
| Reconnect (HELLO) | new session | controlled stop, then DISARMED. Old-session frames rejected, pending command discarded | not a fault, but motion needs a new ARM |
| DISARM request (any session) | message | controlled stop, then DISARMED | stop requests are always honoured |
| Stall / encoder freeze | duty ≥ 0.35 with \|ω\| < 0.5 rad/s for 300 ms | **immediate** cut, latch | feedback is wrong |
| Tracking (polarity runaway, torque deficit) | \|ω_sp − ω\| > 3 rad/s for 500 ms | **immediate** cut, latch | ramping through a broken loop could accelerate |
| Control loop stall | control gap > 50 ms while driving | **immediate** cut, latch `TIMING_OVERRUN` | timing assumptions are void |
| Stop did not converge | STOPPING > 1.5 s (bounded to ≤ 5 s by config validation) | cut, latch `STOP_TIMEOUT` | bounded stop attempt |
| Monotonic clock frozen | 3 consecutive steps without clock progress (the ESTOP input is still polled) | **immediate** cut, latch `CLOCK_STUCK` | no watchdog can run on a frozen clock |
| Battery low (optional input) | below `battery_min_mv` | controlled stop, latch `BATTERY_LOW` | |
| Battery unreadable (monitoring configured) | read fails | controlled stop, latch `BATTERY_UNAVAILABLE` | fails closed |
| Software ESTOP / ESTOP input | message (any session) / HAL input | **immediate** cut, ESTOP | |

When events coincide, the more severe target wins: ESTOP > FAULT_LATCHED > DISARMED. ESTOP is
never downgraded by later events, including reconnect and disarm. A controlled stop that later
meets an immediate event is cut at once.

**When a controlled stop counts as complete.** It is a plausibility check, not a speed check.
Both setpoints must be exactly zero, both measured speeds below `stop_speed_rad_s`, and both
duties near zero (≤ 2 × deadband), and all of this must hold continuously for 50 ms. A frozen
encoder reads 0 rad/s while the PI integrator still drives the wheel, so speed alone would
report a "clean" stop. With this check the case ends in `STOP_TIMEOUT` or a stall latch instead.
At the start of a controlled stop, a wheel that lags its setpoint (for example torque-limited)
has its ramp re-seeded at the measured speed, so deceleration begins at once.

**Drive output ordering.** The HAL latches the duty in the driver register at any time and
applies it only while enabled. The firmware therefore writes duty 0 **before** disabling and
writes the new duty **before** enabling. An enable never powers the bridge with a pre-cut value.
The fake HAL models a retained register so tests check this ordering. An earlier version
disabled first; the adversarial review found and reproduced the resulting stale-duty enable
(about 0.75 duty for one period after re-arm), and it is fixed with a regression test.

## Review history

An adversarial review (four lenses: state-machine safety, C memory/UB, control numerics, test
adequacy; every finding checked by a skeptic against the code) confirmed 30 findings, 4 of them
major. All were addressed in the same change. Each is pinned by a test in
`firmware/tests/test_firmware_review.cpp`. Fixed defects: stale-duty enable after a cut,
frozen-encoder stop reported as clean, stuck clock skipping the ESTOP poll, unbounded
stop/overrun configuration, battery monitor failing open, 2³² µs aliasing of host freshness and
command age, `fw_time_ms` wrap, NaN through the PID clamp, ramp-down from an unreached setpoint,
back-to-back samples in the velocity estimate, and ARM resetting the sequence baseline.

## Rearm policy

1. No event ever re-enters ACTIVE automatically. Clearing a latch only reaches DISARMED.
2. `CLEAR_FAULTS` is refused (`FAULT_ACTIVE`) while a cause persists: ESTOP input asserted,
   battery still low, or an invalid configuration (which cannot be cleared at all).
3. `ARM` requires the current session, DISARMED, no latched fault, and host traffic within
   `heartbeat_timeout_ms` (500 ms).
4. After ARM the command watchdog starts at once. The host must stream commands (zero when idle),
   or the firmware trips the watchdog and latches.

## Fault codes (stable)

| Bit | Name | Clears when |
|---|---|---|
| 0 | `CMD_TIMEOUT` | CLEAR_FAULTS |
| 2 / 3 | `STALL_LEFT` / `STALL_RIGHT` | CLEAR_FAULTS (wheel detectors reset) |
| 4 / 5 | `TRACKING_LEFT` / `TRACKING_RIGHT` | CLEAR_FAULTS |
| 6 | `ESTOP_MSG` | CLEAR_FAULTS |
| 7 | `ESTOP_INPUT` | CLEAR_FAULTS after the input is released |
| 8 | `TIMING_OVERRUN` | CLEAR_FAULTS |
| 9 | `BATTERY_LOW` | CLEAR_FAULTS after the voltage recovers |
| 10 | `CONFIG_INVALID` | never (fix the configuration and reboot) |
| 11 | `BATTERY_UNAVAILABLE` | CLEAR_FAULTS once the reading works and is above the minimum |
| 12 | `STOP_TIMEOUT` | CLEAR_FAULTS |
| 13 | `CLOCK_STUCK` | CLEAR_FAULTS (after the clock advances again) |

Each newly latched bit is reported once in a `FAULT_EVENT` frame and continuously in
`TELEMETRY.fault_flags`.

## What this firmware cannot guarantee

- **Stopping distance.** A controlled stop decelerates the wheel *setpoints* at 20 rad/s². The
  actual robot deceleration depends on traction, load, slope and the motor driver, and is not
  measured here. Host-SIL results show commanded behaviour only.
- **Driver failure.** If the motor driver ignores its enable input, or the H-bridge is shorted,
  `motor_enable(false)` does nothing. Only an independent power cutoff covers this case.
- **MCU failure.** A hung MCU stops kicking the hardware watchdog. The resulting reset begins in
  BOOT with the drive disabled, but what the driver does in the meantime depends on its default
  state at the pins. The hardware design must default to "off".
- **Malicious link traffic.** CRC and sessions are not authentication (see the protocol spec).
- **Timing on target.** Host tests use a fake clock. Control-loop timing, ISR latency and
  watchdog behaviour on the ESP32 are unverified until the target build runs on hardware.
