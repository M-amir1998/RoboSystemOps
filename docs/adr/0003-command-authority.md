# ADR 0003 — Single command path and firmware-side command authority

- Status: accepted (2026-11-28)

## Context

A mobile robot has several possible velocity sources: navigation, mission recovery behaviours,
teleop, debug tools and replayed bags. The host runs a general-purpose OS (often WSL or a
container in development) that can freeze, be preempted or restart at any time. Reliable DDS
transport does not guarantee that a command is still current when it arrives.

## Decision

1. **One actuator path.** Every velocity source goes through host command arbitration and the
   host safety supervisor, then the wheel command encoder and the serial transport, then the
   firmware. There is no second path to the motors: no debug topic writes PWM, and the optional
   micro-ROS demo is telemetry-only.
2. **The firmware has the final authority.** It accepts motion only in ACTIVE, which requires an
   explicit ARM in the current session. It validates every command (session, sequence, range,
   TTL) and runs its own monotonic watchdog. A host freeze therefore stops the wheels without any
   host cooperation.
3. **Stop requests need no authorization; motion does.** DISARM and ESTOP are accepted from any
   session. ARM, CLEAR_FAULTS, CONFIG_SET and WHEEL_CMD require the current session.
4. **Latched faults need an operator.** The firmware never re-arms by itself. The host forwards
   CLEAR_FAULTS and ARM only on explicit operator action (stage 6 supervisor).
5. **Fixed-point commands with rejection, not clamping.** Out-of-range commands are rejected and
   counted. Clamping would hide a host-side bug that tries to command more than the limits.

## Consequences

- The host must stream commands while ACTIVE, including zeros when idle. A mission that pauses
  without streaming would trip the watchdog. This is intended: silence means "stop".
- Host-side limits (arbitration) and firmware-side limits (rejection, wheel clamp, slew) overlap.
  The overlap is deliberate defence in depth, and the generated single-source parameters keep
  the two sides consistent.
- Recovery needs a human or an explicit operator policy. Unattended auto-rearm is out of scope.
