# Host libraries (ROS-free C++20)

`host/` holds the logic that the ROS 2 nodes will wrap. Keeping it ROS-free means the command path,
the supervision rules and the transport can all be verified in deterministic host tests and the
host SIL. The ROS layer then only adds message conversion, parameters, lifecycle and QoS.

```
 mission / nav ──┐                      ┌────────────────────┐
 teleop (auth.) ─┼─► CommandArbiter ───►│ inhibits + scale   │
                 │   priority, timeout, │ from Supervisor    │
                 │   v/ω/accel/wheel    └─────────┬──────────┘
 LaserScan ──► protective field ─────────────────┘
                                   wheel speeds ▼
 operator ─► SafetySupervisor ─► ARM/DISARM/CLEAR/ESTOP ─► TransportClient ─► bytes ─► MCU
               ▲ link, fw state, faults, sensor freshness      ▲ telemetry, ACKs, faults
               └───────────────────────────────────────────────┘
 telemetry ticks ─► WheelOdometry (wrap-safe) ─► odom pose/twist
```

## Components

| Component | Responsibility | Key rules | Tests |
|---|---|---|---|
| `kinematics.hpp` | inverse/forward diff-drive kinematics, curvature-preserving wheel limit, wheel odometry | wrap-safe int32 tick deltas, implausible jumps rejected without moving the pose, out-of-order samples rejected, exact-arc integration | `host/tests/test_kinematics.cpp` (analytic straight line and circle, int32 wrap) |
| `arbiter.hpp` | the single meeting point of velocity sources | estop > fault > not-active > teleop (only when authorized) > mission. Stale sources ignored. Non-finite rejected. Velocity, acceleration and wheel limits for every source. Inhibits take effect immediately and reset the ramp | `test_arbiter.cpp` |
| protective field | scan sector in the travel direction scales speed to 0 near obstacles | complements the Nav2 Collision Monitor and costmaps without replacing them. Invalid ranges ignored. Rotation in place stays allowed unless fully stopped | `test_arbiter.cpp` |
| `transport_client.hpp` | host end of the wire protocol | handshake with nonce and version check, 10 Hz heartbeat, telemetry freshness on host receive time, ACK tracking with timeout, re-handshake after link loss (new session, so the firmware is DISARMED), **never arms by itself** | `test_transport_client.cpp`, against the real firmware core |
| `supervisor.hpp` | host safety-oriented state machine | BOOT, DISARMED, ARMING, ACTIVE, DEGRADED, STOPPING, FAULT_LATCHED, E_STOP_REQUESTED. Arm preconditions: link, firmware DISARMED, no latch, fresh lidar and odometry, healthy localization. Monitors latch on telemetry loss, firmware fault, unexpected firmware state and sensor staleness. Clear only when causes are gone, then still DISARMED | `test_supervisor.cpp` |

## Time

Every API takes `SteadyTime now` explicitly. Production code passes `std::chrono::steady_clock`
time, and the SIL passes simulated time. No host library reads ROS time or wall time, so a ROS
clock jump or pause cannot shorten or extend a safety timeout. The SIL fault scenarios inject
exactly that.

## Defence in depth (overlapping limits)

| Limit | Host | Firmware |
|---|---|---|
| body velocity / acceleration | arbiter | — |
| wheel speed | arbiter (curvature-preserving scale) and client (refuses above limit) | rejects out-of-range commands, clamps the setpoint, slew-limits acceleration |
| stale command | arbiter source timeout (250 ms) | TTL (150 ms) and watchdog (250 ms, latching) |
| link loss | supervisor latches `MCU_LINK_LOST` | watchdog stops the wheels without the host |
