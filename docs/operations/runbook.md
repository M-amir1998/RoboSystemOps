# Operations runbook (SIL)

Commands assume the ROS 2 Jazzy environment from `docs/reference/ros_environment.md` and a built
workspace (`source ros_install/setup.bash`).

## Start

| Goal | Command |
|---|---|
| Drive only (firmware armed on activation) | `ros2 launch rs_bringup sil.launch.py` |
| Navigation (Nav2, EKF, AMCL) | `ros2 launch rs_bringup nav.launch.py` |
| Missions with the safety supervisor | `ros2 launch rs_bringup mission.launch.py` |

## Mission profile

```bash
ros2 topic echo /rso/safety/status --once           # expect state: DISARMED
ros2 service call /rso_safety_node/arm std_srvs/srv/Trigger
ros2 action send_goal --feedback /rso/execute_mission rs_interfaces/action/ExecuteMission \
  "{mission_id: M-1, stations: [pick_a, pick_b, dock], dwell_s: 2.0}"
```

Stations come from the generated table `rs_bringup/config/stations.yaml`: dock, inbound, pick_a,
pick_b, outbound, cage. The cage is enclosed and unreachable. A mission to it should fail with
NAVIGATION_NO_PATH, but this has not been tested in ROS.

## Stop and recover

| Situation | Action | Expected |
|---|---|---|
| Stop now | `ros2 service call /rso_safety_node/estop std_srvs/srv/Trigger` | supervisor E_STOP_REQUESTED, firmware ESTOP (immediate cut), active mission SAFETY_ABORT (`test_mission_e2e.py`) |
| Controlled stop | `.../disarm` | firmware STOPPING -> DISARMED (host-SIL tested; not yet exercised in a ROS test) |
| After a fault or E-stop | check `faults` in `/rso/safety/status`, remove the cause, `.../clear_faults`, then `.../arm` | nothing re-arms or resumes by itself; submit a new mission |
| Teleop | `ros2 service call /rso_safety_node/authorize_teleop std_srvs/srv/SetBool "{data: true}"`, publish TwistStamped on `/rso/cmd_vel/teleop` | teleop overrides the mission only while authorized; the same limits apply |

## Fault injection (SIL only)

```bash
ros2 topic pub --once /sim/fault/link_disconnect std_msgs/msg/Bool "{data: true}"
```

The firmware watchdog stops the robot without the host (`test_sil_drive.py`), and `/diagnostics`
goes STALE. In the mission profile the supervisor should also latch MCU_LINK_LOST. That is
verified in the host SIL (`mcu_link_loss` scenario), not yet in ROS. Restore the link with
`data: false`, then clear the fault and arm again.

## Where to look

| Symptom | Check |
|---|---|
| ARM refused | `last_refusal` in `/rso/safety/status`; wheel odometry and LiDAR must be fresh |
| Robot slow near shelves | `protective_scale` and `min_clearance_m` (the protective field is working) |
| Nav2 goal aborted | `bt_navigator` log; planner error codes 2xx map to NAVIGATION_NO_PATH, others to NAVIGATION_BLOCKED |
| No motion, no errors | `/rso/hw/status` (`link_state`, `fw_state`, `fw_faults`) |
