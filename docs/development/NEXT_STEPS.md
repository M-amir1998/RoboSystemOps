# Next steps

Updated at the end of every working session. On resumption: read this file, `PROJECT_STATUS.md`,
`git status`, `git log --oneline -10`, `git ls-remote origin`, then continue from the last tested checkpoint.

## Immediate

1. ESP32-S3 target (`firmware/esp32`, ESP-IDF v6.0.x): HAL over `driver/pulse_cnt.h` +
   `driver/mcpwm_prelude.h`, control task 200 Hz, RX task + bounded queue, task WDT panic.
2. ROS 2 Jazzy packages wrapping `host/`: `rs_interfaces`, `rs_hardware` (SystemInterface,
   `on_init(HardwareComponentInterfaceParams)`), `rs_bringup`, `rs_mission`, `rs_safety`,
   Nav2/EKF/AMCL configs (rules in ADR 0001).
3. Run the Jenkinsfile on a Linux agent; build the Docker image with a pinned digest.
4. Wheel-controller and timing benchmark reports (`benchmark` CLI) from existing metrics.

## Blocked — needs the user

| Blocker | What unblocks it | Exact next command once unblocked |
|---|---|---|
| Disk reserve breached (7–9 GB free vs 30 GB) | free ≥ 30 GB on the build drive | `robosystemops doctor --strict` |
| No Ubuntu 24.04 / ROS 2 Jazzy | user-approved WSL Ubuntu 24.04 install, or a Docker engine with a pinned `ros:jazzy` image | see `docs/setup/ros_environment.md` (to be written with stage 11) |
| No ESP-IDF toolchain | user-approved ESP-IDF install (pinned version) | `idf.py set-target esp32s3 && idf.py build` in `firmware/esp32` |
| No MCU / motors | user selects and validates hardware (BOM in `docs/hardware/`) | bench checklist, never automatic |
