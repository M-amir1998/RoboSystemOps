# Next steps

Updated at the end of every working session. On resumption: read this file, `PROJECT_STATUS.md`,
`git status`, `git log --oneline -10`, `git ls-remote origin`, then continue from the last tested checkpoint.

## Immediate

1. Compile the ESP32-S3 target (`firmware/esp32`) with ESP-IDF v6.1.1 and fix what the first build
   reports; the sources were never compiled.
2. Serial `ros2_control` hardware backend (`rs_hardware`): the same transport client over a real
   UART (termios), so the ROS stack can talk to the MCU; PTY-based test against the firmware core.
3. Lifecycle-managed `rso_safety_node` / `rso_mission_node` (nav2 lifecycle manager) and a QoS
   compatibility test.
4. ROS tests for the paths only exercised in the host SIL so far: link loss in the mission
   profile (MCU_LINK_LOST), disarm, clear + re-arm, unreachable station (cage).
5. SLAM Toolbox mapping profile; compare with the generated map.
6. Run the Jenkinsfile on a Linux agent with Docker.

## Blocked — needs the user

| Blocker | What unblocks it | Exact next command once unblocked |
|---|---|---|
| No ESP-IDF toolchain | approval of the ESP-IDF install or the multi-GB `espressif/idf:v6.1.1` image | `docker run --rm -v "$PWD":/project -w /project/firmware/esp32 espressif/idf:v6.1.1 idf.py set-target esp32s3 build` |
| No Gazebo Harmonic | approval of the Gazebo install (large) | add `ros-jazzy-ros-gz` to `deployment/docker/ros-jazzy.Dockerfile` |
| No Jenkins server | a Jenkins controller with a `linux && docker` agent | run the pipeline with `RUN_ROS=true` |
| No MCU / motors | user selects and validates hardware (`docs/hardware/bom.md`) | `docs/hardware/bringup.md`, never automatic |
| Docker images removed at session end | rebuild when needed (~6 GB) | `deployment/ci/ros_stage.sh --clean` |
