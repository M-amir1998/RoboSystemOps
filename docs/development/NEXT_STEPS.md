# Next steps

Updated at the end of every working session. On resumption: read this file, `PROJECT_STATUS.md`,
`git status`, `git log --oneline -10`, `git ls-remote origin`, then continue from the last tested checkpoint.

## Immediate (host path)

1. Stage 2: single-source robot parameters + URDF/xacro + validation.
2. Stage 3–5: firmware core, wire protocol, safety state machine with host tests.
3. Stage 6–9: host libraries, deterministic SIL, mission manager, fault matrix.

## Blocked — needs the user

| Blocker | What unblocks it | Exact next command once unblocked |
|---|---|---|
| Disk reserve breached (7–9 GB free vs 30 GB) | free ≥ 30 GB on the build drive | `robosystemops doctor --strict` |
| No Ubuntu 24.04 / ROS 2 Jazzy | user-approved WSL Ubuntu 24.04 install, or a Docker engine with a pinned `ros:jazzy` image | see `docs/setup/ros_environment.md` (to be written with stage 11) |
| No ESP-IDF toolchain | user-approved ESP-IDF install (pinned version) | `idf.py set-target esp32s3 && idf.py build` in `firmware/esp32` |
| No MCU / motors | user selects and validates hardware (BOM in `docs/hardware/`) | bench checklist, never automatic |
