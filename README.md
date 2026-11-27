# RoboSystemOps

A ROS 2 robotics systems-integration project: a differential-drive indoor logistics robot, built from
mission management down to motor commands. It covers embedded firmware, a versioned wire protocol,
safety-oriented supervision, fault injection and reproducible CPU-only simulation.

> **Status: early development.** Only the repository foundation exists so far. This README lists only
> what has been executed and verified; see [PROJECT_STATUS.md](PROJECT_STATUS.md) for evidence and blockers.

## Scope of the current development host

The reference platform is **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**. The current development
machine (Windows 11, CPU-only, ~8 GB free disk) cannot provision that platform within the project's
resource budget. Development therefore proceeds **host-first**:

- portable C11 firmware core and wire protocol, tested on the host with a fake HAL and fake clock;
- ROS-free C++20 host libraries (transport client, arbitration, safety supervisor, mission manager);
- a deterministic closed-loop software-in-the-loop (SIL) simulation that runs the real firmware core.

ROS 2 packages wrap these libraries. They are marked **BLOCKED** until a Jazzy environment is available,
and they are not claimed as working until they are built and tested there.

## Quickstart (verified on Windows 11 / Python 3.14)

```powershell
py -3 -m venv --system-site-packages .venv
.\.venv\Scripts\python -m pip install -e ".[dev]"
.\.venv\Scripts\robosystemops doctor          # toolchain, resources, which verification rungs can run
.\.venv\Scripts\robosystemops storage status  # project-owned disk usage vs budgets
.\.venv\Scripts\python -m pytest -q
```

## Safety notice

The safety functions in this project are for education and engineering demonstration only. They are
**not certified** for any functional-safety standard. A software stop is not a physical emergency stop.
Never run motors without an independent physical power cutoff and a qualified safety review.

## License

MIT, see [LICENSE](LICENSE). Third-party components keep their own licenses (listed in
`docs/dependencies.md` as they are added).
