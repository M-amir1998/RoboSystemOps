# ADR 0002 — Host-first development under a resource guard

- Status: accepted (2026-11-28)
- Context: environment audit in `PROJECT_STATUS.md`

## Context

The development machine is a Windows 11 laptop. When the audit ran it had 7–9 GB of free disk against
the project's 30 GB reserve, 1–2 GB of available RAM, no Ubuntu distribution in WSL, and a stopped Docker
engine. Provisioning ROS 2 Jazzy, Nav2, Gazebo Harmonic or an ESP-IDF toolchain would use several
gigabytes and push the host further below its reserve.

## Decision

1. Do not provision large dependencies in this environment. Pre-existing, non-project data (for
   example the Docker data disk) is not pruned.
2. Develop the **portable host path** first: C11 firmware core and protocol, ROS-free C++20 host
   libraries, and a deterministic closed-loop SIL. Build with MSVC through a project-local CMake/Ninja,
   with at most 2 parallel jobs.
3. Keep every ROS-facing component a thin adapter over those libraries. The ROS stages then become
   integration work instead of a rewrite.
4. Enforce budgets in tooling. `doctor` reports the reserve breach as `FAIL`. Commands that generate
   output refuse to run below the 6 GB hard stop. `storage clean` defaults to a dry run and can only
   remove listed project-owned paths.

## Consequences

- ROS 2, Nav2, Gazebo, ESP32 builds, PTY/CAN and Docker profiles stay `BLOCKED`, each with a stated
  blocker, until they run in a suitable environment.
- Host SIL results are labelled **host SIL**. They are never presented as Nav2, Gazebo, HIL or hardware
  results.
- Navigation in the host SIL uses a deliberately simple, clearly labelled stand-in (see the mission
  docs). It is a test driver for the command path and is not presented as a Nav2 equivalent.
