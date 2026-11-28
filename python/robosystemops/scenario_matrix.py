"""Generates scenarios/*.json: the deterministic host-SIL fault matrix (spec section 30).

Every scenario shares one base (seed, world, plant, localization stand-in, operator arming and
the M-001 multi-station mission) and differs only in faults, operator actions and expectations.
`robosystemops gen` writes the files; `robosystemops gen --check` and the tests detect drift.

Timeline of the nominal mission (from the recorded nominal run): pick_a leg 2-19 s, pick_b leg
22-49 s, outbound leg 52-71 s, dock leg 74-134 s. Faults are placed inside driving legs.
"""

from __future__ import annotations

import copy
import json

BASE = {
    "schema_version": 1,
    "seed": 42,
    "world": "worlds/warehouse.json",
    "start": {"station": "dock"},
    "plant": {"radius_error_left": 0.003, "slip_std": 0.01},
    "localization": {"mode": "oracle", "rate_hz": 5.0, "noise_m": 0.02, "noise_yaw_rad": 0.01},
    "operator": [
        {"t": 1.0, "action": "arm"},
        {
            "t": 2.0,
            "action": "submit_mission",
            "id": "M-001",
            "stations": ["pick_a", "pick_b", "outbound", "dock"],
            "dwell_s": 3.0,
        },
    ],
    "faults": [],
}
NO_FAULTS = {"firmware_faults": {"none": True}, "host_faults": {"none": True}}
LIMITS = {"collisions": 0, "max_abs_wheel_cmd_rad_s": {"le": 12.0}}
ABORTED = {"M-001": {"state": "FAILED", "error": "SAFETY_ABORT"}}


def _s(name, description, duration, faults=(), extra_ops=(), expect=None, **overrides):
    s = copy.deepcopy(BASE)
    s["name"] = name
    s["description"] = description
    s["duration_s"] = duration
    s["faults"] = list(faults)
    s["operator"] += list(extra_ops)
    s["operator"].sort(key=lambda a: a["t"])
    s.update(overrides)
    s["expect"] = expect or {}
    return s


def scenarios() -> list[dict]:
    out = [
        _s(
            "nominal_mission",
            "Multi-station mission dock -> pick_a -> pick_b -> outbound -> dock, no faults.",
            220.0,
            expect={
                "missions": {"M-001": {"state": "COMPLETED", "waypoints_reached": 4}},
                **LIMITS,
                **NO_FAULTS,
            },
        ),
        _s(
            "dynamic_obstacle",
            "A forklift drives into the x=10 cross aisle and parks across the robot's route: "
            "protective stop, blocked-edge replanning, mission still completes without contact.",
            260.0,
            dynamic_obstacles=[
                {
                    "name": "forklift",
                    "hx": 1.2,
                    "hy": 0.4,
                    "path": [
                        [0, 10.0, 10.5],
                        [24, 10.0, 10.5],
                        [30, 10.0, 6.0],
                        [200, 10.0, 6.0],
                        [206, 10.0, 10.5],
                    ],
                }
            ],
            expect={
                "missions": {"M-001": {"state": "COMPLETED", "waypoints_reached": 4}},
                **LIMITS,
                **NO_FAULTS,
                "summary": {"navigator.replans_total": {"ge": 1}},
                "trace_count": [{"column": "field_scale", "value": "0.000", "count": {"ge": 1}}],
            },
        ),
        _s(
            "unreachable_goal",
            "Mission to the enclosed cage station: no roadmap path; explicit failure, no motion.",
            30.0,
            operator=[
                {"t": 1.0, "action": "arm"},
                {
                    "t": 2.5,
                    "action": "submit_mission",
                    "id": "M-U",
                    "stations": ["cage"],
                    "dwell_s": 0.0,
                },
            ],
            expect={
                "missions": {"M-U": {"state": "FAILED", "error": "NAVIGATION_NO_PATH"}},
                "path_length_m": {"le": 0.05},
                **NO_FAULTS,
            },
        ),
        _s(
            "mission_cancel",
            "Operator cancels the mission during the pick_b leg: navigation stops, the robot "
            "comes to rest and stays there.",
            60.0,
            extra_ops=[{"t": 30.0, "action": "cancel_mission", "id": "M-001"}],
            expect={
                "missions": {"M-001": {"state": "CANCELED", "error": "CANCELED"}},
                "no_motion_between": [[33.0, 60.0]],
                **LIMITS,
                **NO_FAULTS,
            },
        ),
        _s(
            "lidar_dropout",
            "LiDAR stops delivering scans for 3 s while driving: stale sensor latches, "
            "controlled stop, mission aborted.",
            60.0,
            faults=[{"type": "lidar_dropout", "t": 30.0, "duration_s": 3.0}],
            expect={
                "missions": ABORTED,
                **LIMITS,
                "host_faults": {"includes": ["LIDAR_STALE"]},
                "firmware_faults": {"none": True},
                "after_fault": [
                    {
                        "fault": "lidar_dropout",
                        "supervisor_state_within_s": {"state": "FAULT_LATCHED", "s": 0.5},
                        "stopped_within_s": 2.5,
                        "drive_disabled_within_s": 2.5,
                    }
                ],
            },
        ),
        _s(
            "mcu_link_loss",
            "Serial link fails in both directions for 3 s: firmware command watchdog stops and "
            "latches on its own; host latches MCU_LINK_LOST; reconnect leaves the robot latched.",
            60.0,
            faults=[{"type": "link_disconnect", "t": 30.0, "duration_s": 3.0}],
            expect={
                "missions": ABORTED,
                **LIMITS,
                "firmware_faults": {"includes": ["CMD_TIMEOUT"]},
                "host_faults": {"includes": ["MCU_LINK_LOST"]},
                "firmware_final_state": "FAULT_LATCHED",
                "transport": {"handshakes": {"ge": 2}, "link_losses": {"ge": 1}},
                "after_fault": [
                    {
                        "fault": "link_disconnect",
                        "fw_fault_within_s": {"code": "CMD_TIMEOUT", "s": 0.3},
                        "stopped_within_s": 2.0,
                        "drive_disabled_within_s": 2.0,
                        "no_drive_until_s": 60.0,
                    }
                ],
            },
        ),
        _s(
            "bad_frames",
            "Corrupted-CRC full-speed commands, an oversized run and random garbage are injected "
            "into the host->MCU link during the mission: rejected, mission unaffected.",
            220.0,
            faults=[
                {"type": "inject_bad_crc_h2f", "t": 8.0, "duration_s": 0.1, "value": 10},
                {"type": "inject_oversize_h2f", "t": 10.0, "duration_s": 0.1, "value": 300},
                {"type": "inject_garbage_h2f", "t": 12.0, "duration_s": 0.1, "value": 200},
            ],
            expect={
                "missions": {"M-001": {"state": "COMPLETED", "waypoints_reached": 4}},
                **LIMITS,
                **NO_FAULTS,
                "firmware": {"rx_crc_errors": {"ge": 10}, "rx_framing_errors": {"ge": 1}},
            },
        ),
        _s(
            "host_termination",
            "Host process freezes for good while driving: the independent firmware watchdog "
            "stops the wheels without any host involvement.",
            45.0,
            faults=[{"type": "host_freeze", "t": 30.0}],
            expect={
                **LIMITS,
                "firmware_faults": {"includes": ["CMD_TIMEOUT"]},
                "firmware_final_state": "FAULT_LATCHED",
                "after_fault": [
                    {
                        "fault": "host_freeze",
                        "fw_fault_within_s": {"code": "CMD_TIMEOUT", "s": 0.3},
                        "stopped_within_s": 2.0,
                        "drive_disabled_within_s": 2.0,
                    }
                ],
            },
        ),
        _s(
            "reconnect_stale_replay",
            "Short link outage, automatic reconnect with a new session, then old-session frames "
            "captured while driving (incl. wheel commands) are replayed into the link: all "
            "rejected, robot stays disarmed until an explicit rearm.",
            50.0,
            faults=[
                {"type": "capture_h2f", "t": 29.5, "duration_s": 0.1},
                {"type": "link_disconnect", "t": 30.0, "duration_s": 1.0},
                {"type": "replay_stale_h2f", "t": 40.0, "duration_s": 0.1},
            ],
            expect={
                **LIMITS,
                "firmware_faults": {"includes": ["CMD_TIMEOUT"]},
                "firmware_final_state": "FAULT_LATCHED",
                "transport": {"handshakes": {"ge": 2}},
                "firmware": {"rx_rejected": {"ge": 10}},
                "no_motion_between": [[33.0, 50.0]],
                "after_fault": [{"fault": "link_disconnect", "no_drive_until_s": 50.0}],
            },
        ),
        _s(
            "encoder_stall",
            "Left encoder freezes while driving: stall/tracking detection cuts the drive "
            "immediately (the speed loop cannot be trusted) and latches.",
            50.0,
            faults=[{"type": "encoder_freeze_left", "t": 30.0, "duration_s": 10.0}],
            expect={
                "missions": ABORTED,
                "collisions": 0,
                "firmware_faults": {"any_of": ["STALL_LEFT", "TRACKING_LEFT"]},
                "host_faults": {"includes": ["FIRMWARE_FAULT"]},
                "after_fault": [{"fault": "encoder_freeze_left", "drive_disabled_within_s": 0.8}],
            },
        ),
        _s(
            "localization_loss",
            "Localization updates stop while driving: health rule trips after its timeout, "
            "controlled stop, mission aborted.",
            60.0,
            faults=[{"type": "localization_loss", "t": 30.0, "duration_s": 5.0}],
            expect={
                "missions": ABORTED,
                **LIMITS,
                "host_faults": {"includes": ["LOCALIZATION_LOST"]},
                "firmware_faults": {"none": True},
                "after_fault": [
                    {
                        "fault": "localization_loss",
                        "supervisor_state_within_s": {"state": "FAULT_LATCHED", "s": 1.3},
                        "stopped_within_s": 3.0,
                    }
                ],
            },
        ),
        _s(
            "localization_missing_at_start",
            "No localization from the start: the supervisor refuses to arm and the queued "
            "mission is never activated.",
            20.0,
            faults=[{"type": "localization_loss", "t": 0.0}],
            expect={
                "no_missions": True,
                "path_length_m": {"le": 0.02},
                "supervisor_final_state": "DISARMED",
                **NO_FAULTS,
            },
        ),
        _s(
            "ros_clock_jump",
            "ROS time jumps +1 h and later pauses for 5 s during the mission: safety timeouts "
            "use steady time only, so the run is identical to nominal.",
            220.0,
            faults=[
                {"type": "ros_clock_jump", "t": 30.0, "duration_s": 0.1, "value": 3600.0},
                {"type": "ros_clock_pause", "t": 60.0, "duration_s": 5.0},
            ],
            expect={
                "missions": {
                    "M-001": {"state": "COMPLETED", "end_s": {"approx": 137.08, "tol": 0.001}}
                },
                **LIMITS,
                **NO_FAULTS,
            },
        ),
        _s(
            "competing_sources",
            "An unauthorized teleop source floods aggressive commands, later an authorized "
            "teleop override runs for 2 s: priorities and limits hold.",
            220.0,
            faults=[{"type": "teleop_flood_unauthorized", "t": 10.0, "duration_s": 30.0}],
            extra_ops=[
                {
                    "t": 60.0,
                    "action": "teleop",
                    "v": 0.2,
                    "w": 0.0,
                    "duration_s": 2.0,
                    "authorized": True,
                }
            ],
            expect={
                "missions": {"M-001": {"state": "COMPLETED"}},
                **LIMITS,
                **NO_FAULTS,
                "summary": {"arbiter.rejected_non_finite": 0},
                "trace_count": [
                    {
                        "column": "arb_source",
                        "value": 0,
                        "between": [10.0, 40.0],
                        "count": {"eq": 0},
                    },
                    {
                        "column": "arb_source",
                        "value": 0,
                        "between": [60.0, 62.1],
                        "count": {"ge": 45},
                    },
                ],
            },
        ),
        _s(
            "estop_restart",
            "Physical E-stop input asserted while driving, released 2 s later: immediate cut, "
            "no motion until the operator clears and re-arms; a new mission then completes.",
            200.0,
            faults=[{"type": "estop_input", "t": 30.0, "duration_s": 2.0}],
            extra_ops=[
                {"t": 40.0, "action": "clear"},
                {"t": 42.0, "action": "arm"},
                {
                    "t": 43.0,
                    "action": "submit_mission",
                    "id": "M-002",
                    "stations": ["outbound", "dock"],
                    "dwell_s": 2.0,
                },
            ],
            expect={
                "missions": {
                    "M-001": {"state": "FAILED", "error": "SAFETY_ABORT"},
                    "M-002": {"state": "COMPLETED", "waypoints_reached": 2},
                },
                **LIMITS,
                "firmware_faults": {"includes": ["ESTOP_INPUT"]},
                "host_faults": {"includes": ["FIRMWARE_FAULT"]},
                "no_motion_between": [[31.0, 42.0]],
                "after_fault": [
                    {
                        "fault": "estop_input",
                        "drive_disabled_within_s": 0.05,
                        "no_drive_until_s": 42.0,
                    }
                ],
            },
        ),
        _s(
            "lossy_link",
            "20 % frame loss plus 5 ms latency/jitter on both link directions for two minutes: "
            "TTL and watchdog margins absorb it, mission completes.",
            220.0,
            faults=[
                {"type": "link_drop", "t": 5.0, "duration_s": 120.0, "value": 0.2},
                {"type": "link_latency", "t": 5.0, "duration_s": 120.0, "value": 0.005},
            ],
            expect={
                "missions": {"M-001": {"state": "COMPLETED", "waypoints_reached": 4}},
                **LIMITS,
                **NO_FAULTS,
                "summary": {"links.h2f.chunks_dropped": {"gt": 100}},
            },
        ),
        _s(
            "hero_mission",
            "Showcase: multi-station mission, a communication outage during the outbound leg "
            "(firmware stops on its own), explicit operator clear + rearm, new mission home.",
            200.0,
            faults=[{"type": "link_disconnect", "t": 58.0, "duration_s": 2.5}],
            extra_ops=[
                {"t": 66.0, "action": "clear"},
                {"t": 68.0, "action": "arm"},
                {
                    "t": 69.0,
                    "action": "submit_mission",
                    "id": "M-002",
                    "stations": ["outbound", "dock"],
                    "dwell_s": 2.0,
                },
            ],
            expect={
                "missions": {
                    "M-001": {"state": "FAILED", "error": "SAFETY_ABORT"},
                    "M-002": {"state": "COMPLETED", "waypoints_reached": 2},
                },
                **LIMITS,
                "firmware_faults": {"includes": ["CMD_TIMEOUT"]},
                "host_faults": {"includes": ["MCU_LINK_LOST"]},
                "after_fault": [
                    {
                        "fault": "link_disconnect",
                        "fw_fault_within_s": {"code": "CMD_TIMEOUT", "s": 0.3},
                        "stopped_within_s": 2.0,
                        "no_drive_until_s": 68.0,
                    }
                ],
            },
        ),
    ]
    return out


def files() -> dict[str, str]:
    return {f"scenarios/{s['name']}.json": json.dumps(s, indent=2) + "\n" for s in scenarios()}
