"""Unit tests of the scenario expectation evaluator on synthetic run outputs (no binary needed):
a broken run must fail the checks that describe it."""

from __future__ import annotations

import csv
import json
from pathlib import Path

from robosystemops import scenario_matrix, scenarios

COLS = [
    "t",
    "truth_v",
    "truth_w",
    "drive_enabled",
    "fw_faults",
    "sup_state",
    "arb_source",
    "field_scale",
]


def _write_run(tmp: Path, rows: list[dict], events: list[dict], summary: dict) -> Path:
    tmp.mkdir(parents=True, exist_ok=True)
    with (tmp / "trace.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLS)
        w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, "0") for c in COLS})
    (tmp / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events))
    (tmp / "summary.json").write_text(json.dumps(summary))
    return tmp


def _summary(**kw) -> dict:
    s = {
        "missions": [],
        "collisions": 0,
        "max_abs_wheel_cmd_rad_s": 5.0,
        "path_length_m": 1.0,
        "min_clearance_m": 0.5,
        "firmware": {"fault_flags_seen": 0, "final_state": "ACTIVE", "rx_rejected": 0},
        "supervisor": {"final_state": "ACTIVE", "fault_history": []},
        "transport": {"handshakes": 1},
        "navigator": {"replans_total": 0},
        "links": {"h2f": {"chunks_dropped": 0}},
    }
    s.update(kw)
    return s


def test_watchdog_latency_and_no_resumption_are_detected(tmp_path):
    # Fault at t=1.0; the drive is disabled at 1.2 but re-enables at 1.6 (a resumption bug).
    rows = [
        {
            "t": t / 10,
            "truth_v": 0.3 if t < 13 else 0.0,
            "drive_enabled": "0" if 12 <= t < 16 else "1",
            "fw_faults": "1" if t >= 12 else "0",
            "sup_state": "ACTIVE",
        }
        for t in range(0, 30)
    ]
    events = [{"t": 1.0, "kind": "fault_start", "type": "link_disconnect"}]
    run = _write_run(tmp_path, rows, events, _summary())
    checks = {
        c.name: c
        for c in scenarios.evaluate(
            {
                "after_fault": [
                    {
                        "fault": "link_disconnect",
                        "drive_disabled_within_s": 0.3,
                        "fw_fault_within_s": {"code": "CMD_TIMEOUT", "s": 0.3},
                        "no_drive_until_s": 2.9,
                    }
                ]
            },
            run,
        )
    }
    assert checks["link_disconnect.drive_disabled_within_s"].passed
    assert checks["link_disconnect.drive_disabled_within_s"].measured == 0.2
    assert checks["link_disconnect.fw_fault[CMD_TIMEOUT]_within_s"].passed
    assert not checks["link_disconnect.no_drive_until[2.9]"].passed, "resumption must be caught"


def test_mission_and_fault_set_checks(tmp_path):
    summ = _summary(
        missions=[{"id": "M", "state": "FAILED", "error": "SAFETY_ABORT"}],
        firmware={"fault_flags_seen": 1 << 2, "final_state": "FAULT_LATCHED", "rx_rejected": 0},
    )
    run = _write_run(tmp_path, [{"t": 0.0}], [], summ)
    checks = scenarios.evaluate(
        {
            "missions": {"M": {"state": "COMPLETED"}},
            "firmware_faults": {"none": True, "any_of": ["STALL_LEFT", "TRACKING_LEFT"]},
        },
        run,
    )
    by = {c.name: c.passed for c in checks}
    assert by["mission[M].state"] is False
    assert by["firmware_faults.none"] is False
    assert by["firmware_faults.any_of"] is True


def test_motion_window_and_trace_counts(tmp_path):
    rows = [
        {"t": t, "truth_v": 0.5 if t == 3 else 0.0, "arb_source": "0" if t < 2 else "1"}
        for t in range(6)
    ]
    run = _write_run(tmp_path, rows, [], _summary())
    checks = {
        c.name: c
        for c in scenarios.evaluate(
            {
                "no_motion_between": [[2, 5]],
                "trace_count": [{"column": "arb_source", "value": 0, "count": {"eq": 2}}],
            },
            run,
        )
    }
    assert not checks["no_motion_between[2,5]"].passed
    assert checks["trace_count[arb_source==0 in 0.0-5.0]"].passed


def test_matrix_covers_required_rows():
    names = {s["name"] for s in scenario_matrix.scenarios()}
    required = {
        "nominal_mission",
        "dynamic_obstacle",
        "unreachable_goal",
        "mission_cancel",
        "lidar_dropout",
        "mcu_link_loss",
        "bad_frames",
        "host_termination",
        "reconnect_stale_replay",
        "encoder_stall",
        "localization_missing_at_start",
        "ros_clock_jump",
        "competing_sources",
        "estop_restart",
    }
    assert required <= names
    for s in scenario_matrix.scenarios():
        assert s["expect"], f"{s['name']} has no expectations"
