"""Benchmark aggregation and report rendering (no SIL binary needed)."""

from __future__ import annotations

from robosystemops import benchmark


def _summary(duration: float, clearance: float) -> dict:
    return {
        "missions": [{"state": "COMPLETED", "start_s": 2.0, "end_s": 2.0 + duration}],
        "path_length_m": 50.0,
        "min_clearance_m": clearance,
        "collisions": 0,
        "max_abs_wheel_cmd_rad_s": 8.0,
        "odometry": {"dead_reckoning_final_error_m": 1.0},
        "timing_wall_clock": {
            "host_cycle": {"p99_us": 20.0, "max_us": 100.0},
            "firmware_step": {"p99_us": 1.0, "max_us": 50.0},
        },
        "transport": {"link_losses": 0, "rx_crc_errors": 0},
    }


def test_aggregate_statistics():
    runs = [
        benchmark.run_metrics(_summary(100.0, 0.5), True),
        benchmark.run_metrics(_summary(110.0, 0.4), False),
    ]
    agg = benchmark.aggregate(runs)
    assert (agg["runs"], agg["passed"]) == (2, 1)
    assert agg["metrics"]["mission_s"]["mean"] == 105.0
    assert agg["metrics"]["min_clearance_m"]["min"] == 0.4


def test_failed_mission_has_no_duration():
    s = _summary(100.0, 0.5)
    s["missions"][0]["state"] = "FAILED"
    m = benchmark.run_metrics(s, False)
    assert m["mission_s"] is None
    assert benchmark.aggregate([m])["metrics"]["mission_s"] is None


def test_report_mentions_environment_and_caveat():
    runs = [benchmark.run_metrics(_summary(100.0, 0.5), True)]
    result = {
        "environment": {
            "utc": "2026-01-01T00:00:00Z",
            "git_sha": "0" * 40,
            "os": "TestOS",
            "machine": "x86_64",
            "processor": "",
            "python": "3.12",
            "note": "not real-time evidence",
        },
        "seeds": [1],
        "scenarios": {"nominal_mission": benchmark.aggregate(runs)},
    }
    md = benchmark.render_markdown(result)
    assert "not real-time evidence" in md and "`nominal_mission` | 1/1" in md
