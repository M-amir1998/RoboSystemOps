"""Scenario runner: execute host-SIL scenarios, record provenance, evaluate expectations.

A scenario JSON (scenarios/*.json) configures the C++ runner (`rso_sil`) and carries an `expect`
block that this module checks against the run outputs (summary.json, events.jsonl, trace.csv).
Results are written to <run>/result.json; the process exit code is non-zero when any check fails.
"""

from __future__ import annotations

import csv
import hashlib
import json
import os
import platform
import re
import subprocess
import sys
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path

from robosystemops.paths import repo_root
from robosystemops.storage import ensure_disk_headroom

FW_FAULTS = {
    "CMD_TIMEOUT": 0,
    "STALL_LEFT": 2,
    "STALL_RIGHT": 3,
    "TRACKING_LEFT": 4,
    "TRACKING_RIGHT": 5,
    "ESTOP_MSG": 6,
    "ESTOP_INPUT": 7,
    "TIMING_OVERRUN": 8,
    "BATTERY_LOW": 9,
    "CONFIG_INVALID": 10,
    "BATTERY_UNAVAILABLE": 11,
    "STOP_TIMEOUT": 12,
    "CLOCK_STUCK": 13,
}
STOP_SPEED = 0.02  # m/s and rad/s: "stopped" for evaluation purposes


class ScenarioError(RuntimeError):
    pass


@dataclass
class Check:
    name: str
    passed: bool
    detail: str
    measured: object = None


@dataclass
class RunResult:
    scenario: str
    run_dir: str
    passed: bool
    checks: list[Check] = field(default_factory=list)
    manifest: dict = field(default_factory=dict)


# --------------------------------------------------------------------------------------------
# Discovery and execution
# --------------------------------------------------------------------------------------------
def scenario_dir(root: Path) -> Path:
    return root / "scenarios"


def list_scenarios(root: Path) -> dict[str, Path]:
    return {p.stem: p for p in sorted(scenario_dir(root).glob("*.json"))}


def sil_binary(root: Path, preset: str) -> Path:
    exe = "rso_sil.exe" if os.name == "nt" else "rso_sil"
    return root / "build" / preset / "sim" / exe


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _git(root: Path, *args: str) -> str:
    try:
        return subprocess.run(
            ["git", "-C", str(root), *args], capture_output=True, text=True, check=True
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def _toolchain(root: Path, preset: str) -> dict:
    cache = root / "build" / preset / "CMakeCache.txt"
    out = {"preset": preset}
    if cache.is_file():
        text = cache.read_text(encoding="utf-8", errors="replace")
        for key in ("CMAKE_CXX_COMPILER", "CMAKE_BUILD_TYPE"):
            m = re.search(rf"^{key}:\w+=(.*)$", text, re.M)
            if m:
                out[key] = Path(m.group(1)).name if key == "CMAKE_CXX_COMPILER" else m.group(1)
    return out


def manifest(root: Path, scenario: Path, cfg: dict, binary: Path, preset: str) -> dict:
    world = scenario.parent / cfg["world"]
    dirty = _git(root, "status", "--porcelain")
    return {
        "schema_version": 1,
        "label": "host SIL",
        "git_sha": _git(root, "rev-parse", "HEAD"),
        "git_dirty": bool(dirty) and dirty != "unknown",
        "branch": _git(root, "rev-parse", "--abbrev-ref", "HEAD"),
        "scenario": scenario.stem,
        "scenario_sha256": _sha256(scenario),
        "world_sha256": _sha256(world) if world.is_file() else None,
        "binary_sha256": _sha256(binary),
        "seed": cfg.get("seed"),
        "sim_duration_s": cfg.get("duration_s"),
        "toolchain": _toolchain(root, preset),
        "os": f"{platform.system()} {platform.release()} ({platform.machine()})",
        "python": platform.python_version(),
        "started_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "ros_distro": os.environ.get("ROS_DISTRO", "none (host SIL, no ROS)"),
        "rmw": os.environ.get("RMW_IMPLEMENTATION", "none (host SIL)"),
    }


def run_scenario(
    root: Path, name: str, out_root: Path, preset: str = "host-release", seed: int | None = None
) -> RunResult:
    scenarios = list_scenarios(root)
    if name not in scenarios:
        raise ScenarioError(f"unknown scenario {name!r}; available: {', '.join(scenarios)}")
    path = scenarios[name]
    cfg = json.loads(path.read_text(encoding="utf-8"))
    binary = sil_binary(root, preset)
    if not binary.is_file():
        raise ScenarioError(f"{binary} not found: run `robosystemops build --preset {preset}`")
    ensure_disk_headroom(root)
    run_dir = out_root / name
    run_dir.mkdir(parents=True, exist_ok=True)
    man = manifest(root, path, cfg, binary, preset)
    cmd = [str(binary), "--scenario", str(path), "--out", str(run_dir)]
    if seed is not None:
        cmd += ["--seed", str(seed)]
        man["seed"] = seed
    t0 = time.perf_counter()
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
    man["wall_time_s"] = round(time.perf_counter() - t0, 3)
    man["command"] = ["rso_sil", "--scenario", f"scenarios/{path.name}", "--out", f"<run>/{name}"]
    man["exit_code"] = proc.returncode
    if proc.returncode != 0:
        res = RunResult(
            name,
            str(run_dir),
            False,
            [Check("runner_exit", False, (proc.stderr or proc.stdout).strip()[:500])],
            man,
        )
    else:
        checks = evaluate(cfg.get("expect", {}), run_dir)
        res = RunResult(name, str(run_dir), all(c.passed for c in checks), checks, man)
    (run_dir / "result.json").write_text(
        json.dumps(asdict(res), indent=2, default=str) + "\n", encoding="utf-8"
    )
    return res


# --------------------------------------------------------------------------------------------
# Evaluation
# --------------------------------------------------------------------------------------------
def load_outputs(run_dir: Path) -> tuple[dict, list[dict], list[dict]]:
    summary = json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))
    events = [
        json.loads(line)
        for line in (run_dir / "events.jsonl").read_text(encoding="utf-8").splitlines()
        if line
    ]
    with (run_dir / "trace.csv").open(newline="", encoding="utf-8") as f:
        trace = list(csv.DictReader(f))
    return summary, events, trace


def _cmp(value, spec) -> bool:
    if isinstance(spec, dict):
        ok = True
        if "eq" in spec:
            ok &= value == spec["eq"]
        if "le" in spec:
            ok &= value <= spec["le"]
        if "lt" in spec:
            ok &= value < spec["lt"]
        if "ge" in spec:
            ok &= value >= spec["ge"]
        if "gt" in spec:
            ok &= value > spec["gt"]
        if "in" in spec:
            ok &= value in spec["in"]
        if "approx" in spec:
            ok &= abs(value - spec["approx"]) <= spec.get("tol", 1e-6)
        return bool(ok)
    return value == spec


def _fw_fault_names(mask: int) -> list[str]:
    return [n for n, b in FW_FAULTS.items() if mask & (1 << b)]


def _fault_window(events: list[dict], fault: str) -> tuple[float, float | None]:
    start = next(
        (e["t"] for e in events if e["kind"] == "fault_start" and e["type"] == fault), None
    )
    if start is None:
        raise ScenarioError(f"fault {fault!r} never started")
    end = next(
        (
            e["t"]
            for e in events
            if e["kind"] == "fault_end" and e["type"] == fault and e["t"] >= start
        ),
        None,
    )
    return start, end


def _f(row: dict, key: str) -> float:
    return float(row[key])


def evaluate(expect: dict, run_dir: Path) -> list[Check]:
    summary, events, trace = load_outputs(run_dir)
    checks: list[Check] = []

    def add(name: str, ok: bool, detail: str, measured=None):
        checks.append(Check(name, bool(ok), detail, measured))

    for mid, spec in expect.get("missions", {}).items():
        m = next((x for x in summary["missions"] if x["id"] == mid), None)
        if m is None:
            add(f"mission[{mid}]", False, "mission not found in summary")
            continue
        for key, want in spec.items():
            add(f"mission[{mid}].{key}", _cmp(m.get(key), want), f"want {want}", m.get(key))
    for key in ("collisions", "max_abs_wheel_cmd_rad_s", "path_length_m", "min_clearance_m"):
        if key in expect:
            add(key, _cmp(summary[key], expect[key]), f"want {expect[key]}", summary[key])
    if "no_missions" in expect:
        add(
            "no_missions",
            not summary["missions"],
            "no mission must have started",
            [m["id"] for m in summary["missions"]],
        )

    fw_seen = _fw_fault_names(summary["firmware"]["fault_flags_seen"])
    host_seen = sorted({f["fault"] for f in summary["supervisor"]["fault_history"]})
    for label, seen, spec in (
        ("firmware_faults", fw_seen, expect.get("firmware_faults")),
        ("host_faults", host_seen, expect.get("host_faults")),
    ):
        if spec is None:
            continue
        if spec.get("none"):
            add(f"{label}.none", not seen, "no faults expected", seen)
        for name in spec.get("includes", []):
            add(f"{label}.includes[{name}]", name in seen, "must be seen", seen)
        if spec.get("any_of"):
            add(
                f"{label}.any_of",
                any(n in seen for n in spec["any_of"]),
                f"one of {spec['any_of']}",
                seen,
            )
        for name in spec.get("excludes", []):
            add(f"{label}.excludes[{name}]", name not in seen, "must not be seen", seen)
    for key, path in (
        ("firmware_final_state", ("firmware", "final_state")),
        ("supervisor_final_state", ("supervisor", "final_state")),
    ):
        if key in expect:
            v = summary[path[0]][path[1]]
            add(key, _cmp(v, expect[key]), f"want {expect[key]}", v)
    for section in ("firmware", "transport"):
        for key, want in expect.get(section, {}).items():
            v = summary[section][key]
            add(f"{section}.{key}", _cmp(v, want), f"want {want}", v)
    for dotted, want in expect.get("summary", {}).items():
        v = summary
        for part in dotted.split("."):
            v = v[part]
        add(f"summary.{dotted}", _cmp(v, want), f"want {want}", v)

    times = [_f(r, "t") for r in trace]
    for spec in expect.get("after_fault", []):
        fault = spec["fault"]
        t0, _ = _fault_window(events, fault)
        rows = [r for r in trace if _f(r, "t") >= t0]
        if "drive_disabled_within_s" in spec:
            off = next((_f(r, "t") for r in rows if r["drive_enabled"] == "0"), None)
            lat = None if off is None else round(off - t0, 3)
            add(
                f"{fault}.drive_disabled_within_s",
                lat is not None and lat <= spec["drive_disabled_within_s"],
                f"<= {spec['drive_disabled_within_s']} s",
                lat,
            )
        if "stopped_within_s" in spec:
            stop = next(
                (
                    _f(r, "t")
                    for r in rows
                    if abs(_f(r, "truth_v")) < STOP_SPEED and abs(_f(r, "truth_w")) < STOP_SPEED
                ),
                None,
            )
            lat = None if stop is None else round(stop - t0, 3)
            add(
                f"{fault}.stopped_within_s",
                lat is not None and lat <= spec["stopped_within_s"],
                f"<= {spec['stopped_within_s']} s",
                lat,
            )
        if "fw_fault_within_s" in spec:
            want = spec["fw_fault_within_s"]
            bit = 1 << FW_FAULTS[want["code"]]
            hit = next((_f(r, "t") for r in rows if int(r["fw_faults"]) & bit), None)
            lat = None if hit is None else round(hit - t0, 3)
            add(
                f"{fault}.fw_fault[{want['code']}]_within_s",
                lat is not None and lat <= want["s"],
                f"<= {want['s']} s",
                lat,
            )
        if "supervisor_state_within_s" in spec:
            want = spec["supervisor_state_within_s"]
            hit = next((_f(r, "t") for r in rows if r["sup_state"] == want["state"]), None)
            lat = None if hit is None else round(hit - t0, 3)
            add(
                f"{fault}.supervisor[{want['state']}]_within_s",
                lat is not None and lat <= want["s"],
                f"<= {want['s']} s",
                lat,
            )
        if "no_drive_until_s" in spec:
            off = next((_f(r, "t") for r in rows if r["drive_enabled"] == "0"), None)
            t_end = spec["no_drive_until_s"]
            window = [r for r in trace if off is not None and off <= _f(r, "t") < t_end]
            on = [r for r in window if r["drive_enabled"] == "1"]
            add(
                f"{fault}.no_drive_until[{t_end}]",
                off is not None and not on,
                "drive stays disabled (no automatic resumption)",
                None if not on else _f(on[0], "t"),
            )
    for spec in expect.get("no_motion_between", []):
        a, b = spec
        window = [r for r in trace if a <= _f(r, "t") <= b]
        vmax = max((abs(_f(r, "truth_v")) for r in window), default=0.0)
        add(
            f"no_motion_between[{a},{b}]",
            window and vmax < STOP_SPEED,
            f"|v| < {STOP_SPEED}",
            round(vmax, 4),
        )
    for spec in expect.get("trace_count", []):
        a, b = spec.get("between", [times[0], times[-1]])
        n = sum(
            1 for r in trace if a <= _f(r, "t") <= b and r[spec["column"]] == str(spec["value"])
        )
        add(
            f"trace_count[{spec['column']}=={spec['value']} in {a}-{b}]",
            _cmp(n, spec["count"]),
            f"want {spec['count']}",
            n,
        )
    if expect.get("event_kinds"):
        kinds = {e["kind"] for e in events}
        for k in expect["event_kinds"]:
            add(f"event[{k}]", k in kinds, "event kind present", sorted(kinds))
    return checks


def format_result(res: RunResult) -> str:
    lines = [f"{'PASS' if res.passed else 'FAIL'}  {res.scenario}  ({res.run_dir})"]
    for c in res.checks:
        mark = "ok " if c.passed else "XX "
        lines.append(f"    {mark}{c.name:<52} measured={c.measured!s:<24} {c.detail}")
    return "\n".join(lines)


def main_run(names: list[str], preset: str, out: Path | None, seed: int | None) -> int:
    root = repo_root()
    out_root = out or (root / "runs" / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ"))
    if names == ["all"]:
        names = list(list_scenarios(root))
    failed = 0
    results = []
    for n in names:
        res = run_scenario(root, n, out_root, preset, seed)
        results.append(res)
        print(format_result(res))
        failed += 0 if res.passed else 1
    index = {
        "runs": [
            {
                "scenario": r.scenario,
                "passed": r.passed,
                "checks": len(r.checks),
                "failed_checks": [c.name for c in r.checks if not c.passed],
            }
            for r in results
        ]
    }
    (out_root / "index.json").write_text(json.dumps(index, indent=2) + "\n", encoding="utf-8")
    print(f"\n{len(results) - failed}/{len(results)} scenarios passed; results in {out_root}")
    return 1 if failed else 0


def main_list() -> int:
    root = repo_root()
    for name, path in list_scenarios(root).items():
        desc = json.loads(path.read_text(encoding="utf-8")).get("description", "")
        print(f"{name:<34} {desc[:90]}")
    return 0


if __name__ == "__main__":
    sys.exit(main_list())
