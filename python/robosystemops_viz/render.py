"""Render README assets from recorded host-SIL runs (trace.csv, scans.jsonl, events.jsonl).

Nothing is drawn by hand: every path, scan point and state label comes from a run directory.
usage: python -m robosystemops_viz.render <runs_root> <out_dir>
"""

from __future__ import annotations

import csv
import hashlib
import itertools
import json
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
STATE_COLOR = {
    "ACTIVE": "#2e7d32",
    "DEGRADED": "#f9a825",
    "FAULT_LATCHED": "#c62828",
    "E_STOP_REQUESTED": "#6a1b9a",
    "STOPPING": "#ef6c00",
    "DISARMED": "#546e7a",
    "ARMING": "#0277bd",
    "BOOT": "#546e7a",
}


def load(run: Path):
    with (run / "trace.csv").open(encoding="utf-8") as f:
        trace = list(csv.DictReader(f))
    scans = [json.loads(x) for x in (run / "scans.jsonl").read_text().splitlines() if x]
    events = [json.loads(x) for x in (run / "events.jsonl").read_text().splitlines() if x]
    return trace, scans, events


def boxes(scenario: str):
    sc = json.loads((REPO / "scenarios" / f"{scenario}.json").read_text())
    world = json.loads((REPO / "scenarios" / sc["world"]).read_text())
    return world, sc


def box_corners(b):
    c, s = math.cos(b.get("yaw", 0.0)), math.sin(b.get("yaw", 0.0))
    pts = [(b["hx"], b["hy"]), (-b["hx"], b["hy"]), (-b["hx"], -b["hy"]), (b["hx"], -b["hy"])]
    return [(b["cx"] + c * x - s * y, b["cy"] + s * x + c * y) for x, y in pts]


def dyn_pos(d, t):
    p = d["path"]
    if t <= p[0][0]:
        return p[0][1], p[0][2]
    for a, b in itertools.pairwise(p):
        if t <= b[0]:
            u = (t - a[0]) / max(b[0] - a[0], 1e-9)
            return a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])
    return p[-1][1], p[-1][2]


def draw_world(ax, world, sc, t):
    for b in world["boxes"]:
        ax.add_patch(Polygon(box_corners(b), closed=True, fc="#37474f", ec="none"))
    for d in sc.get("dynamic_obstacles", []):
        x, y = dyn_pos(d, t)
        ax.add_patch(
            Polygon(
                box_corners({"cx": x, "cy": y, "hx": d["hx"], "hy": d["hy"]}),
                closed=True,
                fc="#ff7043",
                ec="#bf360c",
            )
        )
    nodes = {n["name"]: n for n in world["roadmap"]["nodes"]}
    for a, b in world["roadmap"]["edges"]:
        ax.plot(
            [nodes[a]["x"], nodes[b]["x"]],
            [nodes[a]["y"], nodes[b]["y"]],
            color="#cfd8dc",
            lw=0.8,
            zorder=0,
        )
    for s in world["stations"]:
        ax.plot(s["x"], s["y"], marker="s", ms=7, color="#1565c0", alpha=0.6)
        ax.text(s["x"], s["y"] + 0.35, s["name"], ha="center", fontsize=7, color="#0d47a1")
    ax.set_xlim(-0.3, 20.3)
    ax.set_ylim(-0.3, 12.3)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])


def footprint(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(0.275, 0.21), (-0.275, 0.21), (-0.275, -0.21), (0.275, -0.21)]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


def f(r, k):
    return float(r[k])


def hero(run: Path, out: Path, step_s=2.0, fps=8):
    trace, scans, events = load(run)
    world, sc = boxes(run.name)
    frames = []
    t_end = f(trace[-1], "t")
    fault = [e for e in events if e["kind"] == "fault_start"]
    t = 0.0
    while t <= t_end:
        rows = [r for r in trace if f(r, "t") <= t]
        r = rows[-1]
        fig = plt.figure(figsize=(8.0, 5.0), dpi=80)
        ax = fig.add_axes([0.01, 0.30, 0.98, 0.62])
        draw_world(ax, world, sc, t)
        ax.plot(
            [f(q, "truth_x") for q in rows],
            [f(q, "truth_y") for q in rows],
            color="#00897b",
            lw=1.6,
            label="ground truth (evaluation only)",
        )
        ax.plot(
            [f(q, "dr_x") for q in rows],
            [f(q, "dr_y") for q in rows],
            color="#8e24aa",
            lw=1.0,
            ls="--",
            label="wheel odometry (dead reckoning)",
        )
        sc_now = [s for s in scans if s["t"] <= t]
        if sc_now:
            s = sc_now[-1]
            x, y, yaw = s["truth"]
            lx, ly = x + 0.18 * math.cos(yaw), y + 0.18 * math.sin(yaw)
            pts = [
                (
                    lx + rr * math.cos(yaw + s["angle_min"] + i * s["angle_increment"]),
                    ly + rr * math.sin(yaw + s["angle_min"] + i * s["angle_increment"]),
                )
                for i, rr in enumerate(s["ranges"])
                if rr > 0
            ]
            if pts:
                ax.scatter(*zip(*pts, strict=True), s=2, color="#e53935", label="LiDAR")
        sup = r["sup_state"]
        ax.add_patch(
            Polygon(
                footprint(f(r, "truth_x"), f(r, "truth_y"), f(r, "truth_yaw")),
                closed=True,
                fc=STATE_COLOR.get(sup, "#333"),
                ec="black",
            )
        )
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, 1.09), ncol=3, fontsize=7, frameon=False)
        active_fault = [e for e in fault if e["t"] <= t <= e["t"] + 2.5]
        ax.set_title(
            f"t={t:5.1f}s  mission {r['mission_id'] or '-'} {r['mission_state']}  |  "
            f"supervisor {sup}  |  firmware {r['fw_state']}"
            + ("   << LINK FAULT INJECTED >>" if active_fault else ""),
            fontsize=8,
            color=STATE_COLOR.get(sup, "black"),
            pad=14,
        )
        bx = fig.add_axes([0.07, 0.05, 0.90, 0.20])
        tt = [f(q, "t") for q in rows]
        bx.plot(tt, [f(q, "wheel_cmd_l") for q in rows], lw=0.8, label="host wheel cmd L")
        bx.plot(tt, [f(q, "fw_setpoint_l") for q in rows], lw=0.8, label="firmware setpoint L")
        bx.plot(tt, [f(q, "fw_meas_l") for q in rows], lw=0.8, label="measured L (telemetry)")
        bx.fill_between(
            tt,
            -1,
            [13 * int(q["drive_enabled"]) for q in rows],
            color="#c8e6c9",
            alpha=0.4,
            step="post",
            label="drive enabled",
        )
        bx.set_xlim(0, t_end)
        bx.set_ylim(-2, 13)
        bx.set_ylabel("rad/s", fontsize=7)
        bx.tick_params(labelsize=6)
        bx.legend(fontsize=6, ncol=4, loc="upper left", frameon=False)
        fig.text(
            0.99,
            0.005,
            "host SIL: real firmware core + wire protocol + host stack; "
            "navigation/localization are labelled stand-ins (not Nav2/AMCL)",
            ha="right",
            fontsize=6,
            color="#555",
        )
        fig.canvas.draw()
        img = Image.frombuffer(
            "RGBA", fig.canvas.get_width_height(), fig.canvas.buffer_rgba()
        ).convert("RGB")
        frames.append(img.quantize(colors=64, method=Image.Quantize.MEDIANCUT))
        plt.close(fig)
        t += step_s
    frames[0].save(
        out,
        save_all=True,
        append_images=frames[1:],
        duration=int(1000 / fps),
        loop=0,
        optimize=True,
    )
    return len(frames)


def fault_timeline(run: Path, out: Path, window=(25.0, 40.0)):
    trace, _, events = load(run)
    rows = [r for r in trace if window[0] <= f(r, "t") <= window[1]]
    t = [f(r, "t") for r in rows]
    fig, ax = plt.subplots(3, 1, figsize=(8, 5), dpi=90, sharex=True)
    ax[0].plot(t, [f(r, "wheel_cmd_l") for r in rows], label="host wheel cmd L")
    ax[0].plot(t, [f(r, "fw_setpoint_l") for r in rows], label="firmware setpoint L")
    ax[0].plot(t, [f(r, "truth_v") / 0.075 for r in rows], label="true body speed / r", lw=0.8)
    ax[0].set_ylabel("rad/s")
    ax[0].legend(fontsize=7)
    ax[1].step(t, [int(r["drive_enabled"]) for r in rows], where="post", color="#2e7d32")
    ax[1].set_ylabel("drive\nenabled")
    states = sorted({r["fw_state"] for r in rows})
    ax[2].step(t, [states.index(r["fw_state"]) for r in rows], where="post", label="firmware")
    ax[2].set_yticks(range(len(states)), states, fontsize=7)
    for e in events:
        if e["kind"] in ("fault_start", "fault_end") and window[0] <= e["t"] <= window[1]:
            for a in ax:
                a.axvline(e["t"], color="#c62828", ls="--", lw=0.8)
            ax[0].text(
                e["t"],
                ax[0].get_ylim()[1] * 0.9,
                e["kind"].replace("_", " "),
                fontsize=7,
                color="#c62828",
            )
    ax[2].set_xlabel("simulation time [s]")
    fig.suptitle(f"{run.name}: link outage -> firmware watchdog (host SIL)", fontsize=10)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def drift(run: Path, out: Path):
    trace, _, _ = load(run)
    world, sc = boxes(run.name)
    fig, ax = plt.subplots(figsize=(8, 5), dpi=90)
    draw_world(ax, world, sc, 0.0)
    ax.plot(
        [f(r, "truth_x") for r in trace],
        [f(r, "truth_y") for r in trace],
        color="#00897b",
        label="ground truth",
    )
    ax.plot(
        [f(r, "dr_x") for r in trace],
        [f(r, "dr_y") for r in trace],
        color="#8e24aa",
        ls="--",
        label="wheel odometry (0.3 % radius error, 1 % slip)",
    )
    ax.plot(
        [f(r, "loc_x") for r in trace],
        [f(r, "loc_y") for r in trace],
        color="#ffa000",
        lw=0.8,
        label="oracle-corrected pose used by navigation (stand-in)",
    )
    ax.legend(fontsize=7, loc="upper center", bbox_to_anchor=(0.5, 1.12), ncol=2)
    fig.savefig(out, bbox_inches="tight")
    plt.close(fig)


def main(runs_root: Path, out_dir: Path) -> int:
    out_dir.mkdir(parents=True, exist_ok=True)
    assets = []
    n = hero(runs_root / "hero_mission", out_dir / "hero_mission.gif")
    assets.append(("hero_mission.gif", "hero_mission", f"{n} frames, 2 s sim per frame"))
    n = hero(runs_root / "dynamic_obstacle", out_dir / "dynamic_obstacle.gif", step_s=2.5)
    assets.append(("dynamic_obstacle.gif", "dynamic_obstacle", f"{n} frames"))
    fault_timeline(runs_root / "mcu_link_loss", out_dir / "watchdog_fault.png")
    assets.append(("watchdog_fault.png", "mcu_link_loss", "window 25-40 s"))
    drift(runs_root / "nominal_mission", out_dir / "odometry_drift.png")
    assets.append(("odometry_drift.png", "nominal_mission", "full run"))
    manifest = {
        "generated_by": "python -m robosystemops_viz.render <runs> docs/assets",
        "label": "host SIL",
        "assets": [],
    }
    for name, scen, note in assets:
        run = runs_root / scen
        res = json.loads((run / "result.json").read_text())
        manifest["assets"].append(
            {
                "file": name,
                "scenario": scen,
                "note": note,
                "bytes": (out_dir / name).stat().st_size,
                "trace_sha256": hashlib.sha256((run / "trace.csv").read_bytes()).hexdigest(),
                "git_sha": res["manifest"]["git_sha"],
                "seed": res["manifest"]["seed"],
                "limitations": "deterministic SIL plant; navigation and localization stand-ins",
            }
        )
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    for a in manifest["assets"]:
        print(a["file"], a["bytes"])
    return 0


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1]), Path(sys.argv[2])))
