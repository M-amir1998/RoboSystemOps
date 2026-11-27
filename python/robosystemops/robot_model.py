"""Robot parameters (single source), URDF expansion via xacro, and physical/frame validation.

The canonical parameter file is ``ros_ws/src/rs_description/config/robot.yaml``. Everything that
needs robot geometry (URDF, generated firmware defaults, SIL plant, controller configs) derives
from it; validators here keep the derived artifacts consistent.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import yaml

DESCRIPTION_DIR = Path("ros_ws") / "src" / "rs_description"
PARAMS_REL = DESCRIPTION_DIR / "config" / "robot.yaml"
XACRO_REL = DESCRIPTION_DIR / "urdf" / "rso_amr.urdf.xacro"
REQUIRED_FRAMES = (
    "base_link",
    "chassis_link",
    "left_wheel_link",
    "right_wheel_link",
    "caster_link",
    "laser_link",
    "imu_link",
)
_TOL = 1e-9


class ParamError(ValueError):
    """Raised with every detected problem, not just the first."""

    def __init__(self, problems: list[str]):
        super().__init__("; ".join(problems))
        self.problems = problems


# --------------------------------------------------------------------------------------------
# Parameters
# --------------------------------------------------------------------------------------------
def _polygon_area(pts: list[list[float]]) -> float:
    return 0.5 * sum(
        pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1]
        for i in range(len(pts))
    )


def _segments_intersect(a, b, c, d) -> bool:
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    return o1 * o2 < 0 and o3 * o4 < 0


def _point_in_polygon(x: float, y: float, pts: list[list[float]]) -> bool:
    inside = False
    for i in range(len(pts)):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % len(pts)]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def validate_params(p: dict) -> list[str]:
    problems: list[str] = []

    def num(section: str, key: str, positive: bool = True) -> float:
        try:
            v = p[section][key]
        except (KeyError, TypeError):
            problems.append(f"{section}.{key}: missing")
            return float("nan")
        if isinstance(v, bool) or not isinstance(v, int | float) or not math.isfinite(v):
            problems.append(f"{section}.{key}: must be a finite number, got {v!r}")
            return float("nan")
        if positive and v <= 0:
            problems.append(f"{section}.{key}: must be > 0, got {v}")
        return float(v)

    if p.get("schema_version") != 1:
        problems.append("schema_version: expected 1")
    for key in ("length_m", "width_m", "height_m", "ground_clearance_m", "mass_kg"):
        num("base", key)
    r = num("wheels", "radius_m")
    num("wheels", "width_m")
    track = num("wheels", "track_width_m")
    num("wheels", "x_offset_m", positive=False)
    num("wheels", "mass_kg")
    num("caster", "x_offset_m", positive=False)
    num("caster", "radius_m")
    num("caster", "mass_kg")
    for key in (
        "gear_ratio",
        "encoder_counts_per_motor_rev",
        "no_load_wheel_speed_rad_s",
        "time_constant_s",
        "deadband_duty",
        "max_duty",
    ):
        num("drive", key)
    limits = {
        k: num("limits", k)
        for k in (
            "max_linear_velocity_m_s",
            "max_angular_velocity_rad_s",
            "max_linear_accel_m_s2",
            "max_angular_accel_rad_s2",
            "max_wheel_velocity_rad_s",
            "max_wheel_accel_rad_s2",
        )
    }
    timing = {
        k: num("timing", k)
        for k in (
            "firmware_control_rate_hz",
            "host_control_rate_hz",
            "command_ttl_ms",
            "firmware_command_timeout_ms",
            "telemetry_rate_hz",
            "heartbeat_rate_hz",
            "host_telemetry_timeout_ms",
        )
    }
    for sensor in ("lidar", "imu"):
        num(sensor, "mass_kg")
        num(sensor, "rate_hz")
        sec = p.get(sensor, {})
        for vec in ("xyz_m", "rpy_rad"):
            v = sec.get(vec)
            if not (
                isinstance(v, list) and len(v) == 3 and all(isinstance(x, int | float) for x in v)
            ):
                problems.append(f"{sensor}.{vec}: expected list of 3 numbers")
        if not isinstance(sec.get("frame"), str) or not sec.get("frame"):
            problems.append(f"{sensor}.frame: missing")
    lmin, lmax = num("lidar", "range_min_m"), num("lidar", "range_max_m")
    if lmin >= lmax:
        problems.append("lidar: range_min_m must be < range_max_m")
    samples = p.get("lidar", {}).get("samples")
    if not isinstance(samples, int) or isinstance(samples, bool) or samples < 8:
        problems.append("lidar.samples: integer >= 8 required")

    if problems:  # derived checks below need valid numbers
        return problems

    d = p["drive"]
    if not 0 <= d["deadband_duty"] < d["max_duty"] <= 1.0:
        problems.append("drive: require 0 <= deadband_duty < max_duty <= 1")
    if not float(d["encoder_counts_per_motor_rev"]).is_integer():
        problems.append("drive.encoder_counts_per_motor_rev: must be an integer")
    if limits["max_wheel_velocity_rad_s"] >= d["no_load_wheel_speed_rad_s"] * d["max_duty"]:
        problems.append(
            "limits.max_wheel_velocity_rad_s must leave headroom below "
            "no_load_wheel_speed_rad_s * max_duty"
        )
    if limits["max_linear_velocity_m_s"] / r > limits["max_wheel_velocity_rad_s"] + _TOL:
        problems.append("limits: max_linear_velocity_m_s / radius exceeds max_wheel_velocity_rad_s")
    if (limits["max_angular_velocity_rad_s"] * track / 2.0) / r > limits[
        "max_wheel_velocity_rad_s"
    ]:
        problems.append("limits: in-place rotation at max_angular_velocity exceeds wheel limit")

    fw_hz, host_hz = timing["firmware_control_rate_hz"], timing["host_control_rate_hz"]
    if fw_hz < host_hz:
        problems.append("timing: firmware control rate must be >= host control rate")
    host_period_ms = 1000.0 / host_hz
    if timing["command_ttl_ms"] < 2.0 * host_period_ms:
        problems.append("timing.command_ttl_ms must cover >= 2 host control periods")
    if timing["firmware_command_timeout_ms"] <= timing["command_ttl_ms"]:
        problems.append("timing.firmware_command_timeout_ms must exceed command_ttl_ms")
    if timing["host_telemetry_timeout_ms"] < 2.0 * 1000.0 / timing["telemetry_rate_hz"]:
        problems.append("timing.host_telemetry_timeout_ms must cover >= 2 telemetry periods")

    fp = p.get("footprint")
    if not (
        isinstance(fp, list)
        and len(fp) >= 3
        and all(isinstance(pt, list) and len(pt) == 2 for pt in fp)
    ):
        problems.append("footprint: need >= 3 [x, y] points")
        return problems
    if _polygon_area(fp) <= 0:
        problems.append("footprint: points must be counter-clockwise with positive area")
    n = len(fp)
    for i in range(n):
        for j in range(i + 1, n):
            if abs(i - j) in (1, n - 1):
                continue
            if _segments_intersect(fp[i], fp[(i + 1) % n], fp[j], fp[(j + 1) % n]):
                problems.append("footprint: polygon self-intersects")
    w = p["wheels"]
    outer = track / 2.0 + w["width_m"] / 2.0
    for sx in (w["x_offset_m"] - r, w["x_offset_m"] + r):
        for sy in (outer, -outer):
            if not _point_in_polygon(sx, sy, fp):
                problems.append("footprint: drive wheels must lie inside the footprint")
                return problems
    if not _point_in_polygon(0.0, 0.0, fp):
        problems.append("footprint: base_link origin must lie inside the footprint")
    return problems


def load_params(path: Path) -> dict:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ParamError([f"{path}: expected a mapping"])
    problems = validate_params(data)
    if problems:
        raise ParamError(problems)
    return data


def derived(p: dict) -> dict:
    """Quantities computed from the canonical parameters (used by generators and docs)."""
    w, d = p["wheels"], p["drive"]
    counts = int(d["encoder_counts_per_motor_rev"] * d["gear_ratio"])
    fp = p["footprint"]
    return {
        "encoder_counts_per_wheel_rev": counts,
        "wheel_rad_per_count": 2.0 * math.pi / counts,
        "wheel_m_per_count": 2.0 * math.pi * w["radius_m"] / counts,
        "max_linear_from_wheel_limit_m_s": p["limits"]["max_wheel_velocity_rad_s"] * w["radius_m"],
        "footprint_circumscribed_radius_m": max(math.hypot(x, y) for x, y in fp),
        "total_mass_kg": (
            p["base"]["mass_kg"]
            + 2 * w["mass_kg"]
            + p["caster"]["mass_kg"]
            + p["lidar"]["mass_kg"]
            + p["imu"]["mass_kg"]
        ),
        "firmware_period_us": int(round(1e6 / p["timing"]["firmware_control_rate_hz"])),
        "host_period_ms": 1000.0 / p["timing"]["host_control_rate_hz"],
    }


# --------------------------------------------------------------------------------------------
# URDF
# --------------------------------------------------------------------------------------------
@dataclass
class Link:
    name: str
    mass: float | None
    inertia: dict[str, float] = field(default_factory=dict)


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]
    axis: tuple[float, float, float] | None
    velocity_limit: float | None


def expand_urdf(root: Path, params_file: Path | None = None) -> str:
    """Run xacro (Python API) on the model; off-ROS the params file is passed explicitly."""
    import xacro  # optional dependency (dev extra)

    params = (params_file or root / PARAMS_REL).resolve()
    # Forward slashes: xacro evaluates the path inside a Python string literal, where Windows
    # backslashes would be parsed as escape sequences.
    doc = xacro.process_file(str(root / XACRO_REL), mappings={"params_file": params.as_posix()})
    return doc.toprettyxml(indent="  ")


def _vec(text: str | None, default=(0.0, 0.0, 0.0)) -> tuple[float, float, float]:
    if not text:
        return default
    parts = [float(x) for x in text.split()]
    if len(parts) != 3:
        raise ValueError(f"expected 3 components, got {text!r}")
    return (parts[0], parts[1], parts[2])


def parse_urdf(xml: str) -> tuple[dict[str, Link], dict[str, Joint]]:
    tree = ET.fromstring(xml)
    links: dict[str, Link] = {}
    joints: dict[str, Joint] = {}
    for el in tree.findall("link"):
        name = el.get("name")
        if name in links:
            raise ValueError(f"duplicate link {name}")
        inertial = el.find("inertial")
        if inertial is None:
            links[name] = Link(name, None)
            continue
        mass = float(inertial.find("mass").get("value"))
        inertia_el = inertial.find("inertia")
        inertia = {k: float(inertia_el.get(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        links[name] = Link(name, mass, inertia)
    for el in tree.findall("joint"):
        name = el.get("name")
        if name in joints:
            raise ValueError(f"duplicate joint {name}")
        origin = el.find("origin")
        axis = el.find("axis")
        limit = el.find("limit")
        joints[name] = Joint(
            name=name,
            type=el.get("type"),
            parent=el.find("parent").get("link"),
            child=el.find("child").get("link"),
            xyz=_vec(origin.get("xyz") if origin is not None else None),
            rpy=_vec(origin.get("rpy") if origin is not None else None),
            axis=_vec(axis.get("xyz")) if axis is not None else None,
            velocity_limit=float(limit.get("velocity")) if limit is not None else None,
        )
    return links, joints


def _inertia_problems(link: Link) -> list[str]:
    i = link.inertia
    m = [
        [i["ixx"], i["ixy"], i["ixz"]],
        [i["ixy"], i["iyy"], i["iyz"]],
        [i["ixz"], i["iyz"], i["izz"]],
    ]
    # Sylvester's criterion for positive definiteness.
    d1 = m[0][0]
    d2 = m[0][0] * m[1][1] - m[0][1] * m[1][0]
    d3 = (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )
    out = []
    if not (d1 > 0 and d2 > 0 and d3 > 0):
        out.append(f"{link.name}: inertia tensor not positive definite")
    a, b, c = i["ixx"], i["iyy"], i["izz"]
    if a + b < c - _TOL or a + c < b - _TOL or b + c < a - _TOL:
        out.append(f"{link.name}: principal moments violate the triangle inequality")
    return out


def validate_urdf(links: dict[str, Link], joints: dict[str, Joint], p: dict) -> list[str]:
    problems: list[str] = []
    for frame in REQUIRED_FRAMES:
        if frame not in links:
            problems.append(f"missing frame {frame}")
    parents: dict[str, str] = {}
    for j in joints.values():
        if j.child in parents:
            problems.append(f"link {j.child} has more than one parent")
        parents[j.child] = j.parent
        for end in (j.parent, j.child):
            if end not in links:
                problems.append(f"joint {j.name} references unknown link {end}")
        if j.axis is not None and abs(math.hypot(*j.axis) - 1.0) > 1e-6:
            problems.append(f"joint {j.name}: axis must be a unit vector")
    roots = [name for name in links if name not in parents]
    if roots != ["base_link"]:
        problems.append(f"expected single root base_link, found {roots}")
    for name in links:  # cycle / reachability check
        seen, cur = set(), name
        while cur in parents:
            if cur in seen:
                problems.append(f"kinematic loop through {name}")
                break
            seen.add(cur)
            cur = parents[cur]
    for link in links.values():
        if link.name == "base_link":
            continue
        if link.mass is None or link.mass <= 0:
            problems.append(f"{link.name}: needs positive mass")
            continue
        problems += _inertia_problems(link)

    w, lim = p["wheels"], p["limits"]
    for side, sign in (("left", 1.0), ("right", -1.0)):
        j = joints.get(f"{side}_wheel_joint")
        if j is None:
            problems.append(f"missing {side}_wheel_joint")
            continue
        if j.type != "continuous":
            problems.append(f"{j.name}: must be continuous")
        if j.axis != (0.0, 1.0, 0.0):
            problems.append(f"{j.name}: axis must be +y so positive velocity drives forward")
        expected = (w["x_offset_m"], sign * w["track_width_m"] / 2.0, w["radius_m"])
        if any(abs(a - b) > 1e-9 for a, b in zip(j.xyz, expected, strict=True)):
            problems.append(f"{j.name}: origin {j.xyz} != parameters {expected}")
        if (
            j.velocity_limit is None
            or abs(j.velocity_limit - lim["max_wheel_velocity_rad_s"]) > 1e-9
        ):
            problems.append(f"{j.name}: velocity limit must equal limits.max_wheel_velocity_rad_s")
    laser = joints.get("laser_joint")
    if laser is not None and any(
        abs(a - b) > 1e-9 for a, b in zip(laser.xyz, p["lidar"]["xyz_m"], strict=True)
    ):
        problems.append("laser_joint origin does not match lidar.xyz_m")
    total = sum(link.mass or 0.0 for link in links.values())
    if abs(total - derived(p)["total_mass_kg"]) > 1e-9:
        problems.append(f"URDF total mass {total} != parameter total {derived(p)['total_mass_kg']}")
    return problems


def tf_tree_lines(links: dict[str, Link], joints: dict[str, Joint]) -> list[str]:
    children: dict[str, list[Joint]] = {}
    for j in joints.values():
        children.setdefault(j.parent, []).append(j)
    lines = ["base_link"]

    def walk(parent: str, prefix: str) -> None:
        kids = sorted(children.get(parent, []), key=lambda j: j.child)
        for idx, j in enumerate(kids):
            last = idx == len(kids) - 1
            xyz = ", ".join(f"{v:+.3f}" for v in j.xyz)
            lines.append(
                f"{prefix}{'`-- ' if last else '|-- '}{j.child}  "
                f"[{j.type} {j.name}, xyz=({xyz})]"
            )
            walk(j.child, prefix + ("    " if last else "|   "))

    walk("base_link", "")
    return lines
