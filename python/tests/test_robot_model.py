"""Robot description tests: single-source parameters, xacro expansion, physical plausibility,
frame conventions (REP-103/105) and detection of deliberately broken configurations."""

from __future__ import annotations

import copy
import math
from pathlib import Path

import pytest
import yaml

from robosystemops import robot_model as rm

REPO = Path(__file__).resolve().parents[2]
PARAMS = REPO / rm.PARAMS_REL

xacro = pytest.importorskip("xacro", reason="xacro (dev extra) required for URDF expansion")


@pytest.fixture(scope="module")
def params() -> dict:
    return rm.load_params(PARAMS)


@pytest.fixture(scope="module")
def urdf(params) -> tuple[dict, dict]:
    return rm.parse_urdf(rm.expand_urdf(REPO))


def test_canonical_params_are_valid(params):
    assert rm.validate_params(params) == []


def test_expanded_urdf_is_valid(urdf, params):
    links, joints = urdf
    assert rm.validate_urdf(links, joints, params) == []
    assert set(rm.REQUIRED_FRAMES) <= set(links)


def test_chassis_inertia_matches_independent_formula(urdf, params):
    links, _ = urdf
    b = params["base"]
    m, x, y, z = b["mass_kg"], b["length_m"], b["width_m"], b["height_m"]
    i = links["chassis_link"].inertia
    assert i["ixx"] == pytest.approx(m * (y**2 + z**2) / 12)
    assert i["iyy"] == pytest.approx(m * (x**2 + z**2) / 12)
    assert i["izz"] == pytest.approx(m * (x**2 + y**2) / 12)


def test_wheel_inertia_symmetry_axis_is_y(urdf, params):
    links, _ = urdf
    w = params["wheels"]
    i = links["left_wheel_link"].inertia
    assert i["iyy"] == pytest.approx(w["mass_kg"] * w["radius_m"] ** 2 / 2)
    assert i["ixx"] == pytest.approx(i["izz"])


def test_positive_wheel_rotation_moves_robot_forward(urdf, params):
    """Contact point velocity = omega_axis x r_contact; the ground reaction pushes the robot the
    opposite way. With axis +y and contact below the axle, the robot must move +x (REP-103)."""
    _, joints = urdf
    r = params["wheels"]["radius_m"]
    for side in ("left", "right"):
        ax = joints[f"{side}_wheel_joint"].axis
        contact = (0.0, 0.0, -r)
        v_contact_x = ax[1] * contact[2] - ax[2] * contact[1]
        assert -v_contact_x > 0, f"{side} wheel would drive backward"


def test_wheel_separation_and_height_follow_params(urdf, params):
    _, joints = urdf
    left, right = joints["left_wheel_joint"], joints["right_wheel_joint"]
    assert left.xyz[1] - right.xyz[1] == pytest.approx(params["wheels"]["track_width_m"])
    assert left.xyz[2] == pytest.approx(params["wheels"]["radius_m"]), "wheel touches ground"
    assert left.xyz[1] > 0 > right.xyz[1], "left wheel must be on +y (REP-103)"


def test_tf_tree_rooted_at_base_link(urdf):
    lines = rm.tf_tree_lines(*urdf)
    assert lines[0] == "base_link"
    assert sum(1 for line in lines if "_link" in line) == len(rm.REQUIRED_FRAMES)


def test_changed_params_file_changes_urdf_and_is_detected(tmp_path, params):
    mutated = copy.deepcopy(params)
    mutated["wheels"]["track_width_m"] = 0.30
    alt = tmp_path / "robot.yaml"
    alt.write_text(yaml.safe_dump(mutated))
    links, joints = rm.parse_urdf(rm.expand_urdf(REPO, alt))
    assert joints["left_wheel_joint"].xyz[1] == pytest.approx(0.15), "xacro must read the file"
    problems = rm.validate_urdf(links, joints, params)
    assert any("left_wheel_joint" in s for s in problems)


@pytest.mark.parametrize(
    ("path", "value", "fragment"),
    [
        (("base", "mass_kg"), -1.0, "base.mass_kg"),
        (("wheels", "radius_m"), 0.0, "wheels.radius_m"),
        (("wheels", "track_width_m"), float("nan"), "track_width_m"),
        (("limits", "max_wheel_velocity_rad_s"), 50.0, "headroom"),
        (("limits", "max_linear_velocity_m_s"), 2.0, "exceeds max_wheel_velocity"),
        (("timing", "command_ttl_ms"), 10, "2 host control periods"),
        (("timing", "firmware_command_timeout_ms"), 100, "exceed command_ttl_ms"),
        (("drive", "deadband_duty"), 0.99, "deadband_duty"),
        (("wheels", "track_width_m"), 0.80, "inside the footprint"),
    ],
)
def test_invalid_params_are_rejected(params, path, value, fragment):
    bad = copy.deepcopy(params)
    bad[path[0]][path[1]] = value
    problems = rm.validate_params(bad)
    assert any(fragment in s for s in problems), problems


def test_clockwise_footprint_rejected(params):
    bad = copy.deepcopy(params)
    bad["footprint"] = list(reversed(bad["footprint"]))
    assert any("counter-clockwise" in s for s in rm.validate_params(bad))


def test_self_intersecting_footprint_rejected(params):
    bad = copy.deepcopy(params)
    fp = bad["footprint"]
    bad["footprint"] = [fp[0], fp[2], fp[1], fp[3]]
    assert any("self-intersects" in s or "counter-clockwise" in s for s in rm.validate_params(bad))


def test_negative_inertia_detected(urdf, params):
    links, joints = copy.deepcopy(urdf)
    links["chassis_link"].inertia["izz"] = -1.0
    assert any("positive definite" in s for s in rm.validate_urdf(links, joints, params))


def test_duplicate_parent_detected(urdf, params):
    links, joints = copy.deepcopy(urdf)
    extra = copy.deepcopy(joints["imu_joint"])
    extra.name = "imu_joint_dup"
    extra.parent = "chassis_link"
    joints[extra.name] = extra
    assert any("more than one parent" in s for s in rm.validate_urdf(links, joints, params))


def test_derived_quantities(params):
    d = rm.derived(params)
    assert d["encoder_counts_per_wheel_rev"] == 3200
    assert d["wheel_rad_per_count"] == pytest.approx(2 * math.pi / 3200)
    assert d["firmware_period_us"] == 5000
    assert d["max_linear_from_wheel_limit_m_s"] >= params["limits"]["max_linear_velocity_m_s"]
