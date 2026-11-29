"""The hand-written Nav2/EKF configuration must agree with the single-source robot parameters."""

from __future__ import annotations

import json
import math
from pathlib import Path

import yaml

from robosystemops import robot_model as rm

REPO = Path(__file__).resolve().parents[2]
CFG = REPO / "ros_ws" / "src" / "rs_bringup" / "config"


def _load(name: str) -> dict:
    return yaml.safe_load((CFG / name).read_text(encoding="utf-8"))


def _polygon(text: str) -> list[list[float]]:
    return json.loads(text)


def _same_polygon(a, b) -> bool:
    key = lambda pts: sorted((round(x, 4), round(y, 4)) for x, y in pts)  # noqa: E731
    return key(a) == key(b)


def test_footprints_match_robot_yaml():
    p = rm.load_params(REPO / rm.PARAMS_REL)
    nav = _load("nav2.yaml")
    for cm in ("local_costmap", "global_costmap"):
        fp = _polygon(nav[cm][cm]["ros__parameters"]["footprint"])
        assert _same_polygon(fp, p["footprint"]), cm


def test_velocities_within_limits():
    lim = rm.load_params(REPO / rm.PARAMS_REL)["limits"]
    nav = _load("nav2.yaml")
    fp = nav["controller_server"]["ros__parameters"]["FollowPath"]
    assert fp["desired_linear_vel"] <= lim["max_linear_velocity_m_s"]
    assert fp["rotate_to_heading_angular_vel"] <= lim["max_angular_velocity_rad_s"]
    assert fp["max_angular_accel"] <= lim["max_angular_accel_rad_s2"]
    beh = nav["behavior_server"]["ros__parameters"]
    assert beh["max_rotational_vel"] <= lim["max_angular_velocity_rad_s"]


def test_stamped_velocity_output():
    nav = _load("nav2.yaml")
    for server in ("controller_server", "behavior_server"):
        assert nav[server]["ros__parameters"]["enable_stamped_cmd_vel"] is True, server


def test_amcl_initial_pose_is_scenario_dock():
    world = json.loads((REPO / "scenarios" / "worlds" / "warehouse.json").read_text("utf-8"))
    dock = next(s for s in world["stations"] if s["name"] == "dock")
    ip = _load("nav2.yaml")["amcl"]["ros__parameters"]["initial_pose"]
    assert math.isclose(ip["x"], dock["x"]) and math.isclose(ip["y"], dock["y"])
    assert math.isclose(ip["yaw"], dock["yaw"])


def test_ekf_owns_odom_tf_and_fuses_only_velocities():
    ekf = _load("ekf.yaml")["ekf_filter_node"]["ros__parameters"]
    assert ekf["publish_tf"] is True and ekf["world_frame"] == "odom"
    for key in ("odom0_config", "imu0_config"):
        assert not any(ekf[key][:6]), f"{key} fuses an absolute pose"
    ctrl = _load("controllers.yaml")["diff_drive_controller"]["ros__parameters"]
    assert ctrl["enable_odom_tf"] is False  # one TF owner per edge
