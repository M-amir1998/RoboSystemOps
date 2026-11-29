"""Generated artifacts must match the single-source robot parameters."""

from __future__ import annotations

import json
import re
from pathlib import Path

from robosystemops import codegen
from robosystemops import robot_model as rm

REPO = Path(__file__).resolve().parents[2]


def test_generated_files_are_up_to_date():
    params = rm.load_params(REPO / rm.PARAMS_REL)
    for rel, content in codegen.all_generated(params, REPO).items():
        path = REPO / rel
        current = path.read_bytes() if isinstance(content, bytes) else path.read_text("utf-8")
        assert current == content, f"{rel} is stale: run `robosystemops gen`"


def test_map_matches_world_geometry():
    from robosystemops import mapgen

    world = json.loads((REPO / "scenarios" / "worlds" / "warehouse.json").read_text("utf-8"))
    w, h, pix, (ox, oy) = mapgen.rasterize(world)

    def at(x, y):
        col = int((x - ox) / mapgen.RESOLUTION_M)
        row = h - 1 - int((y - oy) / mapgen.RESOLUTION_M)
        return pix[row * w + col]

    for st in world["stations"]:
        if st["name"] != "cage":
            assert at(st["x"], st["y"]) == mapgen.FREE, st["name"]
    assert at(6.0, 3.0) == mapgen.OCCUPIED  # shelf row 1 (west)
    assert at(10.0, -0.1) == mapgen.OCCUPIED  # south wall, below `bounds`
    assert at(-0.45, -0.45) == mapgen.UNKNOWN


def test_firmware_header_values_match_params():
    params = rm.load_params(REPO / rm.PARAMS_REL)
    text = codegen.firmware_params_header(params)
    defines = dict(re.findall(r"#define (RSO_P_\w+) (.+)", text))
    assert defines["RSO_P_COUNTS_PER_WHEEL_REV"] == "3200u"
    assert (
        float(defines["RSO_P_MAX_WHEEL_RAD_S"].rstrip("f"))
        == (params["limits"]["max_wheel_velocity_rad_s"])
    )
    assert defines["RSO_P_CONTROL_PERIOD_US"] == "5000u"
    assert defines["RSO_P_COMMAND_TIMEOUT_MS"] == (
        f"{params['timing']['firmware_command_timeout_ms']}u"
    )


def test_float_literal_formatting():
    assert codegen._f(12) == "12.0f"
    assert codegen._f(0.075) == "0.075f"
    assert codegen._f(1e-7).endswith("f")
