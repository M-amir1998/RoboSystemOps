"""Generated artifacts must match the single-source robot parameters."""

from __future__ import annotations

import re
from pathlib import Path

from robosystemops import codegen
from robosystemops import robot_model as rm

REPO = Path(__file__).resolve().parents[2]


def test_generated_files_are_up_to_date():
    params = rm.load_params(REPO / rm.PARAMS_REL)
    for rel, content in codegen.all_generated(params).items():
        assert (REPO / rel).read_text(
            encoding="utf-8"
        ) == content, f"{rel} is stale: run `robosystemops gen`"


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
