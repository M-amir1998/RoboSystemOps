"""SIL gate: every scenario in scenarios/ must pass its expectations, and repeated runs of the same
scenario and seed must be bit-identical (determinism). Requires the compiled runner
(`robosystemops build --preset host-release`); skipped with an explicit reason otherwise."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from robosystemops import scenarios

REPO = Path(__file__).resolve().parents[2]
BINARY = scenarios.sil_binary(REPO, "host-release")
pytestmark = [
    pytest.mark.sil,
    pytest.mark.skipif(not BINARY.is_file(), reason=f"{BINARY.name} not built (host-release)"),
]
NAMES = sorted(scenarios.list_scenarios(REPO))


@pytest.mark.parametrize("name", NAMES)
def test_scenario_expectations(name, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOSYSTEMOPS_ROOT", str(REPO))
    res = scenarios.run_scenario(REPO, name, tmp_path)
    failed = [f"{c.name}: measured={c.measured} ({c.detail})" for c in res.checks if not c.passed]
    assert res.passed, "\n".join(failed)
    assert res.checks, "a scenario must check something"


def test_runs_are_deterministic(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOSYSTEMOPS_ROOT", str(REPO))
    a = scenarios.run_scenario(REPO, "lossy_link", tmp_path / "a")
    b = scenarios.run_scenario(REPO, "lossy_link", tmp_path / "b")
    assert a.passed and b.passed
    ta = (Path(a.run_dir) / "trace.csv").read_bytes()
    tb = (Path(b.run_dir) / "trace.csv").read_bytes()
    assert ta == tb, "same scenario + seed must give a bit-identical trace"


def test_different_seed_changes_noisy_run(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOSYSTEMOPS_ROOT", str(REPO))
    a = scenarios.run_scenario(REPO, "lossy_link", tmp_path / "a")
    b = scenarios.run_scenario(REPO, "lossy_link", tmp_path / "b", seed=7)
    assert (Path(a.run_dir) / "trace.csv").read_bytes() != (
        Path(b.run_dir) / "trace.csv"
    ).read_bytes()


def test_run_outputs_are_bounded(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOSYSTEMOPS_ROOT", str(REPO))
    res = scenarios.run_scenario(REPO, "nominal_mission", tmp_path)
    size = sum(p.stat().st_size for p in Path(res.run_dir).iterdir())
    assert size < 8 * 1024 * 1024, f"{size} bytes for a 220 s run exceeds the per-run budget"
    manifest = json.loads((Path(res.run_dir) / "result.json").read_text())["manifest"]
    for key in ("git_sha", "scenario_sha256", "binary_sha256", "seed", "toolchain", "os"):
        assert manifest.get(key) not in (None, ""), key
