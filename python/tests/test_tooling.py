"""Tests for the environment doctor, budget loader and storage guard."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
import yaml

from robosystemops import cli, doctor, storage
from robosystemops.budgets import BudgetConfigError, load_budgets
from robosystemops.paths import is_within, repo_root

REPO = Path(__file__).resolve().parents[2]


def _fake_repo(tmp_path: Path, budgets: dict | None = None) -> Path:
    root = tmp_path / "repo"
    (root / "configs").mkdir(parents=True)
    data = budgets or yaml.safe_load((REPO / "configs" / "resource_budgets.yaml").read_text())
    (root / "configs" / "resource_budgets.yaml").write_text(yaml.safe_dump(data))
    return root


def test_repo_budgets_are_valid():
    b = load_budgets(REPO)
    assert b.max_parallel_jobs == 2
    assert b.hard_stop_free_gb <= b.min_free_reserve_gb
    assert (
        ".venv" not in b.cleanable and ".cache" not in b.cleanable
    ), "dependency caches must never be removed by default cleanup"


@pytest.mark.parametrize("bad_path", ["../outside", "/abs/path", "build/../../x"])
def test_budget_loader_rejects_paths_outside_repo(tmp_path, bad_path):
    data = yaml.safe_load((REPO / "configs" / "resource_budgets.yaml").read_text())
    data["cleanable"] = [bad_path]
    root = _fake_repo(tmp_path, data)
    with pytest.raises(BudgetConfigError):
        load_budgets(root)


def test_budget_loader_rejects_hard_stop_above_reserve(tmp_path):
    data = yaml.safe_load((REPO / "configs" / "resource_budgets.yaml").read_text())
    data["disk"]["hard_stop_free_gb"] = data["disk"]["min_free_reserve_gb"] + 1
    with pytest.raises(BudgetConfigError):
        load_budgets(_fake_repo(tmp_path, data))


def test_clean_dry_run_deletes_nothing(tmp_path, monkeypatch, capsys):
    root = _fake_repo(tmp_path)
    (root / "runs" / "r1").mkdir(parents=True)
    (root / "runs" / "r1" / "trace.jsonl").write_text("x" * 1000)
    (root / "src_keep.txt").write_text("keep")
    monkeypatch.setenv("ROBOSYSTEMOPS_ROOT", str(root))
    assert storage.clean_main(yes=False) == 0
    assert (root / "runs" / "r1" / "trace.jsonl").exists()
    assert "Would remove: runs" in capsys.readouterr().out


def test_clean_yes_removes_only_cleanable_paths(tmp_path, monkeypatch):
    root = _fake_repo(tmp_path)
    for rel in ("runs/a", "renders/b", "notes"):
        (root / rel).mkdir(parents=True)
        (root / rel / "f.txt").write_text("data")
    (root / ".venv").mkdir()
    monkeypatch.setenv("ROBOSYSTEMOPS_ROOT", str(root))
    assert storage.clean_main(yes=True) == 0
    assert not (root / "runs").exists() and not (root / "renders").exists()
    assert (root / "notes" / "f.txt").exists(), "unlisted paths must survive"
    assert (root / ".venv").exists(), "dependency cache must survive"


def test_clean_never_follows_symlinks(tmp_path, monkeypatch):
    root = _fake_repo(tmp_path)
    outside = tmp_path / "outside"
    outside.mkdir()
    (outside / "precious.txt").write_text("do not delete")
    try:
        (root / "runs").symlink_to(outside, target_is_directory=True)
    except OSError:
        pytest.skip("symlink creation not permitted on this host (Windows without privilege)")
    monkeypatch.setenv("ROBOSYSTEMOPS_ROOT", str(root))
    storage.clean_main(yes=True)
    assert (outside / "precious.txt").exists()


def test_is_within():
    assert is_within(REPO / "build", REPO)
    assert not is_within(REPO, REPO)
    assert not is_within(REPO.parent, REPO)


def test_repo_root_env_override_must_be_valid(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOSYSTEMOPS_ROOT", str(tmp_path))
    assert cli.main(["storage", "status"]) == cli.EXIT_ENV_ERROR


def test_doctor_json_reports_disk_and_never_emails(monkeypatch, capsys):
    monkeypatch.delenv("ROBOSYSTEMOPS_ROOT", raising=False)
    monkeypatch.chdir(REPO)
    rc = doctor.main(as_json=True)
    report = json.loads(capsys.readouterr().out)
    names = {c["name"] for c in report["checks"]}
    assert {"disk_reserve", "disk_hard_stop", "python", "cmake"} <= names
    assert rc in (0, 1)
    assert "@" not in json.dumps(report), "doctor must not print e-mail addresses"


def test_doctor_strict_fails_when_any_check_fails(monkeypatch):
    fake = [doctor.Check("disk_reserve", doctor.FAIL, "low", required=False)]
    monkeypatch.setattr(doctor, "run_checks", lambda root: (fake, None))
    monkeypatch.chdir(REPO)
    assert doctor.main(strict=False) == 0
    assert doctor.main(strict=True) == 1


def test_disk_headroom_guard(monkeypatch, tmp_path):
    root = _fake_repo(tmp_path)
    monkeypatch.setattr(storage.sysinfo, "disk_free_gb", lambda p: (100.0, 1.0))
    with pytest.raises(RuntimeError, match="hard stop"):
        storage.ensure_disk_headroom(root)


def test_cli_help_lists_commands(capsys):
    with pytest.raises(SystemExit) as exc:
        cli.main(["--help"])
    assert exc.value.code == 0
    out = capsys.readouterr().out
    assert "doctor" in out and "storage" in out


def test_repo_root_found_from_subdirectory(monkeypatch):
    monkeypatch.delenv("ROBOSYSTEMOPS_ROOT", raising=False)
    assert repo_root(REPO / "python" / "tests") == REPO
