"""Environment merging for the build helper: no duplicate case-variant keys on Windows, and the
cached MSVC environment never includes the caller's unrelated variables."""

from __future__ import annotations

import os

import pytest

from robosystemops import build


@pytest.mark.skipif(os.name != "nt", reason="case-insensitive environment is Windows-specific")
def test_merge_env_collapses_case_variants():
    merged = build.merge_env({"PATH": "a", "Other": "x"}, {"Path": "b"})
    assert [k for k in merged if k.upper() == "PATH"] == ["PATH"]
    assert merged["PATH"] == "b"
    assert merged["OTHER"] == "x"


def test_prepend_path():
    env = {"PATH": "base"}
    build.prepend_path(env, "first")
    assert env["PATH"].split(os.pathsep) == ["first", "base"]


@pytest.mark.skipif(os.name != "nt", reason="vcvars cache exists on Windows only")
def test_msvc_cache_excludes_unrelated_variables(monkeypatch, tmp_path):
    monkeypatch.setenv("RSO_FAKE_SECRET_TOKEN", "do-not-persist")
    root = tmp_path / "repo"
    (root / ".cache").mkdir(parents=True)
    env = build.msvc_env(root)
    if env is None:
        pytest.skip("MSVC not installed")
    assert "RSO_FAKE_SECRET_TOKEN" not in {k.upper() for k in env}
    assert "do-not-persist" not in (root / ".cache" / "msvc_env.json").read_text()
