"""Tests for the publication hygiene gate (personal paths, e-mails, generated files)."""

from __future__ import annotations

import pytest

from robosystemops import repocheck


@pytest.mark.parametrize(
    "line",
    [
        "see C:\\Users\\alice\\project\\x.txt",
        "path c:/users/bob/build",
        "/home/carol/ros_ws/src",
        "/Users/dave/Library",
    ],
)
def test_personal_paths_are_flagged(line):
    findings = repocheck.scan_content("docs/a.md", line.encode())
    assert [f.check for f in findings] == ["personal_path"]


@pytest.mark.parametrize(
    "line",
    [
        "C:\\Users\\<user>\\repo",
        "/home/<user>/ros_ws",
        "/home/runner/work",
        "C:\\Users\\Public\\x",
        "%USERPROFILE%\\.wslconfig",
    ],
)
def test_placeholder_paths_are_allowed(line):
    assert repocheck.scan_content("docs/a.md", line.encode()) == []


def test_emails_flagged_except_examples():
    bad = repocheck.scan_content("README.md", b"contact me at someone@company.io")
    assert [f.check for f in bad] == ["email"]
    ok = repocheck.scan_content("README.md", b"user@example.com 123+x@users.noreply.github.com")
    assert ok == []
    bridge = b"/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan"
    assert repocheck.scan_content("cfg.yaml", bridge) == [], "ros_gz bridge syntax is not e-mail"


def test_mojibake_is_flagged_but_real_unicode_is_not():
    original = "reserve ≥ 30 GB (spec §33) — café"
    mangled = original.encode("utf-8").decode("cp1252", errors="replace")
    assert [f.check for f in repocheck.scan_content("a.md", mangled.encode())] == ["mojibake"]
    assert repocheck.scan_content("a.md", original.encode()) == []


def test_utf8_bom_is_flagged():
    findings = repocheck.scan_content("docs/x.json", b"\xef\xbb\xbf{}")
    assert [f.check for f in findings] == ["utf8_bom"]


def test_binary_files_are_not_content_scanned():
    assert repocheck.scan_content("docs/assets/x.gif", b"C:\\Users\\alice") == []


@pytest.mark.parametrize(
    ("rel", "size", "check"),
    [
        ("build/host/x.txt", 10, "generated_path"),
        ("ros_ws/install/setup.bash", 10, "generated_path"),
        ("firmware/esp32/app.bin", 10, "forbidden_type"),
        ("keys/robot.pem", 10, "forbidden_type"),
        ("docs/assets/hero.gif", 6 * 1024 * 1024, "large_file"),
    ],
)
def test_path_rules(rel, size, check):
    assert check in [f.check for f in repocheck.scan_path(rel, size)]


def test_normal_source_passes_path_rules():
    assert repocheck.scan_path("firmware/core/src/pid.c", 4096) == []
