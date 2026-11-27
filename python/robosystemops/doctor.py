"""`robosystemops doctor`: audit the host against the project's resource and toolchain needs.

Checks never install, start, or reconfigure anything. Each check reports one of
OK / WARN / FAIL / MISSING. ``required`` checks gate the portable host build; optional
checks decide which verification ladder rungs are runnable (ROS, Gazebo, ESP-IDF...).
Personal data (e-mail addresses, tokens) is never printed.
"""

from __future__ import annotations

import importlib.util
import json
import os
import platform
import shutil
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

from robosystemops import sysinfo
from robosystemops.budgets import Budgets, load_budgets
from robosystemops.paths import repo_root

OK, WARN, FAIL, MISSING = "OK", "WARN", "FAIL", "MISSING"


@dataclass
class Check:
    name: str
    status: str
    detail: str
    required: bool = False
    gates: str = ""  # which capability this check unlocks


_which = sysinfo.find_tool


def _first_line(text: str) -> str:
    return text.splitlines()[0].strip() if text else ""


def _check_python() -> Check:
    ok = sys.version_info >= (3, 10)
    env = "venv" if sys.prefix != sys.base_prefix else "system"
    return Check(
        "python", OK if ok else FAIL, f"{platform.python_version()} ({env} interpreter)", True
    )


def _check_disk(root: Path, budgets: Budgets) -> list[Check]:
    total, free = sysinfo.disk_free_gb(root)
    reserve = Check(
        "disk_reserve",
        OK if free >= budgets.min_free_reserve_gb else FAIL,
        f"{free:.1f} GB free of {total:.1f} GB; reserve {budgets.min_free_reserve_gb:.0f} GB"
        + (
            ""
            if free >= budgets.min_free_reserve_gb
            else " -> no large dependency provisioning (ROS/Gazebo/container images)"
        ),
        False,
        "dependency provisioning",
    )
    hard = Check(
        "disk_hard_stop",
        OK if free >= budgets.hard_stop_free_gb else FAIL,
        f"{free:.1f} GB free; hard stop {budgets.hard_stop_free_gb:.0f} GB"
        + ("" if free >= budgets.hard_stop_free_gb else " -> generating commands refuse to run"),
        True,
        "any build or generated output",
    )
    return [reserve, hard]


def _check_memory(budgets: Budgets) -> Check:
    total, avail = sysinfo.memory_gb()
    if total is None or avail is None:
        return Check("memory", WARN, "could not determine memory", False)
    status = OK if avail >= budgets.smoke_target_gb else WARN
    detail = (
        f"{avail:.1f} GB available of {total:.1f} GB "
        f"(smoke target {budgets.smoke_target_gb:.0f} GB)"
    )
    return Check("memory", status, detail, False, "simulation scenarios")


def _check_cpu(budgets: Budgets) -> Check:
    n = os.cpu_count() or 0
    return Check(
        "cpu",
        OK if n >= 2 else WARN,
        f"{n} logical CPUs ({platform.processor() or platform.machine()}); "
        f"build jobs capped at {budgets.max_parallel_jobs}",
    )


def _check_git(root: Path) -> list[Check]:
    checks = []
    git = shutil.which("git")
    if not git:
        return [Check("git", MISSING, "git not found", True)]
    rc, ver = sysinfo.run(["git", "--version"])
    checks.append(Check("git", OK if rc == 0 else FAIL, _first_line(ver), True))
    _, name = sysinfo.run(["git", "-C", str(root), "config", "user.name"])
    _, email = sysinfo.run(["git", "-C", str(root), "config", "user.email"])
    has_name, has_email = bool(name.strip()), bool(email.strip())
    checks.append(
        Check(
            "git_identity",
            OK if has_name and has_email else WARN,
            f"user.name={'set (' + name.strip() + ')' if has_name else 'UNSET'}, "
            f"user.email={'set' if has_email else 'UNSET'}",
            False,
            "commits",
        )
    )
    if shutil.which("gh"):
        rc, out = sysinfo.run(["gh", "auth", "status"], timeout=20)
        account = ""
        for line in out.splitlines():
            if "account" in line and "Logged in" in line:
                account = line.split("account", 1)[1].split()[0]
                break
        checks.append(
            Check(
                "github_auth",
                OK if rc == 0 and account else WARN,
                f"gh authenticated as {account}" if account else "gh not authenticated",
                False,
                "publication",
            )
        )
    else:
        checks.append(Check("github_auth", MISSING, "gh CLI not found", False, "publication"))
    return checks


def _check_tool(
    root: Path, name: str, version_args: list[str], required: bool, gates: str
) -> Check:
    exe = _which(root, name)
    if not exe:
        return Check(name, MISSING, "not found (venv, PATH, .cache/tools)", required, gates)
    rc, out = sysinfo.run([exe, *version_args])
    return Check(name, OK if rc == 0 else WARN, _first_line(out) or exe, required, gates)


def _check_cxx_compiler() -> Check:
    gates = "portable firmware/transport build"
    if os.name == "nt":
        vswhere = Path(os.environ.get("PROGRAMFILES(X86)", r"C:\Program Files (x86)")) / (
            r"Microsoft Visual Studio\Installer\vswhere.exe"
        )
        if vswhere.is_file():
            rc, out = sysinfo.run(
                [
                    str(vswhere),
                    "-latest",
                    "-products",
                    "*",
                    "-requires",
                    "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
                    "-property",
                    "installationVersion",
                ]
            )
            if rc == 0 and out.strip():
                return Check("cxx_compiler", OK, f"MSVC (Visual Studio {out.strip()})", True, gates)
        for cc in ("clang++", "g++"):
            if shutil.which(cc):
                return Check("cxx_compiler", OK, cc, True, gates)
        return Check("cxx_compiler", MISSING, "no MSVC/clang/gcc found", True, gates)
    for cc in ("g++", "clang++", "c++"):
        if shutil.which(cc):
            rc, out = sysinfo.run([cc, "--version"])
            return Check("cxx_compiler", OK if rc == 0 else WARN, _first_line(out), True, gates)
    return Check("cxx_compiler", MISSING, "no C++ compiler found", True, gates)


def _check_python_module(module: str, required: bool, gates: str) -> Check:
    spec = importlib.util.find_spec(module)
    return Check(
        f"py:{module}",
        OK if spec else MISSING,
        "importable" if spec else "not importable",
        required,
        gates,
    )


def _check_docker() -> Check:
    if not shutil.which("docker"):
        return Check("docker", MISSING, "docker CLI not found", False, "container ROS profile")
    rc, out = sysinfo.run(["docker", "info", "--format", "{{.ServerVersion}}"], timeout=20)
    if rc == 0 and out and "error" not in out.lower():
        detail = f"engine {_first_line(out)} reachable"
        return Check("docker", OK, detail, False, "container ROS profile")
    return Check(
        "docker",
        WARN,
        "CLI present, engine not reachable (not started by doctor)",
        False,
        "container ROS profile",
    )


def _check_wsl() -> Check | None:
    if os.name != "nt":
        return None
    if not shutil.which("wsl"):
        return Check("wsl", MISSING, "wsl.exe not found", False, "Ubuntu 24.04 ROS host")
    rc, out = sysinfo.run(["wsl", "-l", "-q"], timeout=20)
    distros = [d.strip() for d in out.splitlines() if d.strip()]
    ubuntu = [d for d in distros if d.lower().startswith("ubuntu")]
    if ubuntu:
        return Check("wsl", OK, f"distros: {', '.join(distros)}", False, "Ubuntu 24.04 ROS host")
    return Check(
        "wsl",
        WARN,
        f"no Ubuntu distro (found: {', '.join(distros) or 'none'})",
        False,
        "Ubuntu 24.04 ROS host",
    )


def _check_ros() -> Check:
    distro = os.environ.get("ROS_DISTRO")
    if shutil.which("ros2") and distro:
        return Check(
            "ros2",
            OK if distro == "jazzy" else WARN,
            f"ROS_DISTRO={distro}",
            False,
            "ROS 2 integration",
        )
    if Path("/opt/ros/jazzy/setup.bash").is_file():
        return Check(
            "ros2", WARN, "/opt/ros/jazzy present but not sourced", False, "ROS 2 integration"
        )
    return Check(
        "ros2", MISSING, "ROS 2 Jazzy not available on this host", False, "ROS 2 integration"
    )


def run_checks(root: Path) -> tuple[list[Check], Budgets]:
    budgets = load_budgets(root)
    checks: list[Check] = [
        _check_python(),
        Check("platform", OK, f"{platform.system()} {platform.release()} ({platform.machine()})"),
        _check_cpu(budgets),
        _check_memory(budgets),
        *_check_disk(root, budgets),
        *_check_git(root),
        _check_cxx_compiler(),
        _check_tool(root, "cmake", ["--version"], True, "portable firmware/transport build"),
        _check_tool(root, "ninja", ["--version"], True, "portable firmware/transport build"),
        _check_tool(root, "ruff", ["--version"], False, "python lint"),
        _check_tool(root, "gitleaks", ["version"], False, "secret scan before push"),
        _check_python_module("yaml", True, "configuration"),
        _check_python_module("pytest", False, "python tests"),
        _check_python_module("xacro", False, "URDF expansion"),
        _check_python_module("numpy", False, "reports/rendering"),
        _check_python_module("matplotlib", False, "rendering"),
        _check_python_module("PIL", False, "rendering"),
        _check_docker(),
    ]
    wsl = _check_wsl()
    if wsl:
        checks.append(wsl)
    checks.append(_check_ros())
    checks.append(_check_tool(root, "gz", ["--version"], False, "Gazebo Harmonic profile"))
    checks.append(_check_tool(root, "idf.py", ["--version"], False, "ESP32 cross-compile"))
    return checks, budgets


def main(as_json: bool = False, strict: bool = False) -> int:
    """Exit codes: 0 = required checks pass (and, with ``strict``, nothing FAILs);
    1 = a required check failed, or ``strict`` and any check is FAIL."""
    root = repo_root()
    checks, _ = run_checks(root)
    failed_required = [c for c in checks if c.required and c.status in (FAIL, MISSING)]
    failed_any = [c for c in checks if c.status == FAIL]
    if as_json:
        print(
            json.dumps(
                {
                    "checks": [asdict(c) for c in checks],
                    "required_failures": [c.name for c in failed_required],
                    "budget_or_check_failures": [c.name for c in failed_any],
                },
                indent=2,
            )
        )
    else:
        width = max(len(c.name) for c in checks)
        for c in checks:
            req = "*" if c.required else " "
            print(f"{c.status:<8}{req} {c.name:<{width}}  {c.detail}")
        print("\n* = required for the portable host build (firmware/transport/host SIL).")
        if failed_required:
            print("Required checks failing: " + ", ".join(c.name for c in failed_required))
        if failed_any:
            print("FAIL (budget or check): " + ", ".join(c.name for c in failed_any))
    if failed_required or (strict and failed_any):
        return 1
    return 0
