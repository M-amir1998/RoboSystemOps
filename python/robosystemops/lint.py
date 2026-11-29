"""`robosystemops lint`: Ruff (Python), clang-format (C/C++), optionally clang-tidy.

clang-format/clang-tidy are found on PATH or, on Windows, in the LLVM bundled with Visual Studio
Build Tools (via the same environment `robosystemops build` uses). A missing tool is reported as
MISSING and fails the run: a skipped check must never look like a passed one.
"""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

from robosystemops.paths import repo_root

CXX_SUFFIXES = ("*.c", "*.h", "*.cpp", "*.hpp")
TIDY_SOURCES = ("firmware/core/src", "firmware/hal/fake/src", "protocol/src", "host/src", "sim/src")


def _env(root: Path) -> dict[str, str]:
    from robosystemops.build import build_env

    try:
        return build_env(root)
    except RuntimeError:
        import os

        return dict(os.environ)


def _tracked(root: Path, patterns: tuple[str, ...]) -> list[str]:
    out = subprocess.run(
        [
            "git",
            "-C",
            str(root),
            "ls-files",
            "--cached",
            "--others",
            "--exclude-standard",
            "--",
            *patterns,
        ],
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    return [line for line in out.splitlines() if line and not line.startswith("ros_ws/")]


def _tool(name: str, env: dict[str, str]) -> str | None:
    return shutil.which(name, path=env.get("PATH"))


def run_ruff(root: Path, env: dict[str, str]) -> tuple[str, str]:
    ruff = _tool("ruff", env)
    if ruff is None:
        return "MISSING", "ruff not found"
    a = subprocess.run(
        [ruff, "check", "python", "ros_ws"], cwd=root, capture_output=True, text=True
    )
    b = subprocess.run(
        [ruff, "format", "--check", "python", "ros_ws"], cwd=root, capture_output=True, text=True
    )
    ok = a.returncode == 0 and b.returncode == 0
    lines = (a.stdout + b.stdout).strip().splitlines()
    return ("OK" if ok else "FAIL"), (lines[-1] if lines else "")


def run_clang_format(root: Path, env: dict[str, str]) -> tuple[str, str]:
    cf = _tool("clang-format", env)
    if cf is None:
        return "MISSING", "clang-format not found"
    files = _tracked(root, CXX_SUFFIXES)
    bad = []
    for f in files:
        proc = subprocess.run(
            [cf, "--dry-run", "--Werror", f], cwd=root, capture_output=True, text=True
        )
        if proc.returncode != 0:
            bad.append(f)
    detail = f"{len(files)} files" + (f"; needs formatting: {', '.join(bad)}" if bad else "")
    return ("FAIL" if bad else "OK"), detail


def run_clang_tidy(root: Path, env: dict[str, str], build_dir: Path) -> tuple[str, str]:
    ct = _tool("clang-tidy", env)
    if ct is None:
        return "MISSING", "clang-tidy not found"
    if not (build_dir / "compile_commands.json").is_file():
        return "MISSING", f"{build_dir.name}/compile_commands.json missing (build host-clang first)"
    sources = [
        f
        for f in _tracked(root, ("*.c", "*.cpp"))
        if any(f.startswith(d + "/") for d in TIDY_SOURCES)
    ]
    proc = subprocess.run(
        [ct, "-p", str(build_dir), "--quiet", *sources],
        cwd=root,
        capture_output=True,
        text=True,
        env=env,
    )
    findings = [
        line
        for line in (proc.stdout + proc.stderr).splitlines()
        if ": error:" in line or ": warning:" in line
    ]
    detail = f"{len(sources)} sources, {len(findings)} findings"
    for line in findings[:20]:
        detail += "\n    " + line.strip()
    return ("OK" if proc.returncode == 0 and not findings else "FAIL"), detail


def main(tidy: bool = False) -> int:
    root = repo_root()
    env = _env(root)
    results = {"ruff": run_ruff(root, env), "clang-format": run_clang_format(root, env)}
    if tidy:
        results["clang-tidy"] = run_clang_tidy(root, env, root / "build" / "host-clang")
    for name, (status, detail) in results.items():
        print(f"{status:<8} {name:<13} {detail}")
    return 0 if all(s == "OK" for s, _ in results.values()) else 1
