"""`robosystemops build`: configure, build and test the portable host tree via CMake presets.

On Windows the MSVC developer environment is imported from vcvars64.bat (found with vswhere);
on other hosts the ambient compiler is used. The project venv's cmake/ninja come first on PATH.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

from robosystemops.paths import repo_root
from robosystemops.storage import ensure_disk_headroom

PRESETS = ("host-debug", "host-release", "host-asan", "host-clang", "host-fuzz")


def _vswhere() -> Path | None:
    base = os.environ.get("PROGRAMFILES(X86)", r"C:\Program Files (x86)")
    p = Path(base) / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
    return p if p.is_file() else None


def msvc_env(root: Path) -> dict[str, str] | None:
    """Environment after vcvars64.bat, cached in .cache/msvc_env.json (keyed by vcvars path)."""
    vswhere = _vswhere()
    if vswhere is None:
        return None
    out = subprocess.run(
        [
            str(vswhere),
            "-latest",
            "-products",
            "*",
            "-requires",
            "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
            "-property",
            "installationPath",
        ],
        capture_output=True,
        text=True,
        check=False,
    ).stdout.strip()
    if not out:
        return None
    vcvars = Path(out) / "VC" / "Auxiliary" / "Build" / "vcvars64.bat"
    if not vcvars.is_file():
        return None
    cache = root / ".cache" / "msvc_env.json"
    key = f"{vcvars}|{vcvars.stat().st_mtime_ns}"
    if cache.is_file():
        data = json.loads(cache.read_text(encoding="utf-8"))
        if data.get("key") == key:
            return data["env"]
    proc = subprocess.run(
        f'cmd /s /c ""{vcvars}" >nul && set"',
        capture_output=True,
        text=True,
        shell=True,
        check=False,
    )
    if proc.returncode != 0:
        return None
    # Keep only what vcvars added or changed: never persist the caller's other environment
    # variables (they may hold tokens or credentials).
    env = {}
    current = {k.upper(): v for k, v in os.environ.items()}
    for line in proc.stdout.splitlines():
        name, sep, value = line.partition("=")
        if sep and name and current.get(name.upper()) != value:
            env[name] = value
    cache.parent.mkdir(parents=True, exist_ok=True)
    cache.write_text(json.dumps({"key": key, "env": env}), encoding="utf-8")
    return env


def merge_env(base: dict[str, str], overlay: dict[str, str]) -> dict[str, str]:
    """Overlay environment variables. On Windows names are case-insensitive: vcvars reports
    `Path` while os.environ uses `PATH`; keeping both would make the child's PATH undefined."""
    if os.name != "nt":
        return {**base, **overlay}
    merged = {k.upper(): v for k, v in base.items()}
    merged.update({k.upper(): v for k, v in overlay.items()})
    return merged


def prepend_path(env: dict[str, str], directory: str) -> None:
    env["PATH"] = directory + os.pathsep + env.get("PATH", "")


def build_env(root: Path) -> dict[str, str]:
    env = merge_env(dict(os.environ), {})
    if os.name == "nt":
        msvc = msvc_env(root)
        if msvc is None:
            raise RuntimeError("MSVC (vcvars64.bat) not found; install VS Build Tools with C++")
        env = merge_env(env, msvc)
        # VS Build Tools bundle LLVM (clang, clang-format, clang-tidy); expose it for the
        # host-clang preset and the lint commands, plus its sanitizer/fuzzer runtime DLLs so
        # they take precedence over MSVC's same-named ASan runtime.
        llvm = env.get("LLVMX64")
        if llvm and Path(llvm).is_dir():
            prepend_path(env, llvm)
            for runtime in sorted(Path(llvm).parent.glob("lib/clang/*/lib/windows")):
                prepend_path(env, str(runtime))
    scripts = root / ".venv" / ("Scripts" if os.name == "nt" else "bin")
    if scripts.is_dir():
        prepend_path(env, str(scripts))
    return env


def _run(cmd: list[str], env: dict[str, str], cwd: Path) -> int:
    # Resolve against the *build* PATH: on Windows, CreateProcess searches the parent's PATH.
    exe = shutil.which(cmd[0], path=env.get("PATH"))
    if exe is None:
        print(f"error: {cmd[0]} not found on the build PATH", file=sys.stderr)
        return 127
    print("+ " + " ".join(cmd), flush=True)
    return subprocess.run([exe, *cmd[1:]], env=env, cwd=cwd, check=False).returncode


def main(
    preset: str, test: bool, configure_only: bool = False, extra_ctest: list[str] | None = None
) -> int:
    root = repo_root()
    ensure_disk_headroom(root)
    env = build_env(root)
    for step in (
        ["cmake", "--preset", preset],
        None if configure_only else ["cmake", "--build", "--preset", preset],
    ):
        if step is None:
            continue
        rc = _run(step, env, root)
        if rc != 0:
            return rc
    if test and not configure_only:
        return _run(["ctest", "--preset", preset, *(extra_ctest or [])], env, root)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "host-debug", test=True))
