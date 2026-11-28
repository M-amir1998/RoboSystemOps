"""Small, dependency-free host introspection helpers (memory, disk, commands)."""

from __future__ import annotations

import ctypes
import glob
import os
import shutil
import subprocess
import sys
from pathlib import Path

GB = 1024**3


def memory_gb() -> tuple[float | None, float | None]:
    """Return (total_gb, available_gb), or (None, None) when unknown."""
    if sys.platform == "win32":

        class MemoryStatusEx(ctypes.Structure):
            _fields_ = [  # noqa: RUF012 - ctypes layout
                ("dwLength", ctypes.c_ulong),
                ("dwMemoryLoad", ctypes.c_ulong),
                ("ullTotalPhys", ctypes.c_ulonglong),
                ("ullAvailPhys", ctypes.c_ulonglong),
                ("ullTotalPageFile", ctypes.c_ulonglong),
                ("ullAvailPageFile", ctypes.c_ulonglong),
                ("ullTotalVirtual", ctypes.c_ulonglong),
                ("ullAvailVirtual", ctypes.c_ulonglong),
                ("ullAvailExtendedVirtual", ctypes.c_ulonglong),
            ]

        stat = MemoryStatusEx()
        stat.dwLength = ctypes.sizeof(MemoryStatusEx)
        if ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(stat)):
            return stat.ullTotalPhys / GB, stat.ullAvailPhys / GB
        return None, None
    meminfo = Path("/proc/meminfo")
    if meminfo.is_file():
        values: dict[str, int] = {}
        for line in meminfo.read_text().splitlines():
            key, _, rest = line.partition(":")
            parts = rest.split()
            if parts and parts[0].isdigit():
                values[key] = int(parts[0]) * 1024
        total, avail = values.get("MemTotal"), values.get("MemAvailable")
        return (total / GB if total else None, avail / GB if avail else None)
    return None, None


def disk_free_gb(path: Path) -> tuple[float, float]:
    """Return (total_gb, free_gb) of the filesystem holding ``path``."""
    usage = shutil.disk_usage(path)
    return usage.total / GB, usage.free / GB


def dir_size_bytes(path: Path) -> int:
    """Total size of regular files below ``path`` without following symlinks."""
    if not path.exists() or path.is_symlink():
        return 0
    if path.is_file():
        return path.stat().st_size
    total = 0
    for dirpath, dirnames, filenames in os.walk(path, followlinks=False):
        dirnames[:] = [d for d in dirnames if not os.path.islink(os.path.join(dirpath, d))]
        for name in filenames:
            fp = os.path.join(dirpath, name)
            try:
                if not os.path.islink(fp):
                    total += os.stat(fp).st_size
            except OSError:
                continue
    return total


def find_tool(root: Path, name: str) -> str | None:
    """Find an executable: project venv first, then PATH, then project tool cache."""
    exts = [".exe", ".cmd", ".bat", ""] if os.name == "nt" else [""]
    for sub in ("Scripts", "bin"):
        for ext in exts:
            cand = root / ".venv" / sub / f"{name}{ext}"
            if cand.is_file():
                return str(cand)
    found = shutil.which(name)
    if found:
        return found
    pattern = str(root / ".cache" / "tools" / f"{name}-*" / f"{name}*")
    hits = sorted(glob.glob(pattern))
    return hits[-1] if hits else None


def run(cmd: list[str], timeout: float = 15.0) -> tuple[int, str]:
    """Run a command, returning (returncode, combined output). Never raises for exec errors."""
    exe = shutil.which(cmd[0])
    if exe is None:
        return 127, f"{cmd[0]}: not found"
    try:
        proc = subprocess.run(
            [exe, *cmd[1:]],
            capture_output=True,
            timeout=timeout,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return 124, f"{cmd[0]}: timed out after {timeout:.0f}s"
    except OSError as exc:
        return 126, f"{cmd[0]}: {exc}"
    raw = proc.stdout + proc.stderr
    # wsl.exe emits UTF-16LE; detect NUL-interleaved output.
    if raw.count(b"\x00") > len(raw) // 4:
        text = raw.decode("utf-16-le", errors="replace")
    else:
        text = raw.decode("utf-8", errors="replace")
    return proc.returncode, text.strip()
