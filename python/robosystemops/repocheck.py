"""`robosystemops repo-check`: publication hygiene gate run before every commit/push.

Checks (on staged files with ``--staged``, else on all tracked + untracked-not-ignored files):
  1. gitleaks secret scan (required when available; reported MISSING otherwise);
  2. no file above the size cap (README assets are budgeted at ~5 MB each);
  3. no generated/build/cache paths or firmware binaries;
  4. no personal home-directory paths and no e-mail addresses in file contents.
"""

from __future__ import annotations

import re
import subprocess
from dataclasses import dataclass
from pathlib import Path, PurePosixPath

from robosystemops.paths import repo_root
from robosystemops.sysinfo import find_tool

MAX_FILE_BYTES = 5 * 1024 * 1024

FORBIDDEN_PREFIXES = (
    "build/",
    ".cache/",
    ".venv/",
    "runs/",
    "reports/",
    "renders/",
    "bags/",
    "log/",
    "install/",
    "ros_ws/build/",
    "ros_ws/install/",
    "ros_ws/log/",
    "firmware/esp32/build/",
)
FORBIDDEN_SUFFIXES = (
    ".bin",
    ".elf",
    ".hex",
    ".uf2",
    ".mcap",
    ".db3",
    ".bag",
    ".pem",
    ".key",
    ".p12",
    ".pfx",
    ".mp4",
    ".exe",
    ".dll",
    ".obj",
    ".pdb",
)

# Home-directory paths (Windows and POSIX). Placeholders like <user> are fine.
PERSONAL_PATH = re.compile(
    r"(?i)\b[a-z]:[\\/]+users[\\/]+(?!<|\{|\$|%|public\b)[^\\/\s\"'<>]+"
    r"|/home/(?!<|\{|\$|user\b|runner\b|ros\b|jenkins\b)[a-z0-9_.-]+"
    r"|/Users/(?!<|\{|\$|Shared\b)[A-Za-z0-9_.-]+"
)
EMAIL = re.compile(r"[A-Za-z0-9._%+-]+@[A-Za-z0-9-]+(?:\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,}")
# Allowed: documentation domains, GitHub noreply, and ros_gz bridge type syntax (x@gz.msgs.Type).
EMAIL_ALLOW = re.compile(
    r"@(example\.(com|org|net)|users\.noreply\.github\.com)$|@(gz|ignition)\.msgs\.", re.I
)
TEXT_SUFFIXES = {
    ".md",
    ".py",
    ".c",
    ".h",
    ".cpp",
    ".hpp",
    ".txt",
    ".json",
    ".yaml",
    ".yml",
    ".toml",
    ".xml",
    ".xacro",
    ".urdf",
    ".cmake",
    ".cfg",
    ".ini",
    ".sh",
    ".ps1",
    ".csv",
    ".jsonl",
    ".svg",
    ".html",
    ".rviz",
    ".sdf",
    ".world",
    "",
}
SELF = PurePosixPath("python/robosystemops/repocheck.py")
TESTS_SELF = PurePosixPath("python/tests/test_repocheck.py")


@dataclass
class Finding:
    check: str
    path: str
    detail: str


def _git(root: Path, *args: str) -> str:
    out = subprocess.run(["git", "-C", str(root), *args], capture_output=True, check=True)
    return out.stdout.decode("utf-8", errors="replace")


def candidate_files(root: Path, staged: bool) -> list[str]:
    if staged:
        names = _git(root, "diff", "--cached", "--name-only", "--diff-filter=ACMR", "-z")
    else:
        names = _git(root, "ls-files", "-z", "--cached", "--others", "--exclude-standard")
    return sorted({n for n in names.split("\0") if n})


def _read_blob(root: Path, rel: str, staged: bool) -> bytes:
    if staged:
        return subprocess.run(
            ["git", "-C", str(root), "show", f":{rel}"], capture_output=True, check=True
        ).stdout
    return (root / rel).read_bytes()


def _is_mojibake(line: str) -> bool:
    """True when the line is UTF-8 that was decoded as cp1252 and re-encoded (e.g. 'â‰¥').
    Genuine non-ASCII text such as 'é' or '≥' does not survive the cp1252->UTF-8 round trip."""
    if line.isascii():
        return False
    try:
        repaired = line.encode("cp1252").decode("utf-8")
    except (UnicodeEncodeError, UnicodeDecodeError):
        return False
    return repaired != line


def scan_content(rel: str, data: bytes) -> list[Finding]:
    findings: list[Finding] = []
    p = PurePosixPath(rel)
    if p.suffix.lower() not in TEXT_SUFFIXES:
        return findings
    if data.startswith(b"\xef\xbb\xbf"):
        findings.append(Finding("utf8_bom", rel, "UTF-8 byte-order mark; save without BOM"))
    if p in (SELF, TESTS_SELF):
        return findings
    text = data.decode("utf-8", errors="replace")
    for lineno, line in enumerate(text.splitlines(), 1):
        if _is_mojibake(line):
            findings.append(Finding("mojibake", rel, f"line {lineno}: double-encoded UTF-8"))
        if m := PERSONAL_PATH.search(line):
            findings.append(Finding("personal_path", rel, f"line {lineno}: {m.group(0)[:40]}"))
        for m in EMAIL.finditer(line):
            if not EMAIL_ALLOW.search(m.group(0)):
                findings.append(Finding("email", rel, f"line {lineno}: e-mail address present"))
    return findings


def scan_path(rel: str, size: int) -> list[Finding]:
    findings = []
    low = rel.lower()
    if any(low.startswith(prefix) for prefix in FORBIDDEN_PREFIXES):
        findings.append(
            Finding("generated_path", rel, "generated/cache path must not be committed")
        )
    if low.endswith(FORBIDDEN_SUFFIXES):
        findings.append(Finding("forbidden_type", rel, "binary/secret/media type not allowed"))
    if size > MAX_FILE_BYTES:
        findings.append(Finding("large_file", rel, f"{size / 1e6:.1f} MB > 5 MB cap"))
    return findings


def run_gitleaks(root: Path, staged: bool) -> tuple[str, list[Finding]]:
    exe = find_tool(root, "gitleaks")
    if exe is None:
        return "MISSING", []
    base = [exe, "--no-banner", "--redact", "--config", str(root / ".gitleaks.toml")]
    if staged:
        scans = {"staged": ["git", "--staged", "."]}
    else:
        # Working tree (cache dirs allowlisted in .gitleaks.toml) plus full commit history.
        scans = {"tree": ["dir", "."], "history": ["git", "."]}
    findings = []
    for label, args in scans.items():
        cmd = [base[0], *args, *base[1:]]
        proc = subprocess.run(cmd, capture_output=True, cwd=root)
        if proc.returncode != 0:
            out = (proc.stdout + proc.stderr).decode("utf-8", errors="replace").strip()
            last = out.splitlines()[-1] if out else "leak reported"
            findings.append(Finding("gitleaks", f"<{label}>", last))
    return ("FAIL" if findings else "OK"), findings


def main(staged: bool = False) -> int:
    root = repo_root()
    files = candidate_files(root, staged)
    findings: list[Finding] = []
    for rel in files:
        full = root / rel
        if not staged and not full.is_file():
            continue
        data = _read_blob(root, rel, staged)
        findings += scan_path(rel, len(data))
        findings += scan_content(rel, data)
    leak_status, leak_findings = run_gitleaks(root, staged)
    findings += leak_findings
    scope = "staged files" if staged else "working tree"
    print(f"repo-check: {len(files)} {scope} scanned; gitleaks={leak_status}")
    for f in findings:
        print(f"  {f.check:<15} {f.path}  {f.detail}")
    if leak_status == "MISSING":
        print("  gitleaks not installed: secret scan NOT performed (blocking for publication)")
    ok = not findings and leak_status == "OK"
    print("repo-check: PASS" if ok else "repo-check: FAIL")
    return 0 if ok else 1
