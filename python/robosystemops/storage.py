"""`robosystemops storage`: report and clean project-owned generated files.

Safety rules for ``clean``:
  * only paths listed under ``cleanable`` in configs/resource_budgets.yaml are candidates;
  * every candidate must resolve strictly inside the repository root and not be a symlink;
  * nothing is deleted unless ``--yes`` is given; the default is a dry run.
"""

from __future__ import annotations

import json
import shutil
from dataclasses import asdict, dataclass
from pathlib import Path

from robosystemops import sysinfo
from robosystemops.budgets import Budgets, load_budgets
from robosystemops.paths import is_within, repo_root

MB = 1024**2


@dataclass
class GroupUsage:
    name: str
    used_mb: float
    budget_mb: float
    over_budget: bool
    paths: dict[str, float]


def usage(root: Path, budgets: Budgets) -> list[GroupUsage]:
    out = []
    for group in budgets.owned_outputs:
        per_path = {p: sysinfo.dir_size_bytes(root / p) / MB for p in group.paths}
        used = sum(per_path.values())
        budget = group.budget_gb * 1024
        out.append(
            GroupUsage(
                group.name,
                round(used, 1),
                budget,
                used > budget,
                {k: round(v, 1) for k, v in per_path.items()},
            )
        )
    return out


def ensure_disk_headroom(root: Path | None = None) -> None:
    """Raise RuntimeError when free disk is below the configured hard stop."""
    root = root or repo_root()
    budgets = load_budgets(root)
    _, free = sysinfo.disk_free_gb(root)
    if free < budgets.hard_stop_free_gb:
        raise RuntimeError(
            f"free disk {free:.1f} GB is below hard stop {budgets.hard_stop_free_gb:.0f} GB; "
            "refusing to generate output (run `robosystemops storage clean --dry-run`)"
        )


def clean_candidates(root: Path, budgets: Budgets) -> list[tuple[Path, int]]:
    candidates = []
    for rel in budgets.cleanable:
        p = root / rel
        if not p.exists() or p.is_symlink():
            continue
        if not is_within(p, root):
            continue  # defense in depth; budgets loader already rejects '..' and absolute
        candidates.append((p, sysinfo.dir_size_bytes(p)))
    return candidates


def status_main(as_json: bool = False) -> int:
    root = repo_root()
    budgets = load_budgets(root)
    groups = usage(root, budgets)
    total, free = sysinfo.disk_free_gb(root)
    if as_json:
        print(
            json.dumps(
                {
                    "disk_free_gb": round(free, 2),
                    "disk_total_gb": round(total, 2),
                    "reserve_gb": budgets.min_free_reserve_gb,
                    "hard_stop_gb": budgets.hard_stop_free_gb,
                    "groups": [asdict(g) for g in groups],
                },
                indent=2,
            )
        )
    else:
        print(
            f"Disk: {free:.1f} GB free of {total:.1f} GB "
            f"(reserve {budgets.min_free_reserve_gb:.0f} GB, "
            f"hard stop {budgets.hard_stop_free_gb:.0f} GB)"
        )
        for g in groups:
            flag = "OVER BUDGET" if g.over_budget else "ok"
            print(f"  {g.name:<28} {g.used_mb:>9.1f} MB / {g.budget_mb:>8.0f} MB  {flag}")
            for p, mb in g.paths.items():
                if mb > 0:
                    print(f"      {p:<24} {mb:>9.1f} MB")
    return 1 if any(g.over_budget for g in groups) else 0


def clean_main(yes: bool = False) -> int:
    root = repo_root()
    budgets = load_budgets(root)
    candidates = clean_candidates(root, budgets)
    if not candidates:
        print("Nothing to clean (no project-owned generated paths exist).")
        return 0
    verb = "Removing" if yes else "Would remove"
    for p, size in candidates:
        print(f"{verb}: {p.relative_to(root).as_posix():<20} {size / MB:9.1f} MB")
    total = sum(s for _, s in candidates) / MB
    if not yes:
        print(f"Dry run: {total:.1f} MB reclaimable. Re-run with --yes to delete.")
        return 0
    for p, _ in candidates:
        if p.is_dir():
            shutil.rmtree(p)
        else:
            p.unlink()
    print(f"Removed {total:.1f} MB.")
    return 0
