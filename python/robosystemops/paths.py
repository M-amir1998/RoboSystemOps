"""Repository root discovery and project-owned path helpers."""

from __future__ import annotations

import os
from pathlib import Path

_MARKER = Path("configs") / "resource_budgets.yaml"


class RepoRootNotFound(RuntimeError):
    pass


def repo_root(start: Path | None = None) -> Path:
    """Locate the repository root.

    Order: ``ROBOSYSTEMOPS_ROOT`` env var, then walk up from ``start`` (default: cwd),
    then walk up from this package's install location.
    """
    env = os.environ.get("ROBOSYSTEMOPS_ROOT")
    if env:
        root = Path(env).resolve()
        if (root / _MARKER).is_file():
            return root
        raise RepoRootNotFound(f"ROBOSYSTEMOPS_ROOT={env} does not contain {_MARKER}")
    for base in (start or Path.cwd(), Path(__file__).resolve().parent):
        for candidate in (base, *base.parents):
            if (candidate / _MARKER).is_file():
                return candidate
    raise RepoRootNotFound(
        f"could not find {_MARKER}; run inside the RoboSystemOps checkout or set ROBOSYSTEMOPS_ROOT"
    )


def is_within(child: Path, parent: Path) -> bool:
    """True when ``child`` resolves to a path inside ``parent`` (not equal to it)."""
    try:
        rel = child.resolve().relative_to(parent.resolve())
    except ValueError:
        return False
    return rel != Path(".")
