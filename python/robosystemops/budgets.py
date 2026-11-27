"""Load and validate configs/resource_budgets.yaml."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml


class BudgetConfigError(ValueError):
    pass


@dataclass(frozen=True)
class OutputGroup:
    name: str
    paths: tuple[str, ...]
    budget_gb: float


@dataclass(frozen=True)
class Budgets:
    max_parallel_jobs: int
    smoke_target_gb: float
    extended_sim_target_gb: float
    min_free_reserve_gb: float
    hard_stop_free_gb: float
    owned_outputs: tuple[OutputGroup, ...]
    cleanable: tuple[str, ...]


def _positive(value: object, key: str) -> float:
    if not isinstance(value, int | float) or isinstance(value, bool) or value <= 0:
        raise BudgetConfigError(f"{key} must be a positive number, got {value!r}")
    return float(value)


def _safe_relpath(p: object, key: str) -> str:
    if not isinstance(p, str) or not p:
        raise BudgetConfigError(f"{key}: path entries must be non-empty strings")
    norm = Path(p)
    # `anchor` catches rooted paths such as "/x" that Windows does not call absolute.
    if norm.is_absolute() or norm.anchor or ".." in norm.parts:
        raise BudgetConfigError(f"{key}: path {p!r} must be relative and inside the repository")
    return norm.as_posix()


def load_budgets(root: Path) -> Budgets:
    path = root / "configs" / "resource_budgets.yaml"
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("schema_version") != 1:
        raise BudgetConfigError(f"{path}: expected mapping with schema_version: 1")
    try:
        jobs = data["build"]["max_parallel_jobs"]
        if not isinstance(jobs, int) or isinstance(jobs, bool) or jobs < 1:
            raise BudgetConfigError("build.max_parallel_jobs must be an integer >= 1")
        mem, disk = data["memory"], data["disk"]
        reserve = _positive(disk["min_free_reserve_gb"], "disk.min_free_reserve_gb")
        hard_stop = _positive(disk["hard_stop_free_gb"], "disk.hard_stop_free_gb")
        if hard_stop > reserve:
            raise BudgetConfigError("disk.hard_stop_free_gb must not exceed min_free_reserve_gb")
        groups = tuple(
            OutputGroup(
                name=str(g["name"]),
                paths=tuple(_safe_relpath(p, f"owned_outputs.{g['name']}") for p in g["paths"]),
                budget_gb=_positive(g["budget_gb"], f"owned_outputs.{g['name']}.budget_gb"),
            )
            for g in data["owned_outputs"]
        )
        cleanable = tuple(_safe_relpath(p, "cleanable") for p in data["cleanable"])
        return Budgets(
            max_parallel_jobs=jobs,
            smoke_target_gb=_positive(mem["smoke_target_gb"], "memory.smoke_target_gb"),
            extended_sim_target_gb=_positive(
                mem["extended_sim_target_gb"], "memory.extended_sim_target_gb"
            ),
            min_free_reserve_gb=reserve,
            hard_stop_free_gb=hard_stop,
            owned_outputs=groups,
            cleanable=cleanable,
        )
    except (KeyError, TypeError) as exc:
        raise BudgetConfigError(f"{path}: missing or malformed key: {exc}") from exc
