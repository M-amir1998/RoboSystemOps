"""`robosystemops` command-line entry point.

Exit codes: 0 success, 1 check/run failure, 2 usage error (argparse), 3 environment error
(missing repository, configuration or prerequisite).
"""

from __future__ import annotations

import argparse
import sys

from robosystemops import __version__
from robosystemops.budgets import BudgetConfigError
from robosystemops.paths import RepoRootNotFound

EXIT_ENV_ERROR = 3


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="robosystemops",
        description="RoboSystemOps operator tooling (environment audit, storage guard).",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    sub = parser.add_subparsers(dest="command", required=True)

    doctor = sub.add_parser("doctor", help="audit toolchain, resources and verification rungs")
    doctor.add_argument("--json", action="store_true", help="machine-readable output")
    doctor.add_argument(
        "--strict", action="store_true", help="exit 1 if any check FAILs (including budget checks)"
    )

    storage = sub.add_parser("storage", help="project-owned disk usage and cleanup")
    ssub = storage.add_subparsers(dest="storage_command", required=True)
    status = ssub.add_parser("status", help="report usage against configured budgets")
    status.add_argument("--json", action="store_true")
    clean = ssub.add_parser("clean", help="remove project-owned generated files")
    mode = clean.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="list only (default)")
    mode.add_argument("--yes", action="store_true", help="actually delete the listed paths")

    rc = sub.add_parser("repo-check", help="secret/large-file/personal-data gate before commit")
    rc.add_argument("--staged", action="store_true", help="scan only staged changes")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    try:
        if args.command == "doctor":
            from robosystemops import doctor

            return doctor.main(as_json=args.json, strict=args.strict)
        if args.command == "storage":
            from robosystemops import storage

            if args.storage_command == "status":
                return storage.status_main(as_json=args.json)
            return storage.clean_main(yes=args.yes)
        if args.command == "repo-check":
            from robosystemops import repocheck

            return repocheck.main(staged=args.staged)
    except (RepoRootNotFound, BudgetConfigError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return EXIT_ENV_ERROR
    return 2  # unreachable with required subparsers


if __name__ == "__main__":
    sys.exit(main())
