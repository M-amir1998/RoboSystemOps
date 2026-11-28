"""`robosystemops` command-line entry point.

Exit codes: 0 success, 1 check/run failure, 2 usage error (argparse), 3 environment error
(missing repository, configuration or prerequisite).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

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

    build = sub.add_parser("build", help="configure/build/test the portable host tree (CMake)")
    build.add_argument(
        "--preset",
        default="host-debug",
        choices=["host-debug", "host-release", "host-asan", "host-clang", "host-fuzz"],
    )
    build.add_argument("--test", action="store_true", help="run ctest after building")
    build.add_argument("--configure-only", action="store_true")

    lint = sub.add_parser("lint", help="ruff + clang-format (+ clang-tidy with --tidy)")
    lint.add_argument("--tidy", action="store_true", help="also run clang-tidy (needs host-clang)")

    gen = sub.add_parser("gen", help="regenerate artifacts derived from robot.yaml")
    gen.add_argument("--check", action="store_true", help="fail if generated files are stale")

    model = sub.add_parser("model", help="robot parameters and URDF tools")
    msub = model.add_subparsers(dest="model_command", required=True)
    for name, text in (
        ("check", "validate parameters and expanded URDF, print TF tree"),
        ("urdf", "expand the xacro model to URDF"),
    ):
        cmd = msub.add_parser(name, help=text)
        cmd.add_argument("--params", type=Path, help="alternative robot.yaml (default: canonical)")
        if name == "urdf":
            cmd.add_argument("-o", "--output", type=Path, help="write URDF here (default stdout)")
    return parser


def _model_main(args) -> int:
    from robosystemops import robot_model as rm
    from robosystemops.paths import repo_root

    root = repo_root()
    params_path = args.params or root / rm.PARAMS_REL
    try:
        params = rm.load_params(params_path)
    except rm.ParamError as exc:
        for problem in exc.problems:
            print(f"param error: {problem}", file=sys.stderr)
        return 1
    xml = rm.expand_urdf(root, params_path)
    if args.model_command == "urdf":
        if args.output:
            args.output.write_text(xml, encoding="utf-8")
        else:
            print(xml)
        return 0
    links, joints = rm.parse_urdf(xml)
    problems = rm.validate_urdf(links, joints, params)
    for key, value in rm.derived(params).items():
        print(f"{key:<36} {value:.6g}" if isinstance(value, float) else f"{key:<36} {value}")
    print()
    print("\n".join(rm.tf_tree_lines(links, joints)))
    for problem in problems:
        print(f"urdf error: {problem}", file=sys.stderr)
    print(f"\nmodel check: {'PASS' if not problems else 'FAIL'}")
    return 0 if not problems else 1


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
        if args.command == "model":
            return _model_main(args)
        if args.command == "build":
            from robosystemops import build as build_mod

            return build_mod.main(args.preset, test=args.test, configure_only=args.configure_only)
        if args.command == "lint":
            from robosystemops import lint

            return lint.main(tidy=args.tidy)
        if args.command == "gen":
            from robosystemops import codegen
            from robosystemops.paths import repo_root

            return codegen.run(repo_root(), check=args.check)
    except (RepoRootNotFound, BudgetConfigError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return EXIT_ENV_ERROR
    return 2  # unreachable with required subparsers


if __name__ == "__main__":
    sys.exit(main())
