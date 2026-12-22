"""fac-arena: validate and compile scenarios without starting Isaac.

    fac-arena validate empty_hall [--robots my_robots.yaml]
    fac-arena compile empty_hall [--robots ...] [--tf-mode prefixed] [--out DIR]
    fac-arena list
"""
from __future__ import annotations

import argparse
import sys

from .compile import TF_MODES, compile_run, list_available
from .errors import CompileError


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="fac-arena", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    for name, help_text in (("validate", "check a scenario and its robots; exit 1 on errors"),
                            ("compile", "write runs/<id>/run_spec.json and the resolved URDFs")):
        p = sub.add_parser(name, help=help_text)
        p.add_argument("scenario", help="scenario name, folder or scenario.yaml")
        p.add_argument("--robots", help="robots YAML (default: robots.yaml next to the scenario)")
        p.add_argument("--tf-mode", choices=TF_MODES, default="namespaced")
        if name == "compile":
            p.add_argument("--out", help="parent folder for the run folder (default: runs/)")
    sub.add_parser("list", help="list the scenarios and robot profiles that can be found")
    args = parser.parse_args(argv)

    if args.cmd == "list":
        found = list_available()
        print("scenarios:", ", ".join(found["scenarios"]) or "(none)")
        print("profiles: ", ", ".join(found["profiles"]) or "(none)")
        return 0

    from pathlib import Path

    try:
        run_dir, spec = compile_run(args.scenario, args.robots, tf_mode=args.tf_mode, write=args.cmd == "compile",
                                    out_root=Path(args.out) if getattr(args, "out", None) else None)
    except CompileError as e:
        print(e.report(), file=sys.stderr)
        return 1
    for w in spec["warnings"]:
        print(f"warning: {w}", file=sys.stderr)
    robots = ", ".join(f"{r['name']}@({r['pose']['x']:g}, {r['pose']['y']:g})" for r in spec["robots"])
    print(f"OK: {spec['scenario']['name']}: {len(spec['objects'])} objects, robots {robots}")
    if run_dir:
        print(run_dir / "run_spec.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
