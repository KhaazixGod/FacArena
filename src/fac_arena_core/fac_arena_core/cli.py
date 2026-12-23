"""fac-arena: validate, compile and preview scenarios, and sync their assets, without starting Isaac.

    fac-arena validate empty_hall [--robots my_robots.yaml]
    fac-arena compile empty_hall [--robots ...] [--tf-mode prefixed] [--out DIR] [--sync]
    fac-arena preview logistics_demo [--robots ...] [-o layout.png]
    fac-arena assets sync logistics_demo [more scenarios | nvidia:... | file:...] [--offline]
    fac-arena assets list
    fac-arena list
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from . import assets as assetmod
from .compile import TF_MODES, asset_refs, compile_run, find_scenario, list_available, load_yaml
from .errors import CompileError, FacArenaError


def _scenario_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("scenario", help="scenario name, folder or scenario.yaml")
    p.add_argument("--robots", help="robots YAML (default: robots.yaml next to the scenario)")
    p.add_argument("--tf-mode", choices=TF_MODES, default="namespaced")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="fac-arena", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("validate", help="check a scenario and its robots; exit 1 on errors")
    _scenario_args(p)
    p = sub.add_parser("compile", help="write runs/<id>/run_spec.json and the resolved URDFs")
    _scenario_args(p)
    p.add_argument("--out", help="parent folder for the run folder (default: runs/)")
    p.add_argument("--sync", action="store_true", help="download/measure missing assets first (needs ISAAC_PYTHON)")
    p = sub.add_parser("preview", help="draw the scenario from above as a PNG (no Isaac)")
    _scenario_args(p)
    p.add_argument("-o", "--out", help="PNG path (default: <scenario>_preview.png in the current folder)")
    p.add_argument("--no-labels", action="store_true", help="leave out object, zone and spawn point names")
    p.add_argument("--dpi", type=int, default=110)
    p = sub.add_parser("assets", help="NVIDIA and file: assets: sync (download, convert, measure) or list")
    asub = p.add_subparsers(dest="assets_cmd", required=True)
    s = asub.add_parser("sync", help="sync the assets of scenarios, or the given nvidia:/file: references")
    s.add_argument("items", nargs="+", help="scenario names/paths, nvidia:<name|path> or file:<path>")
    s.add_argument("--offline", action="store_true", help="only measure what is already downloaded")
    s.add_argument("--force", action="store_true", help="measure again even if already synced")
    asub.add_parser("list", help="NVIDIA short names and whether they are synced")
    sub.add_parser("list", help="list the scenarios and robot profiles that can be found")
    args = parser.parse_args(argv)

    if args.cmd == "list":
        found = list_available()
        print("scenarios:", ", ".join(found["scenarios"]) or "(none)")
        print("profiles: ", ", ".join(found["profiles"]) or "(none)")
        return 0
    if args.cmd == "assets":
        return _assets(args)

    try:
        run_dir, spec = compile_run(args.scenario, args.robots, tf_mode=args.tf_mode, write=args.cmd == "compile",
                                    out_root=Path(args.out) if args.cmd == "compile" and args.out else None,
                                    sync_assets=bool(getattr(args, "sync", False)))
    except CompileError as e:
        print(e.report(), file=sys.stderr)
        return 1
    for w in spec["warnings"]:
        print(f"warning: {w}", file=sys.stderr)
    if args.cmd == "preview":
        from .preview import render

        out = Path(args.out) if args.out else Path.cwd() / f"{spec['scenario']['name']}_preview.png"
        print(render(spec, out, dpi=args.dpi, labels=not args.no_labels))
        return 0
    robots = ", ".join(f"{r['name']}@({r['pose']['x']:g}, {r['pose']['y']:g})" for r in spec["robots"])
    print(f"OK: {spec['scenario']['name']}: {len(spec['objects'])} objects, robots {robots}")
    if run_dir:
        print(run_dir / "run_spec.json")
    return 0


def _assets(args) -> int:
    index = assetmod.load_index()
    if args.assets_cmd == "list":
        for name, alias in sorted(assetmod.aliases().items()):
            ref = assetmod.parse(f"nvidia:{name}", None)
            info, synced = assetmod.lookup(ref, index)
            size = " x ".join(f"{v:.2f}" for v in info["size"]) if info else "?"
            print(f"{'synced ' if synced else '       '} nvidia:{name:18s} {size:>18s} m  {alias['path']}")
        print(f"index: {assetmod.index_path()}")
        return 0
    refs: list[str] = []
    try:
        for item in args.items:
            if item.startswith(("nvidia:", "file:")):
                refs.append(assetmod.parse(item, Path.cwd()).ref)
                continue
            scen_path = find_scenario(item)
            errors: list[str] = []
            refs += [r.ref for r in asset_refs(load_yaml(scen_path).get("objects", []), scen_path.parent,
                                               scen_path.name, errors).values()]
            if errors:
                print("\n".join(errors), file=sys.stderr)
                return 1
        refs = sorted(set(refs))
        todo = refs if args.force else [r for r in refs if not assetmod.lookup(assetmod.parse(r, None), index)[1]]
        if not todo:
            print(f"all {len(refs)} asset(s) already synced ({assetmod.index_path()})")
            return 0
        assetmod.sync(todo, offline=args.offline, stream=sys.stdout)
    except (CompileError, FacArenaError) as e:
        print(e.report() if isinstance(e, CompileError) else str(e), file=sys.stderr)
        return 1
    print(f"synced {len(todo)} asset(s); index: {assetmod.index_path()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
