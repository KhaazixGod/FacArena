"""Turn a robot description folder into two URDF files the arena can use.

Pipeline (docs/PLAN.md, "Pipeline import robot"):
  1. find packages: scan search_paths, the description's parent folder and
     FAC_ARENA_DESCRIPTION_PATH for package.xml (ROS 2 or catkin, built or not)
  2. a virtual ament prefix in the cache, so $(find pkg) works for unbuilt packages
  3. xacro -> URDF (plain .urdf is read as is)
  4. mesh URIs -> absolute paths: package://, file://, relative, and the
     package://meshes/... form used by some ROS 1 descriptions
Outputs: <name>.urdf with file:// URIs (robot_state_publisher, RViz) and
<name>.isaac.urdf with plain absolute paths (Isaac's URDF importer).
"""
from __future__ import annotations

import hashlib
import os
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

from .errors import DescriptionError
from .paths import cache_dir

SKIP_DIRS = {"build", "install", "log", "__pycache__", "node_modules"}
# only <mesh filename=...> and <texture filename=...>; gazebo <plugin filename="lib...so"> is left alone
URI_ATTR = re.compile(r"""(<(?:mesh|texture)\b[^>]*?\bfilename\s*=\s*)(["'])(.*?)\2""")


@dataclass
class ResolvedDescription:
    package: str | None
    root: Path
    entry: Path
    urdf_text: str  # absolute mesh paths (Isaac)
    ros_urdf_text: str  # file:// mesh URIs (robot_state_publisher / RViz)
    packages: dict[str, Path]
    meshes: list[Path]
    links: list[str]
    joints: list[dict]
    root_link: str
    content_hash: str = ""
    warnings: list[str] = field(default_factory=list)

    def joint(self, name: str) -> dict | None:
        return next((j for j in self.joints if j["name"] == name), None)

    def write(self, out_dir: Path, stem: str, ros_extra: str = "") -> tuple[Path, Path]:
        """ros_extra (e.g. a <ros2_control> block) goes into the robot_state_publisher copy only, so
        robots that share a description and its USD cache can differ there."""
        out_dir.mkdir(parents=True, exist_ok=True)
        ros, isaac = out_dir / f"{stem}.urdf", out_dir / f"{stem}.isaac.urdf"
        text = self.ros_urdf_text
        if ros_extra:
            cut = text.rfind("</robot>")
            text = text[:cut] + ros_extra + text[cut:]
        ros.write_text(text, encoding="utf-8")
        isaac.write_text(self.urdf_text, encoding="utf-8")
        return ros, isaac


def package_name(package_xml: Path) -> str | None:
    try:
        name = ET.parse(package_xml).getroot().findtext("name")
    except ET.ParseError:
        return None
    return name.strip() if name else None


def find_packages(roots: list[Path], max_depth: int = 4) -> dict[str, Path]:
    """{package name: folder} for every package.xml under roots (first one wins)."""
    found: dict[str, Path] = {}
    for root in roots:
        root = root.expanduser()
        if not root.is_dir():
            continue
        for dirpath, dirnames, filenames in os.walk(root, followlinks=True):
            here = Path(dirpath)
            if "package.xml" in filenames:
                name = package_name(here / "package.xml")
                if name and name not in found:
                    found[name] = here
            if {"COLCON_IGNORE", "CATKIN_IGNORE", "AMENT_IGNORE"} & set(filenames):
                dirnames[:] = []
                continue
            depth = len(here.relative_to(root).parts)
            dirnames[:] = [] if depth >= max_depth else sorted(
                d for d in dirnames if d not in SKIP_DIRS and not d.startswith(".")
            )
    return found


def _installed_share(package: str) -> Path | None:
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    except ImportError:
        return None
    try:
        return Path(get_package_share_directory(package))
    except PackageNotFoundError:
        return None


def virtual_prefix(packages: dict[str, Path]) -> Path:
    """An ament prefix (share/ament_index + share/<pkg> symlinks) that makes $(find pkg) work."""
    key = hashlib.sha256("\n".join(f"{n}={p.resolve()}" for n, p in sorted(packages.items())).encode()).hexdigest()[:16]
    prefix = cache_dir() / "descriptions" / f"prefix-{key}"
    marker = prefix / "share" / "ament_index" / "resource_index" / "packages"
    if not (prefix / ".complete").exists():
        shutil.rmtree(prefix, ignore_errors=True)
        marker.mkdir(parents=True)
        for name, path in packages.items():
            (marker / name).touch()
            (prefix / "share" / name).symlink_to(path.resolve(), target_is_directory=True)
        (prefix / ".complete").touch()
    return prefix


def find_entry(root: Path, package: str | None) -> Path:
    """The description's main URDF/xacro: <robot>.urdf.xacro or <robot>.urdf under urdf/ preferred."""
    candidates = []
    for sub in ("urdf", "robots", "xacro", "."):
        d = root / sub
        if d.is_dir():
            candidates += sorted(p for p in d.iterdir() if p.is_file() and (p.name.endswith(".urdf.xacro")
                                 or p.suffix in (".urdf", ".xacro")))
        if candidates:
            break
    if not candidates:
        raise DescriptionError(f"{root}: no .urdf/.xacro under urdf/; set description.entry")
    stem = (package or root.name).removesuffix("_description")
    for name in (f"{stem}.urdf.xacro", f"{stem}.xacro", f"{stem}.urdf"):
        for c in candidates:
            if c.name == name:
                return c
    if len(candidates) == 1:
        return candidates[0]
    listed = ", ".join(str(c.relative_to(root)) for c in candidates)
    raise DescriptionError(f"{root}: several URDF/xacro files ({listed}); set description.entry to one of them")


def _xacro_value(v) -> str:
    return ("true" if v else "false") if isinstance(v, bool) else str(v)


def run_xacro(entry: Path, args: dict, env: dict, prefix: Path, search_hint: list[Path]) -> str:
    exe = shutil.which("xacro")
    if not exe:
        raise DescriptionError("xacro not found on PATH: source /opt/ros/jazzy/setup.bash (or scripts/env.sh)")
    run_env = {**os.environ, **{k: str(v) for k, v in env.items()}}
    run_env["AMENT_PREFIX_PATH"] = os.pathsep.join(p for p in (str(prefix), os.environ.get("AMENT_PREFIX_PATH", "")) if p)
    cmd = [exe, str(entry)] + [f"{k}:={_xacro_value(v)}" for k, v in args.items()]
    proc = subprocess.run(cmd, env=run_env, capture_output=True, text=True, timeout=180)
    if proc.returncode == 0:
        return proc.stdout
    err = proc.stderr.strip()
    missing = re.search(r"package '([^']+)' not found", err)
    where = re.search(r"when processing file: (\S+)", err)
    if missing:
        searched = ", ".join(str(p) for p in search_hint) or "(none)"
        raise DescriptionError(
            f"xacro: package '{missing.group(1)}' not found"
            + (f" (needed by {where.group(1)})" if where else "")
            + f". Searched: {searched}. Add the folder that contains it to description.search_paths, "
            "set FAC_ARENA_DESCRIPTION_PATH, or turn the feature off with a xacro arg"
        )
    last = [ln for ln in err.splitlines() if ln.strip()][-3:]
    raise DescriptionError(f"xacro failed on {entry}:\n    " + "\n    ".join(last))


def _resolve_uri(uri: str, base_dir: Path, root: Path, packages: dict[str, Path]) -> Path:
    if uri.startswith("package://"):
        pkg, _, rest = uri[len("package://"):].partition("/")
        pkg_dir = packages.get(pkg) or _installed_share(pkg)
        if pkg_dir is not None:
            return pkg_dir / rest
        # ROS 1 style package://meshes/x.dae: really relative to the description folder
        if (root / pkg).is_dir():
            return root / pkg / rest
        raise DescriptionError(f"mesh {uri}: package '{pkg}' not found; add it to description.search_paths")
    if uri.startswith("file://"):
        return Path(uri[len("file://"):])
    if "://" in uri:
        raise DescriptionError(f"mesh {uri}: unsupported URI scheme")
    p = Path(uri)
    return p if p.is_absolute() else (base_dir / p)


def normalize_meshes(text: str, base_dir: Path, root: Path, packages: dict[str, Path]) -> tuple[str, str, list[Path]]:
    meshes: list[Path] = []
    missing: list[str] = []

    def resolve(match, scheme: str) -> str:
        path = _resolve_uri(match.group(3), base_dir, root, packages).resolve()
        if path not in meshes:
            meshes.append(path)
            if not path.exists():
                missing.append(f"{match.group(3)} -> {path}")
        return f"{match.group(1)}{match.group(2)}{scheme}{path}{match.group(2)}"

    isaac = URI_ATTR.sub(lambda m: resolve(m, ""), text)
    ros = URI_ATTR.sub(lambda m: resolve(m, "file://"), text)
    if missing:
        more = f" (+{len(missing) - 5} more)" if len(missing) > 5 else ""
        raise DescriptionError("missing mesh file(s): " + "; ".join(missing[:5]) + more)
    return isaac, ros, meshes


def parse_structure(text: str, label: str) -> tuple[list[str], list[dict], str]:
    try:
        robot = ET.fromstring(text)
    except ET.ParseError as e:
        raise DescriptionError(f"{label}: not valid XML ({e})") from e
    if robot.tag != "robot":
        raise DescriptionError(f"{label}: root element is <{robot.tag}>, expected <robot>")
    links = [link.get("name") for link in robot.findall("link")]
    joints = []
    for j in robot.findall("joint"):
        parent, child, mimic = j.find("parent"), j.find("child"), j.find("mimic")
        joints.append({"name": j.get("name"), "type": j.get("type"),
                       "parent": parent.get("link") if parent is not None else None,
                       "child": child.get("link") if child is not None else None,
                       "mimic": mimic.get("joint") if mimic is not None else None})
    children = {j["child"] for j in joints}
    roots = [link for link in links if link not in children]
    if len(roots) != 1:
        raise DescriptionError(f"{label}: expected one root link, found {roots or 'none'}")
    return links, joints, roots[0]


def _content_hash(text: str, meshes: list[Path]) -> str:
    h = hashlib.sha256(text.encode())
    for m in sorted(meshes):
        st = m.stat()
        h.update(f"{m}:{st.st_size}:{st.st_mtime_ns}".encode())
    return h.hexdigest()


def resolve(desc: dict, label: str = "description") -> ResolvedDescription:
    """Resolve a profile's `description:` block (see profile.schema.json)."""
    search = [Path(p).expanduser() for p in desc.get("search_paths", [])]
    search += [Path(p).expanduser() for p in os.environ.get("FAC_ARENA_DESCRIPTION_PATH", "").split(os.pathsep) if p]

    if desc.get("path"):
        root = Path(desc["path"]).expanduser()
        if not root.is_dir():
            raise DescriptionError(f"{label}: description.path {root} is not a folder")
        package = package_name(root / "package.xml") if (root / "package.xml").exists() else None
        if desc.get("package") and package and desc["package"] != package:
            raise DescriptionError(f"{label}: {root}/package.xml names '{package}', not '{desc['package']}'")
        package = package or desc.get("package")
        search.append(root.parent)
    else:
        package = desc["package"]
        root = find_packages(search).get(package) or _installed_share(package)
        if root is None:
            raise DescriptionError(f"{label}: package '{package}' not found (built packages and search_paths)")

    packages = find_packages(search)
    if package:
        packages[package] = root

    entry = root / desc["entry"] if desc.get("entry") else find_entry(root, package)
    if not entry.is_file():
        raise DescriptionError(f"{label}: entry {entry} does not exist")

    if entry.name.endswith(".xacro"):
        text = run_xacro(entry, desc.get("xacro_args", {}), desc.get("env", {}), virtual_prefix(packages), search)
    else:
        text = entry.read_text(encoding="utf-8")

    isaac_text, ros_text, meshes = normalize_meshes(text, entry.parent, root, packages)
    links, joints, root_link = parse_structure(isaac_text, label)
    return ResolvedDescription(package=package, root=root, entry=entry, urdf_text=isaac_text, ros_urdf_text=ros_text,
                               packages=packages, meshes=meshes, links=links, joints=joints, root_link=root_link,
                               content_hash=_content_hash(isaac_text, meshes))
