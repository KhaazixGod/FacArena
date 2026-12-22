"""Resolver on the description folders this arena is meant to import (skipped where absent)."""
import re
import shutil
from pathlib import Path

import pytest

from fac_arena_core.description import resolve
from fac_arena_core.errors import DescriptionError

HOME = Path.home() / "Projects"
needs_xacro = pytest.mark.skipif(shutil.which("xacro") is None, reason="xacro not on PATH (source ROS 2)")


def _need(path: Path):
    if not path.exists():
        pytest.skip(f"{path} not on this machine")
    return str(path)


@needs_xacro
def test_ridgeback_xacro_with_env_enabled_laser():
    path = _need(HOME / "openarm_ridgeback_ws/src/ridgeback_description")
    plain = resolve({"path": path})
    laser = resolve({"path": path, "env": {"RIDGEBACK_FRONT_HOKUYO_LASER": "1"}})
    assert plain.entry.name == "ridgeback.urdf.xacro"  # auto-detected among four xacro/urdf files
    assert "front_laser" not in plain.links and "front_laser" in laser.links
    assert laser.root_link == "base_link"
    assert all(m.is_absolute() and m.exists() for m in laser.meshes)
    assert "package://" not in laser.urdf_text and "file:///" in laser.ros_urdf_text


@needs_xacro
def test_cross_package_description():
    path = _need(HOME / "openarm_ridgeback_ws/src/openarm_ridgeback_description")
    r = resolve({"path": path})
    assert {"openarm_description", "ridgeback_description"} <= set(r.packages)
    assert len(r.links) > 50


def test_plain_urdf_with_package_uris():
    r = resolve({"path": _need(HOME / "so101_env/src/so101_description"), "entry": "urdf/so101.urdf"})
    movable = {j["name"] for j in r.joints if j["type"] != "fixed"}
    assert {"joint_1", "joint_5", "gripper_joint"} <= movable


@needs_xacro
def test_catkin_package_with_package_meshes_uris():
    r = resolve({"path": _need(HOME / "isaacsim-env-test/agvs/agvs_description")})
    assert all(m.exists() for m in r.meshes)
    # gazebo <plugin filename="lib...so"> must not be treated as a mesh
    assert re.search(r'<plugin[^>]*filename="lib', r.urdf_text)


def test_ros1_package_with_relative_meshes():
    r = resolve({"path": _need(HOME / "isaacsim-env-test/ridgeback/ridgeback_description"),
                 "entry": "urdf/ridgeback.urdf"})
    assert all(m.exists() for m in r.meshes)


@needs_xacro
def test_missing_package_is_named(tmp_path):
    pkg = tmp_path / "demo_description"
    (pkg / "urdf").mkdir(parents=True)
    (pkg / "package.xml").write_text("<package format='3'><name>demo_description</name></package>")
    (pkg / "urdf" / "demo.urdf.xacro").write_text(
        '<?xml version="1.0"?><robot name="demo" xmlns:xacro="http://www.ros.org/wiki/xacro">'
        '<xacro:include filename="$(find zed_description)/urdf/zed_macro.urdf.xacro"/><link name="base_link"/></robot>')
    with pytest.raises(DescriptionError, match=r"package 'zed_description' not found.*search_paths"):
        resolve({"path": str(pkg)})


def test_missing_mesh_is_reported(tmp_path):
    pkg = tmp_path / "demo_description"
    (pkg / "urdf").mkdir(parents=True)
    (pkg / "urdf" / "demo.urdf").write_text(
        '<robot name="demo"><link name="base_link"><visual><geometry>'
        '<mesh filename="../meshes/missing.stl"/></geometry></visual></link></robot>')
    with pytest.raises(DescriptionError, match="missing mesh file"):
        resolve({"path": str(pkg)})


def test_ambiguous_entry_asks_for_one(tmp_path):
    pkg = tmp_path / "thing"
    (pkg / "urdf").mkdir(parents=True)
    for name in ("a.urdf", "b.urdf"):
        (pkg / "urdf" / name).write_text('<robot name="x"><link name="l"/></robot>')
    with pytest.raises(DescriptionError, match="set description.entry"):
        resolve({"path": str(pkg)})
