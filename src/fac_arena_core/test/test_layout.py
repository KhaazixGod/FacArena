import math

import pytest
import yaml

from fac_arena_core import layout

SCENARIO = """\
# a comment that must survive
name: t
hall: {size: [20, 10]}
objects:
  - {name: crate, asset: "builtin:box", pose: {x: 1.0, y: 2.0}}   # trailing comment
  - name: rack
    asset: builtin:rack
    pose:
      x: 5.0
      y: 5.0
      yaw: 0.5
    params: {bays: 2}
  - {name: bins, asset: "builtin:box", pose: {x: 10.0, y: 1.0, yaw_deg: 90}, array: {count: [3, 1], step: [1.0, 0]}}
"""


def _objects():
    """What compile would make of SCENARIO (names, poses, source)."""
    out = [{"name": "crate", "pose": {"x": 1.0, "y": 2.0, "z": 0.0, "yaw": 0.0}, "source": {"index": 0, "element": None}},
           {"name": "rack", "pose": {"x": 5.0, "y": 5.0, "z": 0.0, "yaw": 0.5}, "source": {"index": 1, "element": None}}]
    for ix in range(3):  # yaw 90 deg: the grid's x steps run along world +y
        out.append({"name": f"bins_{ix}", "pose": {"x": 10.0, "y": 1.0 + ix, "z": 0.0, "yaw": math.pi / 2},
                    "source": {"index": 2, "element": [ix, 0]}})
    return out


def _current(objects, **moves):
    cur = {o["name"]: (o["pose"]["x"], o["pose"]["y"], o["pose"]["z"], o["pose"]["yaw"]) for o in objects}
    cur.update(moves)
    return cur


def test_nothing_moved_means_no_updates():
    objs = _objects()
    assert layout.pose_updates(objs, _current(objs)) == ({}, [])


def test_flow_pose_gets_new_numbers_and_a_heading_keeps_the_rest():
    objs = _objects()
    updates, problems = layout.pose_updates(objs, _current(objs, crate=(1.5, 2.25, 0.0, math.radians(30))))
    assert problems == [] and list(updates) == [0]
    out = layout.apply(SCENARIO, updates, {0: objs[0]["pose"]})
    assert "  - {name: crate, asset: \"builtin:box\", pose: {x: 1.5, y: 2.25, yaw_deg: 30.0}}   # trailing comment\n" in out
    assert out.startswith("# a comment that must survive\n")
    assert yaml.safe_load(out)["objects"][1] == yaml.safe_load(SCENARIO)["objects"][1]


def test_block_pose_keeps_its_unit_and_layout():
    objs = _objects()
    updates, _ = layout.pose_updates(objs, _current(objs, rack=(6.0, 5.0, 0.0, 0.75)))
    out = layout.apply(SCENARIO, updates, {1: objs[1]["pose"]})
    assert "    pose:\n      x: 6.0\n      y: 5.0\n      yaw: 0.75\n    params: {bays: 2}\n" in out


def test_raised_object_gets_z_in_a_block_pose():
    objs = _objects()
    updates, _ = layout.pose_updates(objs, _current(objs, rack=(5.0, 5.0, 0.4, 0.5)))
    out = layout.apply(SCENARIO, updates, {1: objs[1]["pose"]})
    assert "      yaw: 0.5\n      z: 0.4\n    params:" in out
    assert yaml.safe_load(out)["objects"][1]["pose"] == {"x": 5.0, "y": 5.0, "yaw": 0.5, "z": 0.4}


def test_array_moved_as_a_whole_updates_its_one_pose():
    objs = _objects()
    # the whole grid turned to yaw 0 about element 0 and slid 2 m along x
    moves = {f"bins_{ix}": (12.0 + ix, 1.0, 0.0, 0.0) for ix in range(3)}
    updates, problems = layout.pose_updates(objs, _current(objs, **moves))
    assert problems == [] and updates == {2: {"x": 12.0, "y": 1.0, "z": 0.0, "yaw": 0.0}}
    out = layout.apply(SCENARIO, updates, {2: objs[2]["pose"]})
    assert "pose: {x: 12.0, y: 1.0, yaw_deg: 0.0}, array: {count: [3, 1], step: [1.0, 0]}}" in out


def test_array_element_moved_alone_is_reported_not_exported():
    objs = _objects()
    updates, problems = layout.pose_updates(objs, _current(objs, bins_1=(10.5, 2.0, 0.0, math.pi / 2)))
    assert updates == {} and len(problems) == 1 and "bins_1" in problems[0]


def test_export_writes_the_file_and_a_backup(tmp_path):
    scen = tmp_path / "scenario.yaml"
    scen.write_text(SCENARIO)
    objs = _objects()
    res = layout.export(scen, objs, _current(objs, crate=(3.0, 4.0, 0.0, 0.0)), backup_dir=tmp_path / "run")
    assert res["updated"] == ["crate"] and res["problems"] == []
    assert (tmp_path / "run" / "scenario.yaml.before_export").read_text() == SCENARIO
    assert yaml.safe_load(scen.read_text())["objects"][0]["pose"] == {"x": 3.0, "y": 4.0}


def test_later_exports_keep_the_first_backup(tmp_path):
    scen = tmp_path / "scenario.yaml"
    scen.write_text(SCENARIO)
    objs = _objects()
    layout.export(scen, objs, _current(objs, crate=(3.0, 4.0, 0.0, 0.0)), backup_dir=tmp_path / "run")
    objs[0]["pose"] = {"x": 3.0, "y": 4.0, "z": 0.0, "yaw": 0.0}  # what the runner does after an export
    res = layout.export(scen, objs, _current(objs, crate=(5.0, 4.0, 0.0, 0.0)), backup_dir=tmp_path / "run")
    assert res["updated"] == ["crate"]
    assert yaml.safe_load(scen.read_text())["objects"][0]["pose"] == {"x": 5.0, "y": 4.0}
    assert (tmp_path / "run" / "scenario.yaml.before_export").read_text() == SCENARIO


def test_entry_without_a_pose_mapping_is_an_error():
    with pytest.raises(layout.LayoutError):
        layout.apply("objects:\n  - {name: a, asset: 'builtin:box', pose: 3}\n", {0: {"x": 1, "y": 1, "z": 0, "yaw": 0}})
