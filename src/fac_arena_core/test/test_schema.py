from pathlib import Path

import pytest
import yaml

from fac_arena_core.schema_tools import apply_defaults, validate

REPO = Path(__file__).resolve().parents[3]
SCENARIOS = sorted((REPO / "src/fac_arena_scenarios/scenarios").glob("*/scenario.yaml"))
ROBOT_FILES = sorted((REPO / "src/fac_arena_scenarios/scenarios").glob("*/robots.yaml"))
PROFILES = sorted((REPO / "src/fac_arena_robots/profiles").glob("*.yaml"))


@pytest.mark.parametrize("path", SCENARIOS, ids=lambda p: p.parent.name)
def test_shipped_scenarios_are_valid(path):
    assert validate(yaml.safe_load(path.read_text()), "scenario.schema.json", path.name) == []


@pytest.mark.parametrize("path", ROBOT_FILES, ids=lambda p: p.parent.name)
def test_shipped_robot_files_are_valid(path):
    assert validate(yaml.safe_load(path.read_text()), "robots.schema.json", path.name) == []


@pytest.mark.parametrize("path", PROFILES, ids=lambda p: p.stem)
def test_shipped_profiles_are_valid(path):
    assert validate(yaml.safe_load(path.read_text()), "profile.schema.json", path.name) == []


def test_pose_needs_exactly_one_heading_and_one_source():
    robots = {"robots": [{"name": "a", "profile": "x", "pose": {"x": 0, "y": 0, "yaw": 1, "yaw_deg": 2}},
                         {"name": "b", "profile": "x", "pose": {"x": 0, "y": 0}, "spawn_point": "s"},
                         {"name": "c", "pose": {"x": 0, "y": 0}}]}
    errors = validate(robots, "robots.schema.json", "r.yaml")
    assert any("robots[0].pose: give yaw (rad) or yaw_deg, not both" in e for e in errors)
    assert any("robots[1]: give only one of pose, spawn_point" in e for e in errors)
    assert any("robots[2]: needs at least one of: profile, description" in e for e in errors)


def test_defaults_follow_the_sensor_type():
    profile = {"description": {"path": "/x"}, "base": {"type": "mecanum"},
               "sensors": [{"type": "lidar_2d", "link": "laser"}, {"type": "imu", "link": "imu_link"}]}
    apply_defaults(profile, "profile.schema.json")
    lidar, imu = profile["sensors"]
    assert (lidar["engine"], lidar["hz"], lidar["topic"], lidar["rays"]) == ("raycast", 10, "scan", 270)
    assert (imu["topic"], imu["name"]) == ("imu", "imu") and "engine" not in imu
    assert profile["base"]["drive"] == "kinematic" and profile["import"]["fix_base"] is False
