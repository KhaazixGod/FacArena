"""Run the core tests against the source tree, with a private cache."""
import os
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]


@pytest.fixture(autouse=True, scope="session")
def _arena_env(tmp_path_factory):
    old = {k: os.environ.get(k) for k in ("FAC_ARENA_ROOT", "FAC_ARENA_CACHE", "FAC_ARENA_PATH")}
    os.environ["FAC_ARENA_ROOT"] = str(REPO)
    os.environ["FAC_ARENA_CACHE"] = str(tmp_path_factory.mktemp("cache"))
    os.environ.pop("FAC_ARENA_PATH", None)
    yield
    for k, v in old.items():
        if v is None:
            os.environ.pop(k, None)
        else:
            os.environ[k] = v


@pytest.fixture
def robots_file(tmp_path):
    """Write a robots.yaml with the given entries and return its path."""
    import yaml

    def write(robots):
        path = tmp_path / "robots.yaml"
        path.write_text(yaml.safe_dump({"robots": robots}), encoding="utf-8")
        return str(path)

    return write
