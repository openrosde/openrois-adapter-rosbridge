"""The settings and the command of the adapter."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest
from openrois.engine.config import ConfigError

from openrois_adapter_rosbridge import RosbridgeConfig, build_engine, load_config
from openrois_adapter_rosbridge.components import Pose, RosbridgeSystemInformation
from openrois_adapter_rosbridge.components.connection import parse_address

ROOT = Path(__file__).parent.parent


def load(tmp_path: Path, text: str) -> RosbridgeConfig:
    path = tmp_path / "adapter.yaml"
    path.write_text(text)
    return load_config(["--config", str(path)], {})


@pytest.mark.parametrize(
    ("address", "url"),
    [
        ("127.0.0.1", "ws://127.0.0.1:9090"),
        ("robot.local:9091", "ws://robot.local:9091"),
        ("wss://robot.example/bridge", "wss://robot.example:9090/bridge"),
        ("[::1]:9090", "ws://[::1]:9090"),
    ],
)
def test_addresses(address: str, url: str) -> None:
    assert parse_address(address) == url


@pytest.mark.parametrize("address", ["", "http://robot", "ws://", "robot:0", "robot:port"])
def test_refuses_an_address(address: str) -> None:
    with pytest.raises(ValueError):
        parse_address(address)


def test_only_reads_without_a_navigation_section(tmp_path: Path) -> None:
    config = load(tmp_path, "engine_id: robot\n")
    assert config.navigation is None
    [only] = build_engine(config).local_components()
    assert isinstance(only, RosbridgeSystemInformation)


def test_the_file_of_the_kachaka_only_reads() -> None:
    config = load_config(["--config", str(ROOT / "robots" / "kachaka-ros2.yaml")], {})
    assert config.engine_id == "kachaka" and config.navigation is None


def test_the_file_of_the_turtlebot3() -> None:
    config = load_config(["--config", str(ROOT / "robots" / "turtlebot3-ros2.yaml")], {})
    assert config.engine_id == "turtlebot3" and config.navigation is not None
    assert config.navigation.poses()["east"] == Pose(4.0, 1.0, 0.0)


@pytest.mark.parametrize(
    "text",
    [
        "engine_id: robot\nrobot_address: http://robot\n",
        "engine_id: robot\nnavigation:\n  places:\n    home: 1,2\n",
        "engine_id: robot\nnavigation:\n  action: navigate_to_pose\n",
        "engine_id: robot\nnavigation:\n  speed: 3\n",
    ],
)
def test_refuses_a_setting(tmp_path: Path, text: str) -> None:
    with pytest.raises(ConfigError):
        load(tmp_path, text)


def test_help_and_a_wrong_file() -> None:
    command = [sys.executable, "-m", "openrois_adapter_rosbridge"]
    shown = subprocess.run([*command, "--help"], capture_output=True, text=True)
    assert shown.returncode == 0 and "rosbridge" in shown.stdout
    failed = subprocess.run([*command, "--config", "missing"], capture_output=True, text=True)
    assert failed.returncode == 2 and "missing" in failed.stderr
