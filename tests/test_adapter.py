"""The settings and the command of the adapter."""

from __future__ import annotations

import asyncio
import subprocess
import sys
from pathlib import Path

import pytest
from openrois.engine import Engine
from openrois.engine.config import ConfigError
from websockets.asyncio.server import ServerConnection, serve

from openrois_adapter_rosbridge import RosbridgeConfig, build_engine, load_config
from openrois_adapter_rosbridge.cli import GatewayClient
from openrois_adapter_rosbridge.components import Pose, RosbridgeSystemInformation
from openrois_adapter_rosbridge.components.connection import parse_address
from openrois_adapter_rosbridge.components.navigation import fill_goal
from openrois_adapter_rosbridge.simulated_robot import SimulatedRobot
from tests.conftest import Hosting
from tests.test_navigation import drive_far

ROOT = Path(__file__).parent.parent
SPEED = "velocity_scaling: 1, acceleration_scaling: 1"
TWO_ARMS = "{left: {up: {a: 1}}, right: {up: {b: 1}}}"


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


def test_the_file_of_the_kachaka() -> None:
    config = load_config(["--config", str(ROOT / "robots" / "kachaka-ros2.yaml")], {})
    assert config.engine_id == "kachaka" and config.navigation is not None
    assert fill_goal(config.navigation.goal, Pose(1.0, 2.0, 3.0), "map") == {
        "kachaka_command": {
            "command_type": 13,
            "move_to_pose_command_x": 1.0,
            "move_to_pose_command_y": 2.0,
            "move_to_pose_command_yaw": 3.0,
        }
    }


def test_the_file_of_the_turtlebot3() -> None:
    config = load_config(["--config", str(ROOT / "robots" / "turtlebot3-ros2.yaml")], {})
    assert config.engine_id == "turtlebot3" and config.navigation is not None
    assert config.navigation.poses()["east"] == Pose(0.5, 0.5, 0.0)


def test_the_actions_of_each_version_of_ros(tmp_path: Path) -> None:
    sections = (
        f"navigation: {{}}\nreaction:\n  moveit: {{{SPEED}, poses: {{arm: {{up: {{a: 1}}}}}}}}\n"
    )
    found = []
    for version in (1, 2):
        config = load(tmp_path, f"engine_id: robot\nros_version: {version}\n{sections}")
        assert config.navigation is not None and config.reaction is not None
        up = config.reaction.skills()["up"]
        found += [config.navigation.action, next(iter(config.navigation.goal)), up.action]
        assert len(list(build_engine(config).local_components())) == 3
    assert found == ["/move_base", "target_pose", "/move_group"] + [
        "/navigate_to_pose",
        "pose",
        "/move_group",
    ]


@pytest.mark.parametrize("path", sorted((ROOT / "robots").iterdir()), ids=lambda path: path.stem)
def test_every_file_of_a_robot(path: Path) -> None:
    config = load_config(["--config", str(path)], {})
    assert path.stem.endswith(f"-ros{config.ros_version}")
    assert build_engine(config).local_components()


@pytest.mark.parametrize(
    "text",
    [
        "engine_id: robot\nrobot_address: http://robot\n",
        "engine_id: robot\nnavigation:\n  places:\n    home: 1,2\n",
        "engine_id: robot\nnavigation:\n  action: navigate_to_pose\n",
        "engine_id: robot\nnavigation:\n  speed: 3\n",
        "engine_id: robot\nnavigation:\n  action_type: NavigateToPose\n",
        "engine_id: robot\nnavigation:\n  goal: {x: $x, y: $y}\n",
        "engine_id: robot\nnavigation:\n  goal: {x: $x, theta: $theta}\n",
        "engine_id: robot\nnavigation:\n  goal: {x: $x, y: $y, theta: $yaw}\n",
        "engine_id: robot\nnavigation:\n  goal: {x: $x, y: $y, z: $qz}\n",
        "engine_id: robot\nros_version: 3\n",
        "engine_id: robot\nros_version: 1\nnavigation:\n  action_type: a/action/B\n",
        "engine_id: robot\nnavigation:\n  action_type: a/BAction\n",
        "engine_id: robot\nreaction: {}\n",
        f"engine_id: robot\nreaction:\n  moveit: {{{SPEED}, poses: {{arm: {{up: {{}}}}}}}}\n",
        "engine_id: robot\nreaction:\n  moveit: {poses: {arm: {up: {elbow: 1}}}}\n",
        f"engine_id: robot\nreaction:\n  moveit: {{{SPEED}, poses: {TWO_ARMS}}}\n",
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


async def test_notices_a_gateway_gone_silent() -> None:
    """A gateway whose machine lost its power answers no ping and closes no connection."""

    async def go_silent(connection: ServerConnection) -> None:
        connection.transport.pause_reading()
        await asyncio.sleep(10)

    async with serve(go_silent, "127.0.0.1", 0, ping_interval=None, close_timeout=0) as server:
        port = next(iter(server.sockets)).getsockname()[1]
        client = GatewayClient(Engine("robot"), f"ws://127.0.0.1:{port}", lost_after=0.4)
        connection = await client._connect()
        async with asyncio.timeout(3.0):
            await connection.wait_closed()


async def test_a_gateway_lost_during_a_suspension_leaves_the_robot_ready(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    """OpenRoIS keeps the suspension of a start that ended with its connection."""

    async def go_away(connection: ServerConnection) -> None:
        await connection.close()

    hosted, _ = await drive_far(host, simulated_robot)
    assert await hosted.run("navigation", "suspend") == "OK"
    assert hosted.session is not None
    await hosted.engine.close_session(hosted.session)
    async with serve(go_away, "127.0.0.1", 0) as server:
        port = next(iter(server.sockets)).getsockname()[1]
        client = GatewayClient(hosted.engine, f"ws://127.0.0.1:{port}", lost_after=1.0)
        await client._serve(await client._connect())
    await hosted.connect()
    await hosted.set("navigation", target_positions=["east"])
    simulated_robot.pose = (0.0, 0.0, 0.0)
    assert await hosted.run("navigation", "start") == "OK"
