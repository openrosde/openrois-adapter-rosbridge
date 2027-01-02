"""A robot of ROS 1, whose ``rosbridge`` knows no actions: the same commands, over topics."""

from __future__ import annotations

import asyncio
from collections.abc import AsyncIterator

import pytest

from openrois_adapter_rosbridge.components import (
    Pose,
    RosbridgeNavigation,
    RosbridgeReaction,
    RosbridgeSystemInformation,
)
from openrois_adapter_rosbridge.components import connection as connection_module
from openrois_adapter_rosbridge.components.navigation import MOVE_BASE_GOAL
from openrois_adapter_rosbridge.components.reaction import Skill
from openrois_adapter_rosbridge.simulated_robot import SimulatedRobot
from tests.conftest import Host, Hosting, connection_to, wait_for
from tests.test_system_information import first_position


@pytest.fixture
async def robot() -> AsyncIterator[SimulatedRobot]:
    """A simulated robot of ROS 1, fast and with an impatient watchdog."""
    async with SimulatedRobot(
        speed=10.0, action="/move_base", skills=["/arm"], ros_version=1, watchdog_timeout=0.5
    ) as simulated:
        yield simulated


async def navigation(host: Hosting, robot: SimulatedRobot) -> Host:
    component = RosbridgeNavigation(
        connection_to(robot, ros_version=1),
        action="/move_base",
        action_type="move_base_msgs/MoveBaseAction",
        goal=MOVE_BASE_GOAL,
        places={"east": Pose(1.0, 0.5, 1.0)},
    )
    hosted = await host({"navigation": component})
    await hosted.ready("navigation")
    # The status of the action comes a moment after the connection.
    await asyncio.sleep(0.2)
    return hosted


async def test_drives_to_a_place(host: Hosting, robot: SimulatedRobot) -> None:
    hosted = await navigation(host, robot)
    assert await hosted.set("navigation", target_positions=["east"]) == "OK"
    assert await hosted.run("navigation", "start") == "OK"
    assert robot.goals == [pytest.approx((1.0, 0.5, 1.0))]
    await asyncio.sleep(robot.watchdog_timeout + 0.2)
    assert robot.watchdog_cancels == 0


@pytest.mark.parametrize("transform_type", ["tf2_msgs/TFMessage", "tf/tfMessage"])
async def test_reads_the_pose_under_both_names_of_its_type(
    host: Hosting, robot: SimulatedRobot, transform_type: str
) -> None:
    robot.transform_type = transform_type
    component = RosbridgeSystemInformation(connection_to(robot, ros_version=1))
    hosted = await host({"info": component})
    assert await first_position(hosted) == pytest.approx((0.0, 0.0, 0.0), abs=1e-3)


async def test_stop_ends_the_drive(host: Hosting, robot: SimulatedRobot) -> None:
    hosted = await navigation(host, robot)
    await hosted.set("navigation", target_positions=["1000,0,0"])
    command_id = await hosted.execute("navigation", "start")
    await wait_for(lambda: robot.moving)
    assert await hosted.run("navigation", "stop") == "OK"
    assert await hosted.completed(command_id) == "ABORT"
    assert not robot.moving and robot.cancels >= 1 and robot.watchdog_cancels == 0


async def test_a_drive_that_the_robot_gives_up_fails(host: Hosting, robot: SimulatedRobot) -> None:
    hosted = await navigation(host, robot)
    robot.aborts_goals = True
    await hosted.set("navigation", target_positions=["east"])
    assert await hosted.run("navigation", "start") == "ERROR"
    await wait_for(lambda: robot.watchdog_cancels == 1)


async def test_refuses_to_drive_without_a_watchdog(host: Hosting, robot: SimulatedRobot) -> None:
    robot.watchdog = False
    hosted = await navigation(host, robot)
    await hosted.set("navigation", target_positions=["east"])
    assert await hosted.run("navigation", "start") == "ERROR"
    assert robot.goals == []


async def test_refuses_to_drive_without_the_server_of_the_action(
    host: Hosting, robot: SimulatedRobot
) -> None:
    robot.serves_actions = False
    hosted = await navigation(host, robot)
    await hosted.set("navigation", target_positions=["east"])
    assert await hosted.run("navigation", "start") == "ERROR"
    assert robot.goals == []


async def test_gives_up_a_drive_whose_server_died(
    host: Hosting, robot: SimulatedRobot, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(connection_module, "_SERVER_LOST_AFTER", 0.5)
    hosted = await navigation(host, robot)
    await hosted.set("navigation", target_positions=["1000,0,0"])
    command_id = await hosted.execute("navigation", "start")
    await wait_for(lambda: robot.moving)
    robot.serves_actions = False
    assert await hosted.completed(command_id) == "ERROR"
    # The heartbeat ended with no last word, so the watchdog cancels what may still run.
    await wait_for(lambda: robot.watchdog_cancels == 1)


async def test_the_watchdog_ends_a_drive_when_rosbridge_goes_away(
    host: Hosting, robot: SimulatedRobot
) -> None:
    hosted = await navigation(host, robot)
    await hosted.set("navigation", target_positions=["1000,0,0"])
    command_id = await hosted.execute("navigation", "start")
    await wait_for(lambda: robot.moving)
    await robot.stop_rosbridge()
    assert await hosted.completed(command_id) == "ERROR"
    await wait_for(lambda: not robot.moving)
    assert robot.watchdog_cancels == 1


async def test_runs_a_skill(host: Hosting, robot: SimulatedRobot) -> None:
    skill = Skill("/arm", "moveit_msgs/MoveGroupAction", {"request": 1}, {"error_code": {"val": 1}})
    component = RosbridgeReaction(connection_to(robot, ros_version=1), skills={"move_up": skill})
    hosted = await host({"reaction": component})
    await hosted.ready("reaction")
    await asyncio.sleep(0.2)
    await hosted.set("reaction", reaction_ref="move_up")
    robot.skill_result = {"error_code": {"val": 1}}
    assert await hosted.run("reaction", "start") == "OK"
    robot.skill_result = {"error_code": {"val": -4}}
    assert await hosted.run("reaction", "start") == "ERROR"
    assert robot.skill_goals == [("/arm", {"request": 1})] * 2
