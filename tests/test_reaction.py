"""Reaction: the named skills, stop, time_limit, and what stops the robot when a link is lost."""

from __future__ import annotations

import asyncio
from collections.abc import AsyncIterator
from typing import Any

import pytest

from openrois_adapter_rosbridge.components import Pose, RosbridgeNavigation, RosbridgeReaction
from openrois_adapter_rosbridge.components.goals import Heartbeat
from openrois_adapter_rosbridge.components.reaction import Skill, holds, moveit_skill
from openrois_adapter_rosbridge.simulated_robot import SimulatedRobot
from tests.conftest import Host, Hosting, connection_to, wait_for

UP = moveit_skill(
    "/move_group",
    "moveit_msgs/action/MoveGroup",
    group="manipulator",
    joints={"shoulder": 0.5, "elbow": -1.0},
    velocity_scaling=0.3,
    acceleration_scaling=0.2,
)
SKILLS = {"move_up": UP, "open": Skill("/gripper", "pkg/action/Grip", {"width": 0.1})}


@pytest.fixture
async def robot() -> AsyncIterator[SimulatedRobot]:
    """A simulated robot whose skills succeed, with an impatient watchdog."""
    async with SimulatedRobot(
        speed=10.0, skills=["/move_group", "/gripper"], watchdog_timeout=0.5
    ) as simulated:
        simulated.skill_result = {"error_code": {"val": 1}}
        yield simulated


async def reaction(host: Hosting, robot: SimulatedRobot, **settings: Any) -> Host:
    component = RosbridgeReaction(connection_to(robot), skills=SKILLS, **settings)
    hosted = await host({"reaction": component})
    await hosted.ready("reaction")
    return hosted


async def start_long(hosted: Host, robot: SimulatedRobot) -> str:
    """Start a skill that never ends by itself, and return once the robot moves."""
    robot.skill_seconds = 1000.0
    assert await hosted.set("reaction", reaction_ref="move_up") == "OK"
    command_id = await hosted.execute("reaction", "start")
    await wait_for(lambda: robot.moving)
    return command_id


@pytest.mark.parametrize(
    ("message", "expected", "is_held"),
    [
        ({"a": 1, "b": {"c": 2, "d": 3}}, {"b": {"c": 2}}, True),
        ({"a": 1}, {}, True),
        ({"a": 1}, {"a": 2}, False),
        ({"a": 1}, {"a": {"b": 1}}, False),
        ({}, {"a": 1}, False),
    ],
)
def test_holds(message: object, expected: object, is_held: bool) -> None:
    assert holds(message, expected) is is_held


async def test_lists_and_runs_the_skills(host: Hosting, robot: SimulatedRobot) -> None:
    hosted = await reaction(host, robot)
    answer = await hosted.query("reaction", "available_reactions")
    assert "move_up" in answer["available_reactions"] and "open" in answer["available_reactions"]
    for name in SKILLS:
        assert await hosted.set("reaction", reaction_ref=name) == "OK"
        assert await hosted.run("reaction", "start") == "OK"
    [(arm, goal), (gripper, width)] = robot.skill_goals
    assert arm == "/move_group" and (gripper, width) == ("/gripper", {"width": 0.1})
    request = goal["request"]
    assert request["group_name"] == "manipulator"
    assert request["max_velocity_scaling_factor"] == 0.3
    assert request["max_acceleration_scaling_factor"] == 0.2
    [constraints] = request["goal_constraints"]
    assert {c["joint_name"]: c["position"] for c in constraints["joint_constraints"]} == {
        "shoulder": 0.5,
        "elbow": -1.0,
    }
    await asyncio.sleep(robot.watchdog_timeout + 0.2)
    assert robot.watchdog_cancels == 0


async def test_refuses_an_unknown_skill(host: Hosting, robot: SimulatedRobot) -> None:
    hosted = await reaction(host, robot)
    assert await hosted.set("reaction", reaction_ref="fly") == "BAD_PARAMETER"
    assert await hosted.run("reaction", "start") == "ERROR"
    assert robot.skill_goals == []


async def test_a_result_that_tells_a_failure_fails(host: Hosting, robot: SimulatedRobot) -> None:
    hosted = await reaction(host, robot)
    robot.skill_result = {"error_code": {"val": -4}}
    await hosted.set("reaction", reaction_ref="move_up")
    assert await hosted.run("reaction", "start") == "ERROR"


async def test_refuses_to_move_without_a_watchdog(host: Hosting, robot: SimulatedRobot) -> None:
    robot.watchdog = False
    hosted = await reaction(host, robot)
    await hosted.set("reaction", reaction_ref="move_up")
    assert await hosted.run("reaction", "start") == "ERROR"
    assert robot.skill_goals == []


async def test_stop_ends_the_skill(host: Hosting, robot: SimulatedRobot) -> None:
    hosted = await reaction(host, robot)
    command_id = await start_long(hosted, robot)
    assert await hosted.run("reaction", "stop") == "OK"
    assert not robot.moving
    assert await hosted.completed(command_id) == "ABORT"
    assert robot.watchdog_cancels == 0


async def test_a_new_start_ends_the_skill_before_it(host: Hosting, robot: SimulatedRobot) -> None:
    hosted = await reaction(host, robot)
    command_id = await start_long(hosted, robot)
    robot.skill_seconds = 0.1
    assert await hosted.run("reaction", "start") == "OK"
    assert await hosted.completed(command_id) == "ABORT"
    assert len(robot.skill_goals) == 2


async def test_time_limit_ends_the_skill(host: Hosting, robot: SimulatedRobot) -> None:
    hosted = await reaction(host, robot, time_limit=0.3)
    command_id = await start_long(hosted, robot)
    assert await hosted.completed(command_id) == "TIMEOUT"
    assert not robot.moving


async def test_the_watchdog_ends_the_skill_when_rosbridge_goes_away(
    host: Hosting, robot: SimulatedRobot
) -> None:
    hosted = await reaction(host, robot)
    command_id = await start_long(hosted, robot)
    await robot.stop_rosbridge()
    assert await hosted.completed(command_id) == "ERROR"
    await wait_for(lambda: not robot.moving)
    assert robot.watchdog_cancels == 1


async def test_the_end_of_a_skill_keeps_the_heartbeat_of_a_drive(host: Hosting) -> None:
    """Both components share one heartbeat, whose last word would leave the other unwatched."""
    async with SimulatedRobot(skills=["/gripper"], watchdog_timeout=0.5) as robot:
        connection = connection_to(robot)
        heartbeat = Heartbeat(connection)
        hosted = await host(
            {
                "navigation": RosbridgeNavigation(
                    connection, places={"far": Pose(1000.0, 0.0, 0.0)}, heartbeat=heartbeat
                ),
                "reaction": RosbridgeReaction(connection, skills=SKILLS, heartbeat=heartbeat),
            }
        )
        await hosted.ready("navigation")
        await hosted.set("navigation", target_positions=["far"])
        await hosted.execute("navigation", "start")
        await wait_for(lambda: robot.moving)
        await hosted.set("reaction", reaction_ref="open")
        assert await hosted.run("reaction", "start") == "OK"
        await robot.stop_rosbridge()
        await wait_for(lambda: robot.watchdog_cancels == 1)
