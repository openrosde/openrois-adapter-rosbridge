"""Navigation: targets, stop, suspend, time_limit, and what stops the robot when a link is lost."""

from __future__ import annotations

import asyncio
from pathlib import Path
from typing import Any

import pytest

from openrois_adapter_rosbridge import load_config
from openrois_adapter_rosbridge.components import Pose, RosbridgeNavigation
from openrois_adapter_rosbridge.components.navigation import parse_pose
from openrois_adapter_rosbridge.simulated_robot import SimulatedRobot
from tests.conftest import Host, Hosting, connection_to, wait_for

PLACES = {"home": Pose(0.0, 0.0, 0.0), "east": Pose(1.0, 0.5, 1.0)}
FAR = "1000,0,0"
ROOT = Path(__file__).parent.parent


async def navigation(host: Hosting, simulated: SimulatedRobot, **settings: Any) -> Host:
    component = RosbridgeNavigation(connection_to(simulated, **settings), places=PLACES)
    hosted = await host({"navigation": component})
    await hosted.ready("navigation")
    await hosted.subscribe("navigation", "reached_target")
    return hosted


async def drive_far(host: Hosting, simulated: SimulatedRobot, **settings: Any) -> tuple[Host, str]:
    """Send the robot far away, and return once it moves."""
    hosted = await navigation(host, simulated, **settings)
    assert await hosted.set("navigation", target_positions=[FAR]) == "OK"
    command_id = await hosted.execute("navigation", "start")
    await wait_for(lambda: simulated.moving)
    return hosted, command_id


async def assert_still(simulated: SimulatedRobot) -> None:
    pose = simulated.pose
    await asyncio.sleep(0.1)
    assert simulated.pose == pose and not simulated.moving


@pytest.mark.parametrize("text", ["", "1,2", "1,2,3,4", "a,b,c", "1,2,nan", "inf,0,0"])
def test_a_text_that_is_no_pose(text: str) -> None:
    assert parse_pose(text) is None


def test_a_pose_with_spaces() -> None:
    assert parse_pose(" 1.5, -2 ,3e-1") == Pose(1.5, -2.0, 0.3)


async def test_drives_to_a_place_then_to_a_pose(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted = await navigation(host, simulated_robot)
    assert await hosted.set("navigation", target_positions=["east", "2,0,-1.5"]) == "OK"
    assert await hosted.run("navigation", "start") == "OK"
    assert simulated_robot.goals == [
        pytest.approx((1.0, 0.5, 1.0)),
        pytest.approx((2.0, 0.0, -1.5)),
    ]
    await wait_for(lambda: len(hosted.events()) == 2)
    assert [(e["target"], e["is_final_target"]) for e in hosted.events()] == [
        ("east", "false"),
        ("2,0,-1.5", "true"),
    ]
    # The last word of the drive kept the watchdog quiet.
    await asyncio.sleep(simulated_robot.watchdog_timeout + 0.2)
    assert simulated_robot.watchdog_cancels == 0


async def test_drives_a_robot_without_nav2(host: Hosting) -> None:
    """The goal and the action of the settings of the Kachaka, which plans its own path."""
    settings = load_config(["--config", str(ROOT / "robots" / "kachaka-ros2.yaml")], {}).navigation
    assert settings is not None
    async with SimulatedRobot(speed=10.0, action=settings.action) as robot:
        component = RosbridgeNavigation(
            connection_to(robot),
            action=settings.action,
            action_type=settings.action_type,
            goal=settings.goal,
        )
        hosted = await host({"navigation": component})
        await hosted.ready("navigation")
        assert await hosted.set("navigation", target_positions=["1,0.5,-1"]) == "OK"
        assert await hosted.run("navigation", "start") == "OK"
        assert robot.goals == [(1.0, 0.5, -1.0)]


async def test_refuses_a_watchdog_of_another_action(host: Hosting) -> None:
    async with SimulatedRobot(speed=10.0, action="/another") as robot:
        hosted = await navigation(host, robot)
        assert await hosted.set("navigation", target_positions=["east"]) == "OK"
        assert await hosted.run("navigation", "start") == "ERROR"
        assert robot.goals == []


@pytest.mark.parametrize(
    "values",
    [
        {"target_positions": []},
        {"target_positions": ["nowhere"]},
        {"target_positions": ["east", "1,2"]},
        {"time_limit": -1},
        {"routing_policy": "scenic"},
    ],
)
async def test_refuses_a_bad_parameter(
    host: Hosting, simulated_robot: SimulatedRobot, values: dict[str, object]
) -> None:
    hosted = await navigation(host, simulated_robot)
    assert await hosted.set("navigation", **values) == "BAD_PARAMETER"


async def test_a_start_without_targets_fails(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted = await navigation(host, simulated_robot)
    assert await hosted.run("navigation", "start") == "ERROR"
    assert simulated_robot.goals == []


async def test_a_drive_that_the_robot_gives_up_fails(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted = await navigation(host, simulated_robot)
    simulated_robot.aborts_goals = True
    await hosted.set("navigation", target_positions=["east"])
    assert await hosted.run("navigation", "start") == "ERROR"
    # The robot may have aborted it for another goal, so the watchdog cancels every goal.
    await wait_for(lambda: simulated_robot.watchdog_cancels == 1)


async def test_the_watchdog_ends_the_first_drive_when_the_robot_refuses_the_second(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    """The bridge of the Kachaka refuses a goal while the robot still drives to another one."""
    hosted, first = await drive_far(host, simulated_robot)
    simulated_robot.refuses_a_second_goal = True
    simulated_robot.ignores_cancels = 1000
    await hosted.set("navigation", target_positions=["east"])
    second = await hosted.execute("navigation", "start")
    assert await hosted.completed(first) == "ABORT"
    assert await hosted.completed(second) == "ERROR"
    await wait_for(lambda: not simulated_robot.moving)
    assert simulated_robot.watchdog_cancels == 1 and len(simulated_robot.goals) == 1
    await assert_still(simulated_robot)


async def test_stop_ends_the_drive(host: Hosting, simulated_robot: SimulatedRobot) -> None:
    hosted, command_id = await drive_far(host, simulated_robot)
    assert await hosted.run("navigation", "stop") == "OK"
    assert await hosted.completed(command_id) == "ABORT"
    await assert_still(simulated_robot)


async def test_stop_repeats_a_cancel_that_got_lost(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted, command_id = await drive_far(host, simulated_robot, timeout=3.0)
    simulated_robot.ignores_cancels = 1
    assert await hosted.run("navigation", "stop") == "OK"
    assert await hosted.completed(command_id) == "ABORT"
    assert simulated_robot.watchdog_cancels == 0
    await assert_still(simulated_robot)


async def test_the_watchdog_ends_a_drive_that_ignores_stop(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted, command_id = await drive_far(host, simulated_robot)
    simulated_robot.ignores_cancels = 1000
    assert await hosted.run("navigation", "stop") == "ERROR"
    assert await hosted.completed(command_id) == "ABORT"
    await wait_for(lambda: not simulated_robot.moving)
    assert simulated_robot.watchdog_cancels == 1
    await assert_still(simulated_robot)


async def test_suspend_holds_the_drive_and_resume_continues_it(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted = await navigation(host, simulated_robot)
    simulated_robot.speed = 2.0
    await hosted.set("navigation", target_positions=["1,0,0"])
    command_id = await hosted.execute("navigation", "start")
    await wait_for(lambda: simulated_robot.moving)
    assert await hosted.run("navigation", "suspend") == "OK"
    await assert_still(simulated_robot)
    assert await hosted.run("navigation", "resume") == "OK"
    assert await hosted.completed(command_id) == "OK"
    assert len(simulated_robot.goals) == 2 and simulated_robot.pose == (1.0, 0.0, 0.0)


async def test_stop_while_suspended_ends_the_start(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted, command_id = await drive_far(host, simulated_robot)
    await hosted.run("navigation", "suspend")
    assert await hosted.run("navigation", "stop") == "OK"
    assert await hosted.completed(command_id) == "ABORT"
    await assert_still(simulated_robot)


async def test_a_suspend_that_the_robot_ignores_ends_the_start(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    """A new goal would keep up the heartbeat, and the watchdog would never stop the robot."""
    hosted, command_id = await drive_far(host, simulated_robot)
    simulated_robot.ignores_cancels = 1000
    assert await hosted.run("navigation", "suspend") == "ERROR"
    assert await hosted.completed(command_id) == "ERROR"
    await wait_for(lambda: not simulated_robot.moving)
    assert simulated_robot.watchdog_cancels == 1 and len(simulated_robot.goals) == 1
    await assert_still(simulated_robot)


@pytest.mark.parametrize("targets", [["1,0,0"], ["1,0,0", "east"]])
async def test_a_target_reached_during_a_suspend_is_reported_on_resume(
    host: Hosting, simulated_robot: SimulatedRobot, targets: list[str]
) -> None:
    """The engine drops the events of a suspended component."""
    hosted = await navigation(host, simulated_robot, timeout=3.0)
    simulated_robot.speed = 2.0
    simulated_robot.ignores_cancels = 1000  # The robot arrives before it takes the cancel.
    await hosted.set("navigation", target_positions=targets)
    command_id = await hosted.execute("navigation", "start")
    await wait_for(lambda: simulated_robot.moving)
    assert await hosted.run("navigation", "suspend") == "OK"
    assert simulated_robot.pose == (1.0, 0.0, 0.0)
    await asyncio.sleep(0.1)
    assert len(simulated_robot.goals) == 1 and hosted.events() == []
    assert await hosted.run("navigation", "resume") == "OK"
    assert await hosted.completed(command_id) == "OK"
    assert [e["target"] for e in hosted.events()] == targets


async def test_a_stop_during_a_suspend_that_the_robot_ignores_fails_too(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted, command_id = await drive_far(host, simulated_robot)
    simulated_robot.ignores_cancels = 1000
    suspend = await hosted.execute("navigation", "suspend")
    await asyncio.sleep(0.2)
    assert await hosted.run("navigation", "stop") == "ERROR"
    assert await hosted.completed(suspend) == "ERROR"
    assert await hosted.completed(command_id) == "ABORT"
    await wait_for(lambda: not simulated_robot.moving)
    await assert_still(simulated_robot)


async def test_a_time_limit_that_passes_during_a_suspend_leaves_no_suspension(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted, _ = await drive_far(host, simulated_robot, timeout=3.0)
    await hosted.run("navigation", "stop")
    await hosted.set("navigation", time_limit=1)
    command_id = await hosted.execute("navigation", "start")
    await wait_for(lambda: simulated_robot.moving)
    await asyncio.sleep(0.7)
    simulated_robot.ignores_cancels = 1  # The robot stops after the limit.
    assert await hosted.run("navigation", "suspend") == "ERROR"
    assert await hosted.completed(command_id) == "TIMEOUT"
    await hosted.set("navigation", target_positions=["east"], time_limit=0)
    simulated_robot.pose = (0.0, 0.0, 0.0)
    assert await hosted.run("navigation", "start") == "OK"


async def test_a_suspend_before_the_robot_moves_holds_the_start(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    """The suspend comes while the robot is asked about its watchdog."""
    hosted = await navigation(host, simulated_robot)
    simulated_robot.service_delay = 0.3
    await hosted.set("navigation", target_positions=["east"])
    command_id = await hosted.execute("navigation", "start")
    await asyncio.sleep(0.1)
    assert await hosted.run("navigation", "suspend") == "OK"
    await asyncio.sleep(0.5)
    assert simulated_robot.goals == []
    assert await hosted.run("navigation", "resume") == "OK"
    assert await hosted.completed(command_id) == "OK"


async def test_a_suspend_while_a_start_replaces_another_holds_the_new_one(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted, first = await drive_far(host, simulated_robot, timeout=3.0)
    simulated_robot.ignores_cancels = 1
    await hosted.set("navigation", target_positions=["east"])
    second = await hosted.execute("navigation", "start")
    await asyncio.sleep(0.1)
    assert await hosted.run("navigation", "suspend") == "OK"
    assert await hosted.completed(first) == "ABORT"
    await asyncio.sleep(0.5)
    assert len(simulated_robot.goals) == 1
    await assert_still(simulated_robot)
    assert await hosted.run("navigation", "resume") == "OK"
    assert await hosted.completed(second) == "OK"


async def test_a_suspended_start_asks_for_the_watchdog_again_on_resume(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    """The engine never lifts the suspension of a start that failed."""
    hosted = await navigation(host, simulated_robot)
    simulated_robot.service_delay = 0.3
    simulated_robot.watchdog = False
    await hosted.set("navigation", target_positions=["east"])
    command_id = await hosted.execute("navigation", "start")
    await asyncio.sleep(0.1)
    assert await hosted.run("navigation", "suspend") == "OK"
    await asyncio.sleep(0.5)
    simulated_robot.watchdog = True
    assert await hosted.run("navigation", "resume") == "OK"
    assert await hosted.completed(command_id) == "OK"


async def test_time_limit_ends_the_drive(host: Hosting, simulated_robot: SimulatedRobot) -> None:
    hosted = await navigation(host, simulated_robot)
    await hosted.set("navigation", target_positions=[FAR], time_limit=1)
    assert await hosted.run("navigation", "start") == "TIMEOUT"
    await assert_still(simulated_robot)


# -- Lost links ----------------------------------------------------------------------------


async def test_refuses_to_drive_without_a_watchdog(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    simulated_robot.watchdog = False
    hosted = await navigation(host, simulated_robot)
    await hosted.set("navigation", target_positions=["east"])
    assert await hosted.run("navigation", "start") == "ERROR"
    assert simulated_robot.goals == []


async def test_ends_a_tour_when_the_watchdog_is_gone(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted = await navigation(host, simulated_robot)
    simulated_robot.speed = 2.0
    await hosted.set("navigation", target_positions=["east", "home"])
    command_id = await hosted.execute("navigation", "start")
    await wait_for(lambda: simulated_robot.moving)
    simulated_robot.watchdog = False
    assert await hosted.completed(command_id) == "ERROR"
    assert len(simulated_robot.goals) == 1


async def test_refuses_to_drive_when_the_robot_does_not_tell(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    simulated_robot.answers_services = False
    hosted = await navigation(host, simulated_robot, timeout=0.2)
    await hosted.set("navigation", target_positions=["east"])
    assert await hosted.run("navigation", "start") == "ERROR"
    assert simulated_robot.goals == []


async def test_the_robot_stops_when_rosbridge_goes_away(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted, command_id = await drive_far(host, simulated_robot)
    await simulated_robot.stop_rosbridge()
    assert await hosted.completed(command_id) == "ERROR"
    await wait_for(lambda: not simulated_robot.moving)
    assert simulated_robot.watchdog_cancels == 1
    await assert_still(simulated_robot)


@pytest.mark.parametrize(("command", "status"), [("stop", "ABORT"), ("suspend", "ERROR")])
async def test_a_command_that_loses_rosbridge_fails(
    host: Hosting, simulated_robot: SimulatedRobot, command: str, status: str
) -> None:
    """The robot still drives, since no cancel reached it, until its watchdog stops it."""
    hosted, command_id = await drive_far(host, simulated_robot, timeout=3.0)
    simulated_robot.ignores_cancels = 1000
    halt = await hosted.execute("navigation", command)
    await asyncio.sleep(0.1)
    await simulated_robot.stop_rosbridge()
    assert await hosted.completed(halt) == "ERROR"
    assert await hosted.completed(command_id) == status
    await wait_for(lambda: not simulated_robot.moving)
    assert simulated_robot.watchdog_cancels == 1 and len(simulated_robot.goals) == 1
    await assert_still(simulated_robot)


async def test_the_robot_stops_when_the_client_goes_away(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    """The engine ends the session of a gateway that it loses the same way."""
    hosted, _ = await drive_far(host, simulated_robot)
    assert hosted.session is not None
    await hosted.engine.close_session(hosted.session)
    await wait_for(lambda: not simulated_robot.moving)
    assert simulated_robot.cancels and simulated_robot.watchdog_cancels == 0
    await assert_still(simulated_robot)


async def test_the_robot_stops_when_the_adapter_stops(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted, _ = await drive_far(host, simulated_robot)
    await hosted.engine.stop()
    await wait_for(lambda: not simulated_robot.moving)
    await assert_still(simulated_robot)


async def test_drives_again_once_rosbridge_is_back(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted, command_id = await drive_far(host, simulated_robot)
    await simulated_robot.stop_rosbridge()
    assert await hosted.completed(command_id) == "ERROR"
    await wait_for(lambda: not simulated_robot.moving)
    await simulated_robot.start()
    await hosted.ready("navigation")
    await hosted.set("navigation", target_positions=["home"])
    assert await hosted.run("navigation", "start") == "OK"
    assert simulated_robot.pose == (0.0, 0.0, 0.0)
