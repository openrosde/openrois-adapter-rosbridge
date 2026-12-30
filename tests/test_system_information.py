"""SystemInformation: the pose of the robot, and what it reports when the pose is missing."""

from __future__ import annotations

import asyncio
import math
from datetime import UTC, datetime

import pytest

from openrois_adapter_rosbridge.components import RosbridgeSystemInformation
from openrois_adapter_rosbridge.simulated_robot import SimulatedRobot
from tests.conftest import Host, Hosting, connection_to


async def information(host: Hosting, simulated: SimulatedRobot, max_age: float = 5.0) -> Host:
    component = RosbridgeSystemInformation(connection_to(simulated), max_age=max_age)
    return await host({"info": component})


async def position(hosted: Host) -> tuple[float, ...] | None:
    results = await hosted.query("info", "robot_position")
    if not results:
        return None
    text = results["position_data"].strip('[]"')
    return tuple(float(value) for value in text.split(","))


async def first_position(hosted: Host) -> tuple[float, ...]:
    async with asyncio.timeout(3.0):
        while (found := await position(hosted)) is None:
            await asyncio.sleep(0.01)
    return found


async def test_reports_the_pose_on_the_map(host: Hosting, simulated_robot: SimulatedRobot) -> None:
    """Through the odometry, the base, and the static frame of the robot on the ground."""
    simulated_robot.pose = (3.0, -2.0, 0.75)
    hosted = await information(host, simulated_robot)
    assert await first_position(hosted) == pytest.approx((3.0, -2.0, 0.75), abs=1e-3)
    results = await hosted.query("info", "robot_position")
    assert "robot" in results["robot_ref"] and results["timestamp"]


async def test_wraps_the_angle(host: Hosting, simulated_robot: SimulatedRobot) -> None:
    simulated_robot.pose = (0.0, 0.0, math.radians(350))
    hosted = await information(host, simulated_robot)
    assert (await first_position(hosted))[2] == pytest.approx(math.radians(-10), abs=1e-3)


async def test_an_old_pose_is_no_pose(host: Hosting, simulated_robot: SimulatedRobot) -> None:
    hosted = await information(host, simulated_robot, max_age=0.2)
    await first_position(hosted)
    simulated_robot.publishes_pose = False
    await asyncio.sleep(0.4)
    assert await position(hosted) is None


async def test_a_pose_keeps_the_time_of_its_arrival(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted = await information(host, simulated_robot)
    await first_position(hosted)
    simulated_robot.publishes_pose = False
    await asyncio.sleep(0.4)
    results = await hosted.query("info", "robot_position")
    age = datetime.now(UTC) - datetime.fromisoformat(results["timestamp"].strip('"'))
    assert age.total_seconds() == pytest.approx(0.4, abs=0.2)


async def test_goes_on_after_a_message_that_it_cannot_read(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted = await information(host, simulated_robot)
    await first_position(hosted)
    [client] = simulated_robot._clients
    await client.send("[" * 200_000)
    await client.wait_closed()
    await first_position(hosted)


async def test_a_robot_without_a_pose(host: Hosting, simulated_robot: SimulatedRobot) -> None:
    simulated_robot.publishes_pose = False
    hosted = await information(host, simulated_robot)
    await asyncio.sleep(0.2)
    assert await position(hosted) is None


async def test_queries_are_refused_while_rosbridge_is_away(
    host: Hosting, simulated_robot: SimulatedRobot
) -> None:
    hosted = await information(host, simulated_robot)
    await first_position(hosted)
    await simulated_robot.stop_rosbridge()
    async with asyncio.timeout(3.0):
        while await position(hosted) is not None:
            await asyncio.sleep(0.01)
    errors = [p for method, p in hosted.notifications if method == "rois.system.notify_error"]
    assert [error["error_type"] for error in errors] == ["COMPONENT_NOT_RESPONDING"]
    await simulated_robot.start()
    await first_position(hosted)


async def test_starts_before_the_robot(host: Hosting) -> None:
    simulated = SimulatedRobot(speed=10.0)
    async with simulated:
        pass
    hosted = await host({"info": RosbridgeSystemInformation(connection_to(simulated))})
    assert await position(hosted) is None
    async with simulated:
        assert await first_position(hosted) == pytest.approx((0.0, 0.0, 0.0), abs=1e-3)


async def test_the_engine_status(host: Hosting, simulated_robot: SimulatedRobot) -> None:
    hosted = await information(host, simulated_robot)
    await first_position(hosted)
    results = await hosted.query("info", "engine_status")
    assert results["status"] == "READY" and results["operable_time"]
