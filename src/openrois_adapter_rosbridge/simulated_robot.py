"""A simulated robot behind a ``rosbridge`` of its own, without ROS.

It serves the part of the ``rosbridge`` protocol that the adapter uses: the transforms of a
robot on a map, the action of Nav2 or of the Kachaka, and the goal watchdog of OpenRoSDE.
The robot moves in a straight line at a constant speed and meets no obstacle. Run it with
``python -m openrois_adapter_rosbridge.simulated_robot``, for the tests and for trying the adapter.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import json
import math
import time
from typing import Any, Self

from websockets.asyncio.server import Server, ServerConnection, serve
from websockets.exceptions import ConnectionClosed

__all__ = ["SimulatedRobot"]

_SUCCEEDED, _CANCELED, _ABORTED = 4, 5, 6
_STEP = 0.02


class SimulatedRobot:
    """One robot, at the origin of its map when it starts.

    Args:
        port: The port of its ``rosbridge``, or 0 for a free one.
        speed: Meters per second.
        action: The action that its watchdog guards.
        watchdog: Whether the goal watchdog runs.
        watchdog_timeout: Seconds without a heartbeat after which it cancels the goal.
    """

    def __init__(
        self,
        *,
        port: int = 0,
        speed: float = 0.5,
        action: str = "/navigate_to_pose",
        watchdog: bool = True,
        watchdog_timeout: float = 1.0,
    ) -> None:
        self.port = port
        self.speed = speed
        self.action = action
        self.watchdog = watchdog
        self.watchdog_timeout = watchdog_timeout
        self.pose = (0.0, 0.0, 0.0)
        #: What tests set to make the robot misbehave.
        self.publishes_pose = True
        self.answers_services = True
        self.service_delay = 0.0
        self.aborts_goals = False
        self.ignores_cancels = 0
        self.refuses_a_second_goal = False
        #: What tests read.
        self.goals: list[tuple[float, float, float]] = []
        self.cancels = 0
        self.watchdog_cancels = 0
        self.moving = False
        self._cancel = asyncio.Event()
        self._last_beat: float | None = None
        self._server: Server | None = None
        self._clients: set[ServerConnection] = set()
        self._tasks: set[asyncio.Task[None]] = set()

    @property
    def address(self) -> str:
        return f"127.0.0.1:{self.port}"

    async def start(self) -> None:
        """Serve ``rosbridge``, on the same port as before when it was stopped."""
        self._server = await serve(self._serve, "127.0.0.1", self.port)
        self.port = next(iter(self._server.sockets)).getsockname()[1]
        self._spawn(self._watch())

    async def stop(self) -> None:
        """Take the whole robot away."""
        for task in list(self._tasks):
            task.cancel()
        await asyncio.gather(*self._tasks, return_exceptions=True)
        await self.stop_rosbridge()

    async def stop_rosbridge(self) -> None:
        """Take ``rosbridge`` away. As with the real one, a running goal goes on."""
        if self._server is not None:
            self._server.close()
            await self._server.wait_closed()
            self._server = None

    async def __aenter__(self) -> Self:
        await self.start()
        return self

    async def __aexit__(self, *_: object) -> None:
        await self.stop()

    # -- rosbridge -------------------------------------------------------------------------

    async def _serve(self, client: ServerConnection) -> None:
        self._clients.add(client)
        poses: asyncio.Task[None] | None = None
        try:
            async for text in client:
                message = json.loads(text)
                op, topic = message["op"], message.get("topic")
                if op == "subscribe" and topic == "/tf":
                    poses = self._spawn(self._publish_poses(client))
                elif op == "subscribe" and topic == "/tf_static":
                    # As on ROS 2, a subscription older than the bringup needs this durability.
                    if message.get("qos", {}).get("durability") == "transient_local":
                        # The frame of the robot on the ground, below its base.
                        transform = _transform("base_link", "base_footprint", (0.0, 0.0, 0.0))
                        await self._send(client, _publish("/tf_static", [transform]))
                elif op == "publish" and topic == "/goal_watchdog/heartbeat":
                    self._last_beat = time.monotonic() if message["msg"]["data"] else None
                elif op == "call_service" and self.answers_services:
                    self._spawn(self._answer_later(client, message))
                elif op == "send_action_goal":
                    self._spawn(self._run_goal(client, message))
                elif op == "cancel_action_goal":
                    if self.ignores_cancels:
                        self.ignores_cancels -= 1
                    else:
                        self.cancels += 1
                        self._cancel.set()
        except ConnectionClosed:
            pass
        finally:
            self._clients.discard(client)
            if poses is not None:
                poses.cancel()

    async def _send(self, client: ServerConnection, message: dict[str, Any]) -> None:
        with contextlib.suppress(ConnectionClosed):
            await client.send(json.dumps(message))

    async def _answer_later(self, client: ServerConnection, message: dict[str, Any]) -> None:
        await asyncio.sleep(self.service_delay)
        await self._send(client, self._answer(message))

    def _answer(self, message: dict[str, Any]) -> dict[str, Any]:
        """The answer of ``/rosapi/get_param``, the only service the robot has."""
        known = self.watchdog and message["args"]["name"] == "/goal_watchdog:actions"
        return {
            "op": "service_response",
            "id": message["id"],
            "service": message["service"],
            "values": {
                "value": json.dumps([self.action] if known else ""),
                "successful": known,
                "reason": "" if known else "Service /goal_watchdog/get_parameters is not available",
            },
            "result": True,
        }

    async def _publish_poses(self, client: ServerConnection) -> None:
        while True:
            if self.publishes_pose:
                x, y, theta = self.pose
                # As a real robot does: the map to its odometry, and that to its base.
                transforms = [
                    _transform("map", "odom", (1.0, 0.0, math.pi / 2)),
                    _transform("odom", "base_link", (y, 1.0 - x, theta - math.pi / 2)),
                ]
                await self._send(client, _publish("/tf", transforms))
            await asyncio.sleep(_STEP)

    # -- The robot -------------------------------------------------------------------------

    async def _run_goal(self, client: ServerConnection, message: dict[str, Any]) -> None:
        answer = {"op": "action_result", "id": message["id"], "action": message["action"]}
        if self.refuses_a_second_goal and self.moving:
            refusal = {"values": "Action goal was rejected", "status": 0, "result": False}
            await self._send(client, answer | refusal)
            return
        x, y, theta = _target(message["args"])
        self.goals.append((x, y, theta))
        self._cancel.clear()
        self.moving = True
        try:
            status = await self._move(x, y, theta)
        finally:
            self.moving = False
        await self._send(client, answer | {"values": {}, "status": status, "result": True})

    async def _move(self, x: float, y: float, theta: float) -> int:
        while not self._cancel.is_set():
            if self.aborts_goals:
                return _ABORTED
            here_x, here_y, heading = self.pose
            distance = math.hypot(x - here_x, y - here_y)
            step = self.speed * _STEP
            if distance <= step:
                self.pose = (x, y, theta)
                return _SUCCEEDED
            self.pose = (
                here_x + (x - here_x) * step / distance,
                here_y + (y - here_y) * step / distance,
                heading,
            )
            await asyncio.sleep(_STEP)
        return _CANCELED

    async def _watch(self) -> None:
        """The goal watchdog: cancel the goal of a client that went silent."""
        while True:
            await asyncio.sleep(_STEP)
            beat = self._last_beat
            if self.watchdog and beat is not None:
                if time.monotonic() - beat > self.watchdog_timeout:
                    self._last_beat = None
                    self.watchdog_cancels += 1
                    self._cancel.set()

    def _spawn(self, work: Any) -> asyncio.Task[None]:
        task: asyncio.Task[None] = asyncio.get_running_loop().create_task(work)
        self._tasks.add(task)
        task.add_done_callback(self._tasks.discard)
        return task


def _target(goal: dict[str, Any]) -> tuple[float, float, float]:
    """The pose that a goal of Nav2 or a command of the Kachaka names."""
    if command := goal.get("kachaka_command"):
        x, y, theta = (command[f"move_to_pose_command_{name}"] for name in ("x", "y", "yaw"))
        return float(x), float(y), float(theta)
    pose = goal["pose"]["pose"]
    theta = 2 * math.atan2(pose["orientation"]["z"], pose["orientation"]["w"])
    return float(pose["position"]["x"]), float(pose["position"]["y"]), theta


def _transform(parent: str, child: str, pose: tuple[float, float, float]) -> dict[str, Any]:
    x, y, theta = pose
    return {
        "header": {"frame_id": parent},
        "child_frame_id": child,
        "transform": {
            "translation": {"x": x, "y": y, "z": 0.0},
            "rotation": {"x": 0.0, "y": 0.0, "z": math.sin(theta / 2), "w": math.cos(theta / 2)},
        },
    }


def _publish(topic: str, transforms: list[dict[str, Any]]) -> dict[str, Any]:
    return {"op": "publish", "topic": topic, "msg": {"transforms": transforms}}


async def _main(port: int, speed: float, action: str) -> None:
    async with SimulatedRobot(port=port, speed=speed, action=action) as robot:
        print(f"The simulated robot serves rosbridge at ws://{robot.address}. Stop it with Ctrl+C.")
        await asyncio.Event().wait()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Play a robot behind rosbridge, without ROS.")
    parser.add_argument("--port", type=int, default=9090)
    parser.add_argument("--speed", type=float, default=0.5, help="meters per second")
    parser.add_argument(
        "--action", default="/navigate_to_pose", help="the action that its watchdog guards"
    )
    arguments = parser.parse_args()
    with contextlib.suppress(KeyboardInterrupt):
        asyncio.run(_main(arguments.port, arguments.speed, arguments.action))
