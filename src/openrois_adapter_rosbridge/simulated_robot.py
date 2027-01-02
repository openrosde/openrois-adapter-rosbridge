"""A simulated robot behind a ``rosbridge`` of its own, without ROS.

It serves the part of the ``rosbridge`` protocol that the adapter uses, on ROS 2 or ROS 1: the
transforms of a robot on a map, the action of Nav2, of ``move_base`` or of the Kachaka, other
actions that only take their time, and the goal watchdog of OpenRoSDE. The robot moves in a
straight line at a constant speed and meets no obstacle. Run it with
``python -m openrois_adapter_rosbridge.simulated_robot``, for the tests and for trying the adapter.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import json
import math
import time
from collections.abc import Sequence
from typing import Any, Self

from websockets.asyncio.server import Server, ServerConnection, serve
from websockets.exceptions import ConnectionClosed

__all__ = ["SimulatedRobot"]

_SUCCEEDED, _CANCELED, _ABORTED = 4, 5, 6
_STEP = 0.02

# The same ends in actionlib_msgs/GoalStatus of ROS 1: succeeded, preempted, and aborted.
_ENDS_ON_ROS1 = {_SUCCEEDED: 3, _CANCELED: 2, _ABORTED: 4}


class SimulatedRobot:
    """One robot, at the origin of its map when it starts.

    Args:
        port: The port of its ``rosbridge``, or 0 for a free one.
        speed: Meters per second.
        action: The action that drives it, which its watchdog guards.
        skills: Other actions that its watchdog guards, whose goals take ``skill_seconds``.
        ros_version: The version of ROS that it plays.
        watchdog: Whether the goal watchdog runs.
        watchdog_timeout: Seconds without a heartbeat after which it cancels the goal.
    """

    def __init__(
        self,
        *,
        port: int = 0,
        speed: float = 0.5,
        action: str = "/navigate_to_pose",
        skills: Sequence[str] = (),
        ros_version: int = 2,
        watchdog: bool = True,
        watchdog_timeout: float = 1.0,
    ) -> None:
        self.port = port
        self.speed = speed
        self.action = action
        self.skills = list(skills)
        self.ros_version = ros_version
        self.watchdog = watchdog
        self.watchdog_timeout = watchdog_timeout
        self.pose = (0.0, 0.0, 0.0)
        #: What tests set to make the robot misbehave.
        self.publishes_pose = True
        self.transform_type = "tf2_msgs/TFMessage"
        self.answers_services = True
        self.service_delay = 0.0
        self.aborts_goals = False
        self.ignores_cancels = 0
        self.refuses_a_second_goal = False
        self.skill_seconds = 0.1
        self.skill_result: dict[str, Any] = {}
        self.serves_actions = True
        #: What tests read.
        self.goals: list[tuple[float, float, float]] = []
        self.skill_goals: list[tuple[str, dict[str, Any]]] = []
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
        publishers: list[asyncio.Task[None]] = []
        try:
            async for text in client:
                message = json.loads(text)
                op, topic = message["op"], message.get("topic")
                if op == "subscribe" and topic == "/tf":
                    # As on ROS 1, a topic has one type, and another name of it is refused.
                    if message["type"] != self.transform_type:
                        continue
                    publishers.append(self._spawn(self._publish_poses(client)))
                elif op == "subscribe" and str(topic).endswith("/status"):
                    publishers.append(self._spawn(self._publish_status(client, str(topic))))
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
                    self._spawn(self._run_goal(client, message["id"], message))
                elif op == "publish" and str(topic).endswith("/goal"):
                    goal = {"action": str(topic)[: -len("/goal")], "args": message["msg"]["goal"]}
                    self._spawn(self._run_goal(client, message["msg"]["goal_id"]["id"], goal))
                elif op == "cancel_action_goal" or str(topic).endswith("/cancel"):
                    if op == "advertise":
                        continue
                    if self.ignores_cancels:
                        self.ignores_cancels -= 1
                    else:
                        self.cancels += 1
                        self._cancel.set()
        except ConnectionClosed:
            pass
        finally:
            self._clients.discard(client)
            for task in publishers:
                task.cancel()

    async def _send(self, client: ServerConnection, message: dict[str, Any]) -> None:
        with contextlib.suppress(ConnectionClosed):
            await client.send(json.dumps(message))

    async def _answer_later(self, client: ServerConnection, message: dict[str, Any]) -> None:
        await asyncio.sleep(self.service_delay)
        await self._send(client, self._answer(message))

    def _answer(self, message: dict[str, Any]) -> dict[str, Any]:
        """The answer about the watchdog, from ``/rosapi/get_param`` or from itself on ROS 1."""
        answer = {"op": "service_response", "id": message["id"], "service": message["service"]}
        actions = json.dumps([self.action, *self.skills])
        if self.ros_version == 1:
            if not self.watchdog or message["service"] != "/goal_watchdog/list_actions":
                text = f"Service {message['service']} does not exist"
                return answer | {"values": text, "result": False}
            return answer | {"values": {"success": True, "message": actions}, "result": True}
        known = self.watchdog and message["args"]["name"] == "/goal_watchdog:actions"
        return answer | {
            "values": {
                "value": actions if known else '""',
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

    async def _publish_status(self, client: ServerConnection, topic: str) -> None:
        """The state of the goals of an action of ROS 1, which tells that its server is there."""
        while True:
            if self.serves_actions:
                await self._send(client, {"op": "publish", "topic": topic, "msg": {}})
            await asyncio.sleep(5 * _STEP)

    # -- The robot -------------------------------------------------------------------------

    async def _run_goal(
        self, client: ServerConnection, goal_id: str, message: dict[str, Any]
    ) -> None:
        action: str = message["action"]
        if self.refuses_a_second_goal and self.moving:
            await self._send_result(client, goal_id, action, None, {})
            return
        self._cancel.clear()
        self.moving = True
        try:
            if action in self.skills:
                self.skill_goals.append((action, message["args"]))
                status, values = await self._do_skill(), self.skill_result
            else:
                x, y, theta = _target(message["args"])
                self.goals.append((x, y, theta))
                status, values = await self._move(x, y, theta), {}
        finally:
            self.moving = False
        await self._send_result(client, goal_id, action, status, values)

    async def _send_result(
        self,
        client: ServerConnection,
        goal_id: str,
        action: str,
        status: int | None,
        values: dict[str, Any],
    ) -> None:
        """Tell how a goal ended, with no status for one that the robot refused."""
        refusal = "Action goal was rejected"
        if self.ros_version == 1:
            end = 5 if status is None else _ENDS_ON_ROS1[status]
            text = refusal if status is None else ""
            state = {"goal_id": {"id": goal_id}, "status": end, "text": text}
            message = {"status": state, "result": values}
            await self._send(client, {"op": "publish", "topic": f"{action}/result", "msg": message})
            return
        answer = {"op": "action_result", "id": goal_id, "action": action}
        end_of_goal: dict[str, Any] = {"values": values, "status": status, "result": True}
        if status is None:
            end_of_goal = {"values": refusal, "status": 0, "result": False}
        await self._send(client, answer | end_of_goal)

    async def _do_skill(self) -> int:
        """Take the time of a skill, unless a cancel ends it."""
        if self.aborts_goals:
            return _ABORTED
        with contextlib.suppress(TimeoutError):
            async with asyncio.timeout(self.skill_seconds):
                await self._cancel.wait()
                return _CANCELED
        return _SUCCEEDED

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
    """The pose that a goal of Nav2 or of ``move_base``, or a command of the Kachaka names."""
    if command := goal.get("kachaka_command"):
        x, y, theta = (command[f"move_to_pose_command_{name}"] for name in ("x", "y", "yaw"))
        return float(x), float(y), float(theta)
    pose = goal["target_pose" if "target_pose" in goal else "pose"]["pose"]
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
