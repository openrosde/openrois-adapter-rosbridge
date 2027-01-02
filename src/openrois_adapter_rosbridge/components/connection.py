"""The connection of the components to one robot, over the JSON protocol of ``rosbridge``.

The components of one robot share one ``RosbridgeConnection``, a ``Resource``. The engine
opens it before the first of them connects and closes it after the last one disconnects.
The connection reconnects on its own. While it is down, it raises ERROR on every component,
and each call that waited for an answer ends with ``ConnectionError``.

It speaks to ROS 1 and ROS 2. The ``rosbridge`` of ROS 1 knows no actions, so a goal goes
through the topics of its action there, and its result looks the same as on ROS 2.

Protocol: https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md
"""

from __future__ import annotations

import asyncio
import contextlib
import itertools
import json
import logging
import time
import uuid
from collections.abc import Callable
from typing import Any, Literal
from urllib.parse import urlsplit

from openrois.components.core import Resource
from openrois.interfaces.common import ComponentStatus
from websockets.asyncio.client import ClientConnection, connect
from websockets.exceptions import InvalidHandshake, WebSocketException

__all__ = [
    "CANCELED",
    "SUCCEEDED",
    "WATCHDOG",
    "Goal",
    "Message",
    "RosVersion",
    "RosbridgeConnection",
    "parse_address",
]

logger = logging.getLogger(__name__)

#: The largest message the adapter accepts, in bytes. It subscribes to transforms alone.
_MAX_SIZE = 16 * 1024 * 1024

#: The message types that go by another name too on ROS 1, where a topic has one of them.
_OTHER_NAMES_ROS1 = {"tf2_msgs/TFMessage": ("tf/tfMessage",)}

#: The node that cancels the goals of a lost client.
WATCHDOG = "/goal_watchdog"

#: The ends of a goal after which the robot stands, in action_msgs/msg/GoalStatus of ROS 2.
SUCCEEDED, CANCELED = 4, 5

# The ends of a goal of ROS 1, in actionlib_msgs/GoalStatus, as those of ROS 2: preempted,
# succeeded, aborted, and recalled. A goal that was rejected or lost is none of them.
_ENDS_OF_ROS1 = {2: CANCELED, 3: SUCCEEDED, 4: 6, 8: CANCELED}

# Seconds without the status of an action of ROS 1 after which its server counts as gone. The
# server sends it on the clock of the robot, which a simulation may slow down.
_SERVER_LOST_AFTER = 10.0

type Message = dict[str, Any]
type RosVersion = Literal[1, 2]


def parse_address(address: str) -> str:
    """The WebSocket URL of ``rosbridge``, from ``host``, ``host:port`` or a full URL.

    The port is 9090 when none is given.

    Raises:
        ValueError: The address is malformed.
    """
    text = address.strip()
    parts = urlsplit(text if "://" in text else f"ws://{text}")
    if parts.scheme not in ("ws", "wss"):
        raise ValueError(f"{address!r} is not a ws:// or wss:// address")
    if not parts.hostname:
        raise ValueError(f"{address!r} names no host")
    port = parts.port if parts.port is not None else 9090
    if port == 0:
        raise ValueError(f"{address!r} has the port 0")
    host = f"[{parts.hostname}]" if ":" in parts.hostname else parts.hostname
    return f"{parts.scheme}://{host}:{port}{parts.path}"


class Goal:
    """One goal of an action, sent through ``rosbridge``."""

    def __init__(self, goal_id: str, action: str, result: asyncio.Future[Message]) -> None:
        self.id = goal_id
        self.action = action
        #: The ``action_result`` message of ``rosbridge``, or ConnectionError.
        self.result = result


class RosbridgeConnection(Resource):
    """The WebSocket connection to the ``rosbridge`` of one robot.

    Args:
        address: ``host``, ``host:port`` or a ``ws://`` URL.
        timeout: Seconds to wait for the answer of a service.
        retry: Seconds between two attempts to connect.
        lost_after: Seconds without an answer after which the connection counts as lost.
        ros_version: The version of ROS of the robot.
    """

    def __init__(
        self,
        address: str,
        *,
        timeout: float = 5.0,
        retry: float = 3.0,
        lost_after: float = 4.0,
        ros_version: RosVersion = 2,
    ) -> None:
        self.url = parse_address(address)
        self.ros_version = ros_version
        self.timeout = timeout
        self._retry = retry
        self._lost_after = lost_after
        self._socket: ClientConnection | None = None
        self._connected = asyncio.Event()
        self._task: asyncio.Task[None] | None = None
        self._ids = (f"openrois_{uuid.uuid4().hex[:8]}_{n}" for n in itertools.count(1))
        self._answers: dict[str, asyncio.Future[Message]] = {}
        self._topics: dict[str, tuple[str, list[Callable[[Message], None]]]] = {}
        self._qos: dict[str, Message] = {}
        self._advertised: dict[str, str] = {}
        self._losses: list[Callable[[], None]] = []
        # The actions of ROS 1, with the arrival of the last status of their servers.
        self._servers: dict[str, float | None] = {}

    # -- Set up by the components before the connection opens ------------------------------

    def subscribe(
        self,
        topic: str,
        type_name: str,
        handler: Callable[[Message], None],
        qos: Message | None = None,
    ) -> None:
        """Call ``handler`` with each message of a topic, on every connection.

        Without ``qos``, ``rosbridge`` picks one from the publishers that it finds at that moment.
        """
        self._topics.setdefault(topic, (type_name, []))[1].append(handler)
        if qos is not None:
            self._qos[topic] = qos

    def advertise(self, topic: str, type_name: str) -> None:
        """Announce a topic on every connection, so that its subscribers know it early."""
        self._advertised[topic] = type_name

    def use_action(self, action: str, type_name: str) -> None:
        """Prepare an action before its first goal, which ROS 1 needs for its topics."""
        if self.ros_version == 2 or action in self._servers:
            return
        self._servers[action] = None
        self.advertise(f"{action}/goal", f"{type_name}Goal")
        self.advertise(f"{action}/cancel", "actionlib_msgs/GoalID")
        self.subscribe(f"{action}/result", f"{type_name}Result", self._receive_result)

        def receive_status(_: Message) -> None:
            self._servers[action] = time.monotonic()

        self.subscribe(f"{action}/status", "actionlib_msgs/GoalStatusArray", receive_status)

    def on_loss(self, handler: Callable[[], None]) -> None:
        """Call ``handler`` each time the connection goes down."""
        self._losses.append(handler)

    # -- Used by the components ------------------------------------------------------------

    @property
    def is_connected(self) -> bool:
        return self._socket is not None

    async def wait_connected(self, timeout: float) -> None:
        """Wait until ``rosbridge`` is there.

        Raises:
            TimeoutError: It is not there in time.
        """
        async with asyncio.timeout(timeout):
            await self._connected.wait()

    async def publish(self, topic: str, message: Message) -> None:
        """Publish a message on a topic that ``advertise`` announced.

        Raises:
            ConnectionError: The connection is down.
        """
        await self._send({"op": "publish", "topic": topic, "msg": message})

    async def call_service(self, service: str, type_name: str, request: Message) -> Message:
        """Call a service, whose type has the name of the version of ROS, and return its response.

        Raises:
            ConnectionError: The connection is down, or no answer came in time.
            RuntimeError: ``rosbridge`` or the service answered with an error.
        """
        call_id = next(self._ids)
        answer = self._expect(call_id)
        try:
            await self._send(
                {
                    "op": "call_service",
                    "id": call_id,
                    "service": service,
                    "type": type_name,
                    "args": request,
                }
            )
            async with asyncio.timeout(self.timeout):
                message = await answer
        except TimeoutError:
            raise ConnectionError(f"{service} did not answer within {self.timeout} s") from None
        finally:
            self._answers.pop(call_id, None)
        values = message.get("values")
        if not message.get("result") or not isinstance(values, dict):
            raise RuntimeError(f"{service} failed: {values}")
        return values

    async def send_goal(self, action: str, type_name: str, goal: Message) -> Goal:
        """Send a goal to an action that ``use_action`` prepared.

        ``rosbridge`` tells the end of the goal only, not whether the robot accepted it.

        Raises:
            ConnectionError: The connection is down.
            RuntimeError: No server of the action is there, which only ROS 1 tells.
        """
        request: Message = {
            "op": "send_action_goal",
            "action": action,
            "action_type": type_name,
            "args": goal,
            "feedback": False,
        }
        goal_id = next(self._ids)
        if self.ros_version == 1:
            if self._is_server_gone(action):
                raise RuntimeError(f"No server of the action {action} is there")
            request = {
                "op": "publish",
                "topic": f"{action}/goal",
                "msg": {"goal_id": {"id": goal_id}, "goal": goal},
            }
        result = self._expect(goal_id)
        try:
            await self._send(request | {"id": goal_id})
        except ConnectionError:
            self._answers.pop(goal_id, None)
            raise
        if self.ros_version == 1:
            self._watch_server(action, goal_id)
        return Goal(goal_id, action, result)

    async def cancel_goal(self, goal: Goal) -> None:
        """Ask the robot to cancel a goal. Its result tells when it has.

        ``rosbridge`` drops this request when it comes before the goal has started, so a
        caller that needs the goal to end sends it again until the result is there.

        Raises:
            ConnectionError: The connection is down.
        """
        if self.ros_version == 1:
            await self.publish(f"{goal.action}/cancel", {"id": goal.id})
            return
        await self._send({"op": "cancel_action_goal", "id": goal.id, "action": goal.action})

    @property
    def watchdog_launch_file(self) -> str:
        """The launch file of OpenRoSDE that starts the goal watchdog on the robot."""
        return f"goal_watchdog_default.launch{'.xml' if self.ros_version == 2 else ''}"

    async def watched_actions(self) -> list[str]:
        """The actions whose goals the watchdog of the robot cancels, none without a watchdog.

        Raises:
            ConnectionError: The connection is down, or no answer came in time.
            RuntimeError: ``rosbridge`` answered with an error, which on ROS 1 also tells that
                no watchdog is there.
            ValueError: The answer makes no sense.
        """
        if self.ros_version == 1:
            # A parameter of ROS 1 outlives its node, so the node itself has to answer.
            answer = await self.call_service(f"{WATCHDOG}/list_actions", "std_srvs/Trigger", {})
            text = answer.get("message")
        else:
            answer = await self.call_service(
                "/rosapi/get_param",
                "rosapi_msgs/srv/GetParam",
                {"name": f"{WATCHDOG}:actions", "default_value": ""},
            )
            text = answer.get("value")
        actions = json.loads(text or "null") or []
        if not isinstance(actions, list):
            raise ValueError(f"the watchdog answers {text!r}")
        return [str(action) for action in actions]

    def _is_server_gone(self, action: str) -> bool:
        arrival = self._servers.get(action)
        return arrival is None or time.monotonic() - arrival > _SERVER_LOST_AFTER

    def _watch_server(self, action: str, goal_id: str) -> None:
        """Give a goal of ROS 1 up once its server is gone, since no result comes then."""
        answer = self._answers.get(goal_id)
        if answer is None or answer.done():
            return
        if self._is_server_gone(action):
            del self._answers[goal_id]
            answer.set_exception(ConnectionError(f"The server of the action {action} went away"))
            return
        asyncio.get_running_loop().call_later(1.0, self._watch_server, action, goal_id)

    def _receive_result(self, message: Message) -> None:
        """Read the result of a goal of ROS 1, in the form that ``rosbridge`` gives on ROS 2."""
        status = message["status"]
        answer = self._answers.pop(str(status["goal_id"]["id"]), None)
        if answer is None or answer.done():
            return  # The goal of another client.
        end = _ENDS_OF_ROS1.get(int(status["status"]))
        values = message.get("result") or {}
        if end is None:
            values = f"Action goal was refused: {status.get('text') or status['status']}"
        answer.set_result({"result": end is not None, "status": end or 0, "values": values})

    # -- Resource --------------------------------------------------------------------------

    async def open(self) -> None:
        self._raise_lost("not reached yet")
        self._task = asyncio.create_task(self._run())

    async def close(self) -> None:
        if self._task is not None:
            self._task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self._task
            self._task = None

    # -- Connection ------------------------------------------------------------------------

    async def _run(self) -> None:
        """Connect, serve the connection until it ends, and start over."""
        while True:
            try:
                async with connect(
                    self.url,
                    max_size=_MAX_SIZE,
                    open_timeout=self.timeout,
                    close_timeout=1.0,
                    ping_interval=self._lost_after / 2,
                    ping_timeout=self._lost_after / 2,
                ) as socket:
                    await self._serve(socket)
                reason = "the connection closed"
            except (OSError, TimeoutError, InvalidHandshake, WebSocketException) as exc:
                reason = str(exc) or type(exc).__name__
            except Exception as exc:
                # Anything else, such as a message nested too deep to read, ends one connection
                # and not the adapter.
                logger.exception("The connection to rosbridge at %s failed", self.url)
                reason = type(exc).__name__
            self._raise_lost(reason)
            await asyncio.sleep(self._retry)

    async def _serve(self, socket: ClientConnection) -> None:
        for topic, type_name in self._advertised.items():
            await socket.send(json.dumps({"op": "advertise", "topic": topic, "type": type_name}))
        for topic, (type_name, _) in self._topics.items():
            # ``rosbridge`` takes the name that the topic has, and refuses the other one.
            other_names = _OTHER_NAMES_ROS1.get(type_name, ()) if self.ros_version == 1 else ()
            for name in (type_name, *other_names):
                request: Message = {"op": "subscribe", "topic": topic, "type": name}
                if topic in self._qos:
                    request["qos"] = self._qos[topic]
                await socket.send(json.dumps(request))
        self._socket = socket
        self._connected.set()
        self.clear_status()
        logger.info("Connected to rosbridge at %s", self.url)
        try:
            async for text in socket:
                self._receive(text)
        finally:
            self._socket = None
            self._connected.clear()
            lost = ConnectionError(f"The connection to rosbridge at {self.url} was lost")
            for answer in self._answers.values():
                if not answer.done():
                    answer.set_exception(lost)
                    answer.exception()  # Read once, so an answer nobody awaits stays quiet.
            self._answers.clear()
            self._servers = dict.fromkeys(self._servers)
            for handler in self._losses:
                handler()

    def _receive(self, text: str | bytes) -> None:
        try:
            message = json.loads(text)
        except ValueError:
            logger.warning("rosbridge sent a message that is not JSON")
            return
        if not isinstance(message, dict):
            return
        op = message.get("op")
        if op == "publish":
            for handler in self._topics.get(str(message.get("topic")), ("", []))[1]:
                try:
                    handler(message.get("msg") or {})
                except Exception:
                    logger.exception("Could not read a message of %s", message.get("topic"))
        elif op in ("service_response", "action_result"):
            answer = self._answers.pop(str(message.get("id")), None)
            if answer is not None and not answer.done():
                answer.set_result(message)
        elif op == "status" and message.get("level") in ("error", "warning"):
            logger.warning("rosbridge: %s", message.get("msg"))

    def _expect(self, answer_id: str) -> asyncio.Future[Message]:
        answer: asyncio.Future[Message] = asyncio.get_running_loop().create_future()
        self._answers[answer_id] = answer
        return answer

    async def _send(self, message: Message) -> None:
        socket = self._socket
        if socket is None:
            raise ConnectionError(f"There is no connection to rosbridge at {self.url}")
        try:
            await socket.send(json.dumps(message))
        except WebSocketException as exc:
            raise ConnectionError(f"The connection to rosbridge was lost: {exc}") from exc

    def _raise_lost(self, reason: str) -> None:
        self.raise_status(ComponentStatus.ERROR, f"No rosbridge at {self.url}: {reason}")
