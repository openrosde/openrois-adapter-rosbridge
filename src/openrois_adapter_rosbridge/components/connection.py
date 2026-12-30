"""The connection of the components to one robot, over the JSON protocol of ``rosbridge``.

The components of one robot share one ``RosbridgeConnection``, a ``Resource``. The engine
opens it before the first of them connects and closes it after the last one disconnects.
The connection reconnects on its own. While it is down, it raises ERROR on every component,
and each call that waited for an answer ends with ``ConnectionError``.

Protocol: https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md
"""

from __future__ import annotations

import asyncio
import contextlib
import itertools
import json
import logging
import uuid
from collections.abc import Callable
from typing import Any
from urllib.parse import urlsplit

from openrois.components.core import Resource
from openrois.interfaces.common import ComponentStatus
from websockets.asyncio.client import ClientConnection, connect
from websockets.exceptions import InvalidHandshake, WebSocketException

__all__ = ["Goal", "RosbridgeConnection", "parse_address"]

logger = logging.getLogger(__name__)

#: The largest message the adapter accepts, in bytes. It subscribes to transforms alone.
_MAX_SIZE = 16 * 1024 * 1024

type Message = dict[str, Any]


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
    """One goal of a ROS 2 action, sent through ``rosbridge``."""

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
    """

    def __init__(
        self, address: str, *, timeout: float = 5.0, retry: float = 3.0, lost_after: float = 4.0
    ) -> None:
        self.url = parse_address(address)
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
        """Call a service, and return its response.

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
        """Send a goal to an action of ROS 2.

        ``rosbridge`` tells the end of the goal only, not whether the robot accepted it.

        Raises:
            ConnectionError: The connection is down.
        """
        goal_id = next(self._ids)
        result = self._expect(goal_id)
        try:
            await self._send(
                {
                    "op": "send_action_goal",
                    "id": goal_id,
                    "action": action,
                    "action_type": type_name,
                    "args": goal,
                    "feedback": False,
                }
            )
        except ConnectionError:
            self._answers.pop(goal_id, None)
            raise
        return Goal(goal_id, action, result)

    async def cancel_goal(self, goal: Goal) -> None:
        """Ask the robot to cancel a goal. Its result tells when it has.

        ``rosbridge`` drops this request when it comes before the goal has started, so a
        caller that needs the goal to end sends it again until the result is there.

        Raises:
            ConnectionError: The connection is down.
        """
        await self._send({"op": "cancel_action_goal", "id": goal.id, "action": goal.action})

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
            request: Message = {"op": "subscribe", "topic": topic, "type": type_name}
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
