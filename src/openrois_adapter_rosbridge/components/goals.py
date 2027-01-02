"""The goals that the components send to the robot, under its goal watchdog.

``rosbridge`` keeps a goal running when its client disconnects. So the robot has to run the
goal watchdog of OpenRoSDE, a node that cancels the goals of a client that goes silent, and
``GoalRunner`` refuses to send a goal without it. While a goal runs, the adapter publishes a
heartbeat, which ends with the adapter, its machine, or its network.
"""

from __future__ import annotations

import asyncio
import contextlib
import logging

from openrois.components.core import CommandFailed
from openrois.interfaces.service import CompletedStatus

from openrois_adapter_rosbridge.components.connection import (
    CANCELED,
    SUCCEEDED,
    WATCHDOG,
    Goal,
    Message,
    RosbridgeConnection,
)

__all__ = ["HEARTBEAT", "WATCHDOG", "GoalRunner", "Heartbeat"]

logger = logging.getLogger(__name__)

#: The topic that the watchdog watches.
HEARTBEAT = f"{WATCHDOG}/heartbeat"

#: Seconds between two heartbeats, several of which fit in the timeout of the watchdog.
_BEAT = 0.2

#: Seconds between two requests to cancel a goal, since rosbridge may drop an early one.
_CANCEL_AGAIN = 0.5


class Heartbeat:
    """The heartbeat of the adapter, which every goal of the robot shares.

    The watchdog hears one heartbeat for the whole adapter, so its last word, which tells that
    the robot stands, follows the last of the goals that run at the same time.
    """

    def __init__(self, connection: RosbridgeConnection) -> None:
        self._connection = connection
        self._running = 0
        # Whether a goal ended meanwhile without telling that the robot stands.
        self._in_doubt = False
        self._beats: asyncio.Task[None] | None = None
        connection.advertise(HEARTBEAT, "std_msgs/Bool")

    async def begin(self) -> None:
        """Start the heartbeat before a goal.

        Raises:
            ConnectionError: The connection is down.
        """
        await self._connection.publish(HEARTBEAT, {"data": True})
        self._running += 1
        if self._beats is None:
            self._beats = asyncio.create_task(self._beat())

    async def end(self, *, stands: bool) -> None:
        """End the heartbeat after a goal, with a last word when the robot ``stands``."""
        self._running -= 1
        self._in_doubt = self._in_doubt or not stands
        if self._running:
            return
        in_doubt, self._in_doubt = self._in_doubt, False
        if self._beats is not None:
            self._beats.cancel()
            self._beats = None
        if not in_doubt:
            with contextlib.suppress(ConnectionError):
                await self._connection.publish(HEARTBEAT, {"data": False})

    async def _beat(self) -> None:
        with contextlib.suppress(ConnectionError):
            while True:
                await asyncio.sleep(_BEAT)
                await self._connection.publish(HEARTBEAT, {"data": True})


class GoalRunner:
    """Runs the goals of one component, one at a time.

    Args:
        connection: The connection to the robot.
        heartbeat: The heartbeat of the adapter, shared with its other components.
    """

    def __init__(self, connection: RosbridgeConnection, heartbeat: Heartbeat) -> None:
        self._connection = connection
        self._heartbeat = heartbeat
        # The running goal. It outlives a command that the engine cancels, until the robot
        # has stopped.
        self._task: asyncio.Task[Message] | None = None
        self._goal: Goal | None = None
        # The end of a goal whose command is gone, held so that it runs to its end.
        self._stopping: asyncio.Task[None] | None = None

    async def require_watchdog(self, action: str) -> None:
        """Refuse to move a robot that nothing would stop if this adapter went away.

        Raises:
            CommandFailed: No watchdog guards the action, or the robot does not tell.
        """
        try:
            actions = await self._connection.watched_actions()
        except (ConnectionError, RuntimeError, ValueError) as exc:
            raise CommandFailed(
                CompletedStatus.ERROR, f"Could not ask the robot about its goal watchdog: {exc}"
            ) from exc
        if action not in actions:
            raise CommandFailed(
                CompletedStatus.ERROR,
                f"No goal watchdog guards {action} on the robot, so nothing would stop "
                f"it if this adapter went away. Start '{self._connection.watchdog_launch_file}' "
                "of the package 'openrosde_launch' there",
            )

    def send(self, action: str, action_type: str, message: Message) -> asyncio.Task[Message]:
        """Send a goal, and return the task that ends with its result.

        The task raises ConnectionError when the connection was lost, and RuntimeError when the
        robot refused the goal, failed, or canceled it.
        """
        self._task = asyncio.create_task(self._run(action, action_type, message))
        return self._task

    async def finish(self, task: asyncio.Task[Message]) -> None:
        """Wait for the end of a goal, and stop the robot when the command is canceled."""
        try:
            await asyncio.wait({task})
        except asyncio.CancelledError:
            self._stopping = asyncio.create_task(self.halt_quietly())
            raise

    async def halt(self) -> None:
        """Cancel the running goal, and wait until the robot has ended it.

        Raises:
            ConnectionError: The robot did not confirm in time, or the connection was lost.
                The heartbeat has stopped then, so the watchdog cancels the goal.
        """
        task = self._task
        if task is None or task.done():
            return
        goal = self._goal
        try:
            async with asyncio.timeout(self._connection.timeout):
                while goal is not None and not task.done():
                    await self._connection.cancel_goal(goal)
                    await asyncio.wait({task}, timeout=_CANCEL_AGAIN)
            if goal is not None:
                if task.cancelled():
                    raise ConnectionError("Another command gave up on the robot")
                if isinstance(lost := task.exception(), ConnectionError):
                    raise lost
        except (TimeoutError, ConnectionError) as exc:
            raise ConnectionError(
                "The robot did not confirm that it stopped, so its goal watchdog stops it"
            ) from exc
        finally:
            # Also ends a goal that was just being sent.
            if not task.done():
                task.cancel()
                await asyncio.wait({task})

    async def halt_quietly(self) -> None:
        """Cancel the running goal, and leave a robot that does not answer to its watchdog."""
        try:
            await self.halt()
        except ConnectionError as exc:
            logger.warning("%s", exc)

    async def _run(self, action: str, action_type: str, message: Message) -> Message:
        """Send one goal, and keep the heartbeat up until the robot has ended it.

        The last word of the heartbeat tells the watchdog that the robot stands, so it follows
        a goal that succeeded or was canceled alone. A robot that refused the goal may still
        follow the one before, and one that aborted it another one, so the heartbeat stops with
        no last word then, as without an answer, and the watchdog cancels every goal.
        """
        await self._heartbeat.begin()
        stands = False
        try:
            self._goal = goal = await self._connection.send_goal(action, action_type, message)
            answer = await goal.result
            stands = bool(answer.get("result")) and answer.get("status") in (SUCCEEDED, CANCELED)
        finally:
            self._goal = None
            await self._heartbeat.end(stands=stands)
        if not answer.get("result"):
            raise RuntimeError(str(answer.get("values")))
        if answer.get("status") != SUCCEEDED:
            raise RuntimeError(f"the robot gave up, with the status {answer.get('status')}")
        values = answer.get("values")
        return values if isinstance(values, dict) else {}
