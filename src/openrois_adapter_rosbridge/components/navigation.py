"""Navigation for a robot behind ``rosbridge``, with an action of ROS 2, that of Nav2 by default.

``start`` drives the robot to each of ``target_positions`` in turn and emits
``reached_target`` at each one, with ``is_final_target`` true at the last. A target is the
name of a place of the settings, or a pose on the map, ``x,y,theta``: x and y in meters,
theta in radians.

``set_parameter`` refuses a target that is neither, a negative ``time_limit`` and a
``routing_policy`` other than ``time`` or ``distance``. The robot plans its own routes, so
``routing_policy`` has no effect. ``time_limit``, in seconds, ends a start that has not
reached its last target in time with TIMEOUT and cancels the drive; 0, the default, sets no
limit. A suspension does not count towards it.

The settings describe the goal of a robot without Nav2, such as the Kachaka: its message
holds ``$x``, ``$y`` and ``$theta`` where a target goes, as ``fill_goal`` says.

Nav2 has no pause. ``suspend`` cancels the drive and holds the start, and ``resume`` starts
the drive to the same target again. A target that the robot reaches just as ``suspend``
comes is reported on ``resume``. A ``stop`` while suspended aborts the start. A
``suspend`` that the robot does not confirm fails and ends the start, so that no new goal
follows the one that the watchdog then cancels.

``rosbridge`` keeps a goal running when its client disconnects. So the robot has to run the
goal watchdog of OpenRoSDE, a node that cancels the goals of a client that goes silent, and
``start`` refuses to drive without it. While the robot drives, the component publishes a
heartbeat, which ends with the adapter, its machine, or its network.
"""

from __future__ import annotations

import asyncio
import contextlib
import json
import logging
import math
from collections.abc import Mapping, Sequence
from typing import Any

from openrois.components.core import CommandFailed, Component, command, component, event
from openrois.interfaces.components import NAVIGATION_PROFILE
from openrois.interfaces.service import CompletedStatus

from openrois_adapter_rosbridge.components.connection import Goal, RosbridgeConnection
from openrois_adapter_rosbridge.components.transforms import Pose

__all__ = [
    "HEARTBEAT",
    "NAV2_GOAL",
    "ROUTING_POLICIES",
    "WATCHDOG",
    "RosbridgeNavigation",
    "check_goal",
    "fill_goal",
    "parse_pose",
]

logger = logging.getLogger(__name__)

#: The goal of NavigateToPose of Nav2, with the names of ``fill_goal`` where a target goes.
NAV2_GOAL: Mapping[str, Any] = {
    "pose": {
        "header": {"frame_id": "$frame"},
        "pose": {
            "position": {"x": "$x", "y": "$y", "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": "$qz", "w": "$qw"},
        },
    }
}

#: The values of routing_policy the profile names. The robot plans its own routes.
ROUTING_POLICIES = frozenset({"time", "distance"})

#: The node that cancels the goals of a lost client, and the topic that it watches.
WATCHDOG = "/goal_watchdog"
HEARTBEAT = f"{WATCHDOG}/heartbeat"

#: Seconds between two heartbeats, several of which fit in the timeout of the watchdog.
_BEAT = 0.2

#: Seconds between two requests to cancel a goal, since rosbridge may drop an early one.
_CANCEL_AGAIN = 0.5

#: The ends of a goal after which the robot stands, in action_msgs/msg/GoalStatus.
_SUCCEEDED, _CANCELED = 4, 5


def parse_pose(text: str) -> Pose | None:
    """The pose ``x,y,theta`` a target names, or None for a target that is not a pose."""
    parts = text.split(",")
    if len(parts) != 3:
        return None
    try:
        x, y, theta = (float(part) for part in parts)
    except ValueError:
        return None
    if not all(math.isfinite(value) for value in (x, y, theta)):
        return None
    return Pose(x, y, theta)


def fill_goal(goal: Any, pose: Pose, frame: str) -> Any:
    """The goal with a target in place of the names that it holds as its values.

    ``$x`` and ``$y`` are in meters, ``$theta`` is the heading in radians, ``$qz`` and ``$qw``
    are the same heading as a quaternion, and ``$frame`` is the frame of the map.

    Raises:
        ValueError: A value starts with ``$`` and is none of these names.
    """
    half = pose.theta / 2
    values = {
        "$x": pose.x,
        "$y": pose.y,
        "$theta": pose.theta,
        "$qz": math.sin(half),
        "$qw": math.cos(half),
        "$frame": frame,
    }

    def fill(part: Any) -> Any:
        if isinstance(part, Mapping):
            return {key: fill(value) for key, value in part.items()}
        if isinstance(part, list):
            return [fill(value) for value in part]
        if isinstance(part, str) and part.startswith("$"):
            if part not in values:
                raise ValueError(f"{part!r} is none of the names {', '.join(values)}")
            return values[part]
        return part

    return fill(goal)


def check_goal(goal: Any) -> None:
    """Refuse a goal that would drive the robot elsewhere than to its target.

    Raises:
        ValueError: The goal leaves out the position or the heading, or holds an unknown name.
    """
    fill_goal(goal, Pose(0.0, 0.0, 0.0), "map")
    text = json.dumps(goal)
    if not all(f'"{name}"' in text for name in ("$x", "$y")):
        raise ValueError("the goal needs the values $x and $y")
    if '"$theta"' not in text and not all(f'"{name}"' in text for name in ("$qz", "$qw")):
        raise ValueError("the goal needs the value $theta, or both $qz and $qw")


@component(NAVIGATION_PROFILE)
class RosbridgeNavigation(Component):
    """Navigation of one robot.

    Args:
        connection: The connection to the robot, shared with its other components.
        action: The action that drives the robot.
        action_type: The type of the action.
        goal: The goal of the action, which ``fill_goal`` fills with each target.
        frame: The frame of the poses, the map.
        places: The poses that a target may name, by their names.
    """

    def __init__(
        self,
        connection: RosbridgeConnection,
        *,
        action: str = "/navigate_to_pose",
        action_type: str = "nav2_msgs/action/NavigateToPose",
        goal: Mapping[str, Any] = NAV2_GOAL,
        frame: str = "map",
        places: Mapping[str, Pose] | None = None,
    ) -> None:
        self._connection = self.uses(connection)
        self._action = action
        self._action_type = action_type
        self._goal_message = goal
        self._frame = frame
        self._places = dict(places or {})
        connection.advertise(HEARTBEAT, "std_msgs/msg/Bool")
        # Set while the component is not suspended.
        self._resumed = asyncio.Event()
        self._resumed.set()
        # How many suspends and stops ran, so a start knows why its drive ended.
        self._suspends = 0
        self._stops = 0
        # How a start ends that a stop, or a suspend that failed, ended.
        self._stop_status = CompletedStatus.ABORT
        # The drive to one target and its goal on the robot. It outlives a start that the
        # engine cancels, until the robot has stopped.
        self._drive: asyncio.Task[None] | None = None
        self._goal: Goal | None = None
        # The end of a drive whose start is gone, held so that it runs to its end.
        self._stopping: asyncio.Task[None] | None = None
        # The time_limit of the running start.
        self._limit: asyncio.Timeout | None = None

    async def disconnect(self) -> None:
        """Stop the robot, if a drive still runs."""
        await self._halt_quietly()

    # -- Commands --------------------------------------------------------------------------

    @command("set_parameter")
    async def check(self, values: Mapping[str, Any]) -> None:
        """Refuse a target that is neither a place nor a pose, a negative time_limit and an
        unknown routing_policy.

        Raises:
            ValueError: A value is refused.
        """
        if "time_limit" in values and values["time_limit"] < 0:
            raise ValueError(f"time_limit is in seconds, 0 or more, not {values['time_limit']}")
        if "routing_policy" in values and values["routing_policy"] not in ROUTING_POLICIES:
            raise ValueError(
                f"routing_policy is 'time' or 'distance', not {values['routing_policy']!r}"
            )
        if "target_positions" in values:
            if not values["target_positions"]:
                raise ValueError("target_positions is empty")
            for text in values["target_positions"]:
                self._resolve(text)

    @command("start")
    async def start(self) -> None:
        """Drive to each target in turn, until the last.

        Raises:
            CommandFailed: ERROR when there are no targets, the watchdog is missing, a drive
                or a suspend failed or the connection was lost; TIMEOUT when time_limit
                passed; ABORT when a stop ended it.
        """
        targets: list[str] = list(self.parameters.get("target_positions") or [])
        if not targets:
            raise CommandFailed(CompletedStatus.ERROR, "Set target_positions first")
        stops = self._stops
        time_limit: int = self.parameters.get("time_limit", 0)
        try:
            async with asyncio.timeout(time_limit if time_limit > 0 else None) as limit:
                self._limit = limit
                await self._visit(targets, stops)
        except TimeoutError:
            if not limit.expired():
                raise
            await self._halt_quietly()
            raise CommandFailed(
                CompletedStatus.TIMEOUT,
                f"The robot did not reach its last target within {time_limit} s",
            ) from None
        finally:
            self._limit = None
            if self._stops == stops:
                # A start that ended by itself leaves no suspension behind. After a stop, a
                # suspension belongs to the start that follows.
                self._resumed.set()

    @command("stop")
    async def stop(self) -> None:
        """Cancel the drive of this component, and wait until the robot has stopped it."""
        self._stops += 1
        self._stop_status = CompletedStatus.ABORT
        self._resumed.set()
        try:
            await self._halt()
        except ConnectionError as exc:
            raise CommandFailed(CompletedStatus.ERROR, str(exc)) from exc

    @command("suspend")
    async def suspend(self) -> None:
        """Cancel the drive of the running start on the robot, and hold the start."""
        self._resumed.clear()
        self._suspends += 1
        limit = self._limit
        try:
            await self._halt()
        except ConnectionError as exc:
            # The engine lifts the hold of a suspend that fails, so the start ends as well,
            # since a new goal would keep the watchdog from canceling this one.
            self._stops += 1
            self._stop_status = CompletedStatus.ERROR
            self._resumed.set()
            raise CommandFailed(CompletedStatus.ERROR, str(exc)) from exc
        if limit is not None and limit.expired():
            # The start ended meanwhile, and the engine would hold every later one.
            raise CommandFailed(CompletedStatus.ERROR, "time_limit passed while the robot stopped")

    @command("resume")
    async def resume(self) -> None:
        """Let the start drive again, to the target it was driving to."""
        self._resumed.set()

    @event("reached_target")
    async def reached_target(self) -> None:
        """Nothing to start: ``start`` emits the event at each target."""

    # -- Driving ---------------------------------------------------------------------------

    def _resolve(self, text: str) -> Pose:
        pose = self._places.get(text.strip()) or parse_pose(text)
        if pose is None:
            known = ", ".join(sorted(self._places)) or "none"
            raise ValueError(
                f"{text!r} is neither a pose x,y,theta nor a place of the settings: {known}"
            )
        return pose

    async def _visit(self, targets: Sequence[str], stops: int) -> None:
        """Resolve every target first, then drive to each one."""
        try:
            poses = [self._resolve(text) for text in targets]
        except ValueError as exc:
            raise CommandFailed(CompletedStatus.ERROR, str(exc)) from exc
        last = len(targets) - 1
        for index, (text, pose) in enumerate(zip(targets, poses, strict=True)):
            await self._drive_to(text, pose, stops)
            logger.info("The robot reached %s", text)
            if not self._resumed.is_set():
                # The engine drops the events of a suspended component.
                await self._wait_resumed(stops)
                # It lifts its hold just after the handler of ``resume``, so let it do so first.
                await asyncio.sleep(0)
            self.emit("reached_target", target=text, is_final_target=index == last)

    async def _drive_to(self, text: str, pose: Pose, stops: int) -> None:
        """Drive to one target, again after each suspension, until the robot is there."""
        while True:
            await self._wait_resumed(stops)
            suspends = self._suspends
            # The drive of a start that this one replaced may still be stopping.
            await self._halt_quietly()
            try:
                await self._require_watchdog()
            except CommandFailed:
                # The engine never lifts the suspension of a start that failed, so a suspended
                # start asks again on resume.
                if self._stops == stops and self._suspends == suspends:
                    raise
            if self._stops != stops or self._suspends != suspends:
                continue  # A stop or a suspend came meanwhile, with no drive to cancel yet.
            self._drive = drive = asyncio.create_task(self._run_goal(pose))
            try:
                await asyncio.wait({drive})
            except asyncio.CancelledError:
                # The engine canceled the start, or its time_limit passed: stop the robot.
                self._stopping = asyncio.create_task(self._halt_quietly())
                raise
            if not drive.cancelled() and drive.exception() is None:
                return
            if self._stops != stops:
                raise CommandFailed(self._stop_status, f"Stopped the drive to {text}")
            if self._suspends != suspends:
                continue  # The suspend canceled the drive, which starts again on resume.
            reason = "it was canceled" if drive.cancelled() else drive.exception()
            raise CommandFailed(CompletedStatus.ERROR, f"The drive to {text} failed: {reason}")

    async def _run_goal(self, pose: Pose) -> None:
        """Send one goal, and keep the heartbeat up until the robot has ended it.

        The last word of the heartbeat tells the watchdog that the robot stands, so it follows
        a goal that succeeded or was canceled alone. A robot that refused the goal may still
        drive to the one before, and one that aborted it to another one, so the heartbeat stops
        with no last word then, as without an answer, and the watchdog cancels every goal.

        Raises:
            ConnectionError: The connection was lost.
            RuntimeError: The robot refused the goal, failed or canceled it.
        """
        message = fill_goal(self._goal_message, pose, self._frame)
        await self._connection.publish(HEARTBEAT, {"data": True})
        beats = asyncio.create_task(self._beat())
        try:
            self._goal = goal = await self._connection.send_goal(
                self._action, self._action_type, message
            )
            answer = await goal.result
        finally:
            self._goal = None
            beats.cancel()
        if not answer.get("result"):
            raise RuntimeError(str(answer.get("values")))
        status = answer.get("status")
        if status in (_SUCCEEDED, _CANCELED):
            with contextlib.suppress(ConnectionError):
                await self._connection.publish(HEARTBEAT, {"data": False})
        if status != _SUCCEEDED:
            raise RuntimeError(f"the robot gave up, with the status {status}")

    async def _beat(self) -> None:
        with contextlib.suppress(ConnectionError):
            while True:
                await asyncio.sleep(_BEAT)
                await self._connection.publish(HEARTBEAT, {"data": True})

    async def _halt(self) -> None:
        """Cancel the running drive, and wait until the robot has ended it.

        Raises:
            ConnectionError: The robot did not confirm in time, or the connection was lost.
                The heartbeat has stopped then, so the watchdog cancels the goal.
        """
        drive = self._drive
        if drive is None or drive.done():
            return
        goal = self._goal
        try:
            async with asyncio.timeout(self._connection.timeout):
                while goal is not None and not drive.done():
                    await self._connection.cancel_goal(goal)
                    await asyncio.wait({drive}, timeout=_CANCEL_AGAIN)
            if goal is not None:
                if drive.cancelled():
                    raise ConnectionError("Another command gave up on the robot")
                if isinstance(lost := drive.exception(), ConnectionError):
                    raise lost
        except (TimeoutError, ConnectionError) as exc:
            raise ConnectionError(
                "The robot did not confirm that it stopped, so its goal watchdog stops it"
            ) from exc
        finally:
            # Also ends a drive whose goal was just being sent.
            if not drive.done():
                drive.cancel()
                await asyncio.wait({drive})

    async def _halt_quietly(self) -> None:
        """Cancel the running drive, and leave a robot that does not answer to its watchdog."""
        try:
            await self._halt()
        except ConnectionError as exc:
            logger.warning("%s", exc)

    async def _wait_resumed(self, stops: int) -> None:
        """Wait while the component is suspended. The time_limit pauses meanwhile."""
        if not self._resumed.is_set():
            loop = asyncio.get_running_loop()
            limit, remaining = self._limit, None
            if limit is not None and not limit.expired() and (when := limit.when()) is not None:
                remaining = when - loop.time()
                limit.reschedule(None)
            try:
                await self._resumed.wait()
            finally:
                if limit is not None and remaining is not None and not limit.expired():
                    limit.reschedule(loop.time() + remaining)
        if self._stops != stops:
            raise CommandFailed(self._stop_status, "Stopped")

    async def _require_watchdog(self) -> None:
        """Refuse to drive a robot that nothing would stop if this adapter went away."""
        try:
            answer = await self._connection.call_service(
                "/rosapi/get_param",
                "rosapi_msgs/srv/GetParam",
                {"name": f"{WATCHDOG}:actions", "default_value": ""},
            )
            actions = json.loads(answer.get("value") or "null") or []
        except (ConnectionError, RuntimeError, ValueError) as exc:
            raise CommandFailed(
                CompletedStatus.ERROR, f"Could not ask the robot about its goal watchdog: {exc}"
            ) from exc
        if self._action not in actions:
            raise CommandFailed(
                CompletedStatus.ERROR,
                f"No goal watchdog guards {self._action} on the robot, so nothing would stop "
                "it if this adapter went away. Start 'goal_watchdog_default.launch.xml' of "
                "the package 'openrosde_launch' there",
            )
