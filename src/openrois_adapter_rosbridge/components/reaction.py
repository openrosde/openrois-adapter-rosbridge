"""Reaction for a robot behind ``rosbridge``: the named skills of its settings.

RoIS has no component for the arm of a robot, and leaves the meaning of ``reaction_ref`` to
the robot. Here it names a skill, which is one goal of an action with a fixed message: a
motion of an arm to a pose of its joints, which ``moveit_skill`` describes for MoveIt, or any
other action of the robot, such as that of a gripper or of a head.

``start`` runs the skill, and ends when the robot has done it. ``stop``, or a new ``start``,
cancels it, and ``stop`` waits until the robot has stopped. ``available_reactions`` lists the
skills. A client only ever picks a name, so it cannot send the robot anywhere else.

``start`` refuses to move a robot without the goal watchdog, as ``goals`` says.
"""

from __future__ import annotations

import asyncio
import logging
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

from openrois.components.core import CommandFailed, Component, command, component, query
from openrois.interfaces.components import REACTION_PROFILE
from openrois.interfaces.service import CompletedStatus

from openrois_adapter_rosbridge.components.connection import Message, RosbridgeConnection
from openrois_adapter_rosbridge.components.goals import GoalRunner, Heartbeat

__all__ = ["RosbridgeReaction", "Skill", "holds", "moveit_skill"]

logger = logging.getLogger(__name__)

#: The value of moveit_msgs/MoveItErrorCodes that tells a success.
_MOVEIT_SUCCESS = 1

#: How far from its goal a joint may end, in radians or in meters.
_JOINT_TOLERANCE = 0.01

#: Seconds that MoveIt may plan.
_PLANNING_TIME = 5.0


@dataclass(frozen=True)
class Skill:
    """One goal of an action, with a fixed message."""

    action: str
    action_type: str
    goal: Mapping[str, Any] = field(default_factory=dict)
    #: The values that the result has to hold, beside the success of the action itself.
    result: Mapping[str, Any] = field(default_factory=dict)


def moveit_skill(
    action: str,
    action_type: str,
    *,
    group: str,
    joints: Mapping[str, float],
    velocity_scaling: float,
    acceleration_scaling: float,
) -> Skill:
    """The skill that moves a planning group of MoveIt to a pose of its joints.

    The two factors apply to the limits of the joints, and MoveIt takes an unset one as the
    top speed or as almost none, depending on its version, so a caller always gives them.
    """
    constraints = [
        {
            "joint_name": name,
            "position": position,
            "tolerance_above": _JOINT_TOLERANCE,
            "tolerance_below": _JOINT_TOLERANCE,
            "weight": 1.0,
        }
        for name, position in joints.items()
    ]
    # An empty state that is not a difference would stand for a robot with every joint at zero.
    unchanged = {"is_diff": True}
    goal = {
        "request": {
            "group_name": group,
            "num_planning_attempts": 1,
            "allowed_planning_time": _PLANNING_TIME,
            "max_velocity_scaling_factor": velocity_scaling,
            "max_acceleration_scaling_factor": acceleration_scaling,
            "start_state": unchanged,
            "goal_constraints": [{"joint_constraints": constraints}],
        },
        "planning_options": {
            "plan_only": False,
            "planning_scene_diff": {"is_diff": True, "robot_state": unchanged},
        },
    }
    return Skill(action, action_type, goal, {"error_code": {"val": _MOVEIT_SUCCESS}})


def holds(message: Any, expected: Any) -> bool:
    """Whether a message holds every expected value, at any depth."""
    if isinstance(expected, Mapping):
        return isinstance(message, Mapping) and all(
            name in message and holds(message[name], value) for name, value in expected.items()
        )
    return bool(message == expected)


@component(REACTION_PROFILE)
class RosbridgeReaction(Component):
    """Reaction of one robot.

    Args:
        connection: The connection to the robot, shared with its other components.
        skills: The skills that ``reaction_ref`` may name, by their names.
        time_limit: Seconds after which a skill that has not ended is canceled.
        heartbeat: The heartbeat of the adapter, when another component moves the robot too.
    """

    def __init__(
        self,
        connection: RosbridgeConnection,
        *,
        skills: Mapping[str, Skill],
        time_limit: float = 60.0,
        heartbeat: Heartbeat | None = None,
    ) -> None:
        self.uses(connection)
        self._skills = dict(skills)
        self._time_limit = time_limit
        for skill in self._skills.values():
            connection.use_action(skill.action, skill.action_type)
        self._goals = GoalRunner(connection, heartbeat or Heartbeat(connection))
        # How many stops ran, so a start knows why its skill ended.
        self._stops = 0

    async def disconnect(self) -> None:
        """Stop the robot, if a skill still runs."""
        await self._goals.halt_quietly()

    @query("available_reactions")
    async def available_reactions(self) -> dict[str, object]:
        """The names of the skills."""
        return {"available_reactions": list(self._skills)}

    @command("set_parameter")
    async def check(self, values: Mapping[str, Any]) -> None:
        """Refuse a ``reaction_ref`` that names no skill.

        Raises:
            ValueError: No skill has this name.
        """
        if "reaction_ref" in values:
            self._find(values["reaction_ref"])

    @command("start")
    async def start(self) -> None:
        """Run the skill of ``reaction_ref`` until the robot has done it.

        Raises:
            CommandFailed: ERROR when no skill is set, the watchdog is missing, the robot failed
                or the connection was lost; TIMEOUT when the skill took too long; ABORT when a
                stop ended it.
        """
        name = self.parameters.get("reaction_ref")
        if not name:
            raise CommandFailed(CompletedStatus.ERROR, "Set reaction_ref first")
        skill = self._find(name)
        stops = self._stops
        # The skill of a start that this one replaced may still be stopping.
        await self._goals.halt_quietly()
        await self._goals.require_watchdog(skill.action)
        if self._stops != stops:
            raise CommandFailed(CompletedStatus.ABORT, f"Stopped before {name}")
        task = self._goals.send(skill.action, skill.action_type, dict(skill.goal))
        try:
            async with asyncio.timeout(self._time_limit):
                await self._goals.finish(task)
        except TimeoutError:
            await self._goals.halt_quietly()
            raise CommandFailed(
                CompletedStatus.TIMEOUT, f"{name} did not end within {self._time_limit:g} s"
            ) from None
        if self._stops != stops and (task.cancelled() or task.exception() is not None):
            raise CommandFailed(CompletedStatus.ABORT, f"Stopped {name}")
        self._check_end(name, skill, task)
        logger.info("The robot has done %s", name)

    @command("stop")
    async def stop(self) -> None:
        """Cancel the skill of this component, and wait until the robot has stopped it."""
        self._stops += 1
        try:
            await self._goals.halt()
        except ConnectionError as exc:
            raise CommandFailed(CompletedStatus.ERROR, str(exc)) from exc

    def _find(self, name: str) -> Skill:
        skill = self._skills.get(name)
        if skill is None:
            raise ValueError(f"No skill is named {name!r}. See available_reactions")
        return skill

    def _check_end(self, name: str, skill: Skill, task: asyncio.Task[Message]) -> None:
        reason: object = None
        if task.cancelled():
            reason = "it was canceled"
        elif (error := task.exception()) is not None:
            reason = error
        elif not holds(task.result(), skill.result):
            reason = f"its result is {task.result()}"
        if reason is not None:
            raise CommandFailed(CompletedStatus.ERROR, f"{name} failed: {reason}")
