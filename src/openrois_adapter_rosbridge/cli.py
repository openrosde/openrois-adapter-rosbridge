"""The ``openrois-adapter-rosbridge`` command: one robot of ROS behind an OpenRoIS gateway.

The adapter builds an ``Engine`` with the components of one robot, shares one connection to
its ``rosbridge`` between them, and serves the engine to a gateway with ``GatewayClient``,
reconnecting whenever the connection drops::

    # A robot whose rosbridge runs on this machine, with the settings of a TurtleBot3
    openrois-adapter-rosbridge --config robots/turtlebot3-ros2.yaml

    # A simulated robot on this machine, without ROS, started with
    # python -m openrois_adapter_rosbridge.simulated_robot
    openrois-adapter-rosbridge --config robots/turtlebot3-ros2.yaml

The components are ``<engine id>/system_information``, which only reads, and
``<engine id>/navigation``, which moves the robot and exists only when the settings have a
section ``navigation``.

The settings come from the engine's adapter loader: the defaults of ``RosbridgeConfig``,
then the file named by ``--config`` or ``OPENROIS_ADAPTER_CONFIG``, then the
``OPENROIS_ADAPTER_*`` environment variables, then the flags. The token for a gateway with
authentication comes from ``OPENROIS_ADAPTER_GATEWAY_TOKEN`` and has no flag, which would
show it in the process list.
"""

from __future__ import annotations

import contextlib
import logging
import os
import sys
from collections.abc import Mapping, Sequence
from typing import Any

from openrois.engine import Engine, WsClient
from openrois.engine.config import AdapterConfig, ConfigError, load_adapter_config
from pydantic import BaseModel, ConfigDict, Field, field_validator
from websockets.asyncio.client import ClientConnection

from openrois_adapter_rosbridge.components import (
    Pose,
    RosbridgeConnection,
    RosbridgeNavigation,
    RosbridgeSystemInformation,
)
from openrois_adapter_rosbridge.components.connection import parse_address
from openrois_adapter_rosbridge.components.navigation import NAV2_GOAL, check_goal, parse_pose

__all__ = [
    "ConnectionSettings",
    "GatewayClient",
    "NavigationSettings",
    "PoseSettings",
    "RosbridgeConfig",
    "build_engine",
    "load_config",
    "main",
]

logger = logging.getLogger("openrois_adapter_rosbridge")

DESCRIPTION = "Serve one robot behind rosbridge to an OpenRoIS gateway."


class _Section(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class ConnectionSettings(_Section):
    """How the adapter reaches ``rosbridge``, and how soon it notices a lost link."""

    timeout: float = Field(default=5.0, gt=0, description="Seconds to wait for an answer.")
    retry: float = Field(default=3.0, gt=0, description="Seconds between two attempts to connect.")
    lost_after: float = Field(
        default=4.0,
        gt=0,
        description="Seconds without an answer after which the connection counts as lost.",
    )


class PoseSettings(_Section):
    """Where the robot publishes its pose, as transforms."""

    map_frame: str = Field(default="map", min_length=1, description="The frame of the map.")
    robot_frame: str = Field(
        default="base_footprint", min_length=1, description="The frame of the robot."
    )
    max_age: float = Field(
        default=5.0, gt=0, description="Seconds after which a pose that no longer comes is old."
    )


class NavigationSettings(_Section):
    """The Navigation component, which moves the robot."""

    action: str = Field(
        default="/navigate_to_pose",
        pattern="^/",
        description="The action that drives the robot, that of Nav2 by default.",
    )
    action_type: str = Field(
        default="nav2_msgs/action/NavigateToPose",
        pattern="^[^/]+/action/[^/]+$",
        description="The type of the action.",
    )
    goal: dict[str, Any] = Field(
        default_factory=lambda: dict(NAV2_GOAL),
        description="The goal of the action, with $x, $y and $theta where a target goes.",
    )
    places: dict[str, str] = Field(
        default_factory=dict,
        description="Poses x,y,theta on the map that a target may name, by their names.",
    )

    @field_validator("goal")
    @classmethod
    def _goal_holds_the_target(cls, value: dict[str, Any]) -> dict[str, Any]:
        check_goal(value)
        return value

    @field_validator("places")
    @classmethod
    def _places_are_poses(cls, value: dict[str, str]) -> dict[str, str]:
        for name, text in value.items():
            if not name.strip() or name != name.strip():
                raise ValueError(f"the name {name!r} is empty or has spaces around it")
            if parse_pose(text) is None:
                raise ValueError(f"the place {name!r} is not a pose x,y,theta: {text!r}")
        return value

    def poses(self) -> dict[str, Pose]:
        """The places as poses."""
        found = {name: parse_pose(text) for name, text in self.places.items()}
        return {name: pose for name, pose in found.items() if pose is not None}


class RosbridgeConfig(AdapterConfig):
    """The settings of one robot.

    ``robot_address`` is where its ``rosbridge`` is: ``host``, ``host:port`` or a ``ws://``
    URL, with the port 9090 when none is given. Without a section ``navigation``, the
    adapter only reads.
    """

    robot_address: str = "127.0.0.1:9090"
    connection: ConnectionSettings = ConnectionSettings()
    pose: PoseSettings = PoseSettings()
    navigation: NavigationSettings | None = None


class GatewayClient(WsClient):
    """A client of the gateway that notices a gateway gone silent, such as after a power cut.

    Without it, the connection counts as lost only after the 40 s of ``websockets``, and the
    robot drives on meanwhile. It also lifts the suspension of a start that ended with the
    connection, which OpenRoIS 0.2 keeps, so that the robot takes the next start.

    Args:
        engine: The engine to serve.
        gateway_url: Where the gateway is.
        token: The token for a gateway with authentication.
        lost_after: Seconds without an answer after which the connection counts as lost.
    """

    def __init__(
        self, engine: Engine, gateway_url: str, *, token: str | None = None, lost_after: float
    ) -> None:
        super().__init__(engine, gateway_url, token=token)
        self._lost_after = lost_after

    async def _connect(self) -> ClientConnection:
        connection = await super()._connect()
        # OpenRoIS has no setting for the pings, so they start again with shorter waits.
        if connection.keepalive_task is not None:
            connection.keepalive_task.cancel()
        connection.ping_interval = connection.ping_timeout = self._lost_after / 2
        # A silent gateway confirms no close either.
        connection.close_timeout = 1.0
        connection.start_keepalive()
        return connection

    async def _serve(self, connection: ClientConnection) -> None:
        try:
            await super()._serve(connection)
        finally:
            # OpenRoIS has no call for this, so a later 0.2 release may name it otherwise.
            with contextlib.suppress(AttributeError):
                components = self._engine._local
                for hosted in components._hosted.values():
                    if not hosted.started:
                        components._lift(hosted, aborted=False)


def build_engine(config: RosbridgeConfig) -> Engine:
    """The engine of one robot, with its components on one shared connection."""
    settings = config.connection
    connection = RosbridgeConnection(
        config.robot_address,
        timeout=settings.timeout,
        retry=settings.retry,
        lost_after=settings.lost_after,
    )
    engine = Engine(config.engine_id)
    engine.add_component(
        "system_information",
        RosbridgeSystemInformation(
            connection,
            map_frame=config.pose.map_frame,
            robot_frame=config.pose.robot_frame,
            max_age=config.pose.max_age,
        ),
    )
    if config.navigation is not None:
        engine.add_component(
            "navigation",
            RosbridgeNavigation(
                connection,
                action=config.navigation.action,
                action_type=config.navigation.action_type,
                goal=config.navigation.goal,
                frame=config.pose.map_frame,
                places=config.navigation.poses(),
            ),
        )
    return engine


def load_config(
    argv: Sequence[str] | None = None, environ: Mapping[str, str] | None = None
) -> RosbridgeConfig:
    """The settings, from the defaults, the YAML file, the environment and the flags.

    Raises:
        ConfigError: The file cannot be read, or a setting is invalid.
        SystemExit: For an unknown flag or ``--help``.
    """
    config = load_adapter_config(
        RosbridgeConfig,
        argv,
        os.environ if environ is None else environ,
        description=DESCRIPTION,
    )
    try:
        parse_address(config.robot_address)
    except ValueError as exc:
        raise ConfigError(f"Invalid configuration:\n  robot_address: {exc}") from exc
    return config


def main(argv: Sequence[str] | None = None) -> None:
    """Load the settings and serve the gateway until Ctrl+C."""
    try:
        config = load_config(argv)
    except ConfigError as exc:
        print(exc, file=sys.stderr)
        sys.exit(2)
    logging.basicConfig(
        level=config.log_level.upper(), format="%(asctime)s %(levelname)s %(name)s: %(message)s"
    )
    logger.info(
        "Serving the robot at %s as %s to %s, %s",
        config.robot_address,
        config.engine_id,
        config.gateway_url,
        "reading only" if config.navigation is None else "with its navigation",
    )
    GatewayClient(
        build_engine(config),
        config.gateway_url,
        token=config.gateway_token,
        lost_after=config.connection.lost_after,
    ).run()
