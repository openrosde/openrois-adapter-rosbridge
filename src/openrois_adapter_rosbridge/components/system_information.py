"""SystemInformation for a robot behind ``rosbridge``. It only reads.

``robot_position`` is the pose of the robot on its map, which the robot publishes as
transforms: x and y in meters, theta in radians. ``engine_status`` reports the status of the
engine that hosts the component. While ``rosbridge`` is away, the connection raises ERROR on
this component as on the others, and the engine refuses its queries.
"""

from __future__ import annotations

from datetime import UTC, datetime, timedelta

from openrois.components.core import Component, component, query
from openrois.interfaces.components import SYSTEM_INFORMATION_PROFILE

from openrois_adapter_rosbridge.components.connection import RosbridgeConnection
from openrois_adapter_rosbridge.components.transforms import TransformListener

__all__ = ["RosbridgeSystemInformation"]


@component(SYSTEM_INFORMATION_PROFILE)
class RosbridgeSystemInformation(Component):
    """SystemInformation of one robot.

    Args:
        connection: The connection to the robot, shared with its other components.
        map_frame: The frame of the map.
        robot_frame: The frame of the robot on the ground.
        max_age: Seconds after which a pose that no longer comes is too old to report.
    """

    def __init__(
        self,
        connection: RosbridgeConnection,
        *,
        map_frame: str = "map",
        robot_frame: str = "base_footprint",
        max_age: float = 5.0,
    ) -> None:
        self._connection = self.uses(connection)
        self._map_frame = map_frame
        self._robot_frame = robot_frame
        self._transforms = TransformListener(connection, max_age=max_age)
        self._started = datetime.now(UTC)

    async def connect(self) -> None:
        self._started = datetime.now(UTC)

    @query("robot_position")
    async def robot_position(self) -> dict[str, object]:
        """``x,y,theta`` of the robot on its map, in meters and radians, and when it was there.

        Raises:
            LookupError: The robot does not publish its pose, or no longer does.
        """
        pose, age = self._transforms.pose(self._map_frame, self._robot_frame)
        return {
            "position_data": [f"{pose.x:.4f},{pose.y:.4f},{pose.theta:.4f}"],
            "robot_ref": [self.ref.split("/", 1)[0]],
            "timestamp": datetime.now(UTC) - timedelta(seconds=age),
        }

    @query("engine_status")
    async def engine_status(self) -> dict[str, object]:
        """The status of the engine, and when the component connected."""
        return {"operable_time": self._started, "status": self.engine_state()}
