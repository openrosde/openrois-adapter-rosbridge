"""The pose of the robot, from the transforms that it publishes on ``/tf``."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

from openrois_adapter_rosbridge.components.connection import Message, RosbridgeConnection

__all__ = ["Pose", "Transform", "TransformListener"]

type Vector = tuple[float, float, float]
type Quaternion = tuple[float, float, float, float]

#: What tf2 listens to ``/tf_static`` with. It also gets what was published before it listened.
_STATIC_QOS: Message = {"durability": "transient_local", "reliability": "reliable", "depth": 100}


@dataclass(frozen=True)
class Transform:
    """Where a child frame is in its parent frame: a rotation ``x,y,z,w`` and a translation."""

    translation: Vector
    rotation: Quaternion

    def __matmul__(self, other: Transform) -> Transform:
        """The transform of ``other``'s child in the parent of this one."""
        x, y, z = _rotate(self.rotation, other.translation)
        tx, ty, tz = self.translation
        return Transform((tx + x, ty + y, tz + z), _multiply(self.rotation, other.rotation))


@dataclass(frozen=True)
class Pose:
    """A pose on the plane of a map: x and y in meters, theta in radians."""

    x: float
    y: float
    theta: float


def _multiply(a: Quaternion, b: Quaternion) -> Quaternion:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _rotate(q: Quaternion, v: Vector) -> Vector:
    x, y, z, w = q
    rotated = _multiply(_multiply(q, (*v, 0.0)), (-x, -y, -z, w))
    return rotated[:3]


def _yaw(q: Quaternion) -> float:
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class TransformListener:
    """Follows ``/tf`` and ``/tf_static``, and composes the pose of one frame in another.

    Args:
        connection: The connection to the robot.
        max_age: Seconds after which a transform of ``/tf`` that no longer comes is too old.
            The age counts from its arrival, since the clock of a simulation is its own.
    """

    def __init__(self, connection: RosbridgeConnection, *, max_age: float = 5.0) -> None:
        self._max_age = max_age
        # The parent, the transform, and the arrival of each child, with no arrival when static.
        self._links: dict[str, tuple[str, Transform, float | None]] = {}
        # Names that ROS 1 and ROS 2 both know.
        connection.subscribe("/tf", "tf2_msgs/TFMessage", self._receive)
        connection.subscribe(
            "/tf_static", "tf2_msgs/TFMessage", self._receive_static, qos=_STATIC_QOS
        )
        connection.on_loss(self._links.clear)

    def pose(self, parent: str, child: str) -> tuple[Pose, float]:
        """The pose of the frame ``child`` in the frame ``parent``, and its age in seconds.

        The age is that of its oldest transform of ``/tf``, 0 when every one is static.

        Raises:
            LookupError: The robot does not publish it, or no longer does.
        """
        now = time.monotonic()
        total = Transform((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        age = 0.0
        frame = child
        seen: set[str] = set()
        while frame != parent:
            link = self._links.get(frame)
            if link is None or frame in seen:
                raise LookupError(f"The robot publishes no pose of {child!r} in {parent!r}")
            seen.add(frame)
            above, transform, arrival = link
            if arrival is not None:
                age = max(age, now - arrival)
                if now - arrival > self._max_age:
                    raise LookupError(
                        f"The last pose of {frame!r} in {above!r} is {now - arrival:.0f} s old"
                    )
            total = transform @ total
            frame = above
        return Pose(total.translation[0], total.translation[1], _yaw(total.rotation)), age

    def _receive(self, message: Message) -> None:
        self._store(message, time.monotonic())

    def _receive_static(self, message: Message) -> None:
        self._store(message, None)

    def _store(self, message: Message, arrival: float | None) -> None:
        for item in message["transforms"]:
            t, r = item["transform"]["translation"], item["transform"]["rotation"]
            values = [float(v) for v in (t["x"], t["y"], t["z"], r["x"], r["y"], r["z"], r["w"])]
            if not all(math.isfinite(v) for v in values):
                continue
            tx, ty, tz, rx, ry, rz, rw = values
            # The frames of ROS 1 may start with a slash.
            child = str(item["child_frame_id"]).lstrip("/")
            parent = str(item["header"]["frame_id"]).lstrip("/")
            self._links[child] = (parent, Transform((tx, ty, tz), (rx, ry, rz, rw)), arrival)
