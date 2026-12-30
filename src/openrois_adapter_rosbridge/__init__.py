"""The OpenRoIS adapter process for a robot that ``rosbridge`` serves.

The adapter builds an ``Engine`` with the components of
``openrois_adapter_rosbridge.components`` for one robot and serves it to an OpenRoIS gateway
with ``WsClient``. It needs no ROS installation, since it speaks the JSON protocol of
``rosbridge``. ``RosbridgeConfig`` holds the settings, one YAML file per robot.
``openrois_adapter_rosbridge.simulated_robot`` plays a robot behind ``rosbridge``, for tests and
for trying the adapter out without ROS.
"""

from openrois_adapter_rosbridge.cli import RosbridgeConfig, build_engine, load_config, main

__all__ = ["RosbridgeConfig", "build_engine", "load_config", "main"]
