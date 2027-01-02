# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/2.0.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- The component Reaction runs the named skills of a robot, such as the motions of an arm with MoveIt, and the adapter connects to robots on ROS 1 (#10).
- On ROS 1, the adapter reads `/tf` under both names of its message type, since the simulated HSR publishes it as `tf/tfMessage`, which `rosbridge` refuses to a client that asks for `tf2_msgs/TFMessage` (#10).
- A `Dockerfile` builds an image of the adapter with the gateway of OpenRoIS and its MCP server (#10).

## [0.2.0-alpha.1] - 2026-12-31

The first version of the adapter, which goes with OpenRoIS 0.2.
It is an alpha: it may still change, and it has never driven a real robot, only the simulated TurtleBot3 and the simulated Kachaka of OpenRoSDE.
The gateway of OpenRoIS 0.2 takes up to 50 seconds to notice an application whose machine lost its network, and a robot drives on meanwhile, so keep a person beside a real one, with its emergency stop at hand.

### Added

- The adapter connects a robot of ROS behind `rosbridge` to OpenRoIS with the components System Information and Navigation, and one YAML file describes each robot (openrosde/openrosde#26).
- The settings describe the goal of a robot whose action is not that of Nav2 (#3).
- The adapter keeps a robot stopped after a suspend, and refuses to drive one without the goal watchdog of OpenRoSDE (#2).
- The adapter stays experimental, since it has never driven a real robot (#4).

[Unreleased]: https://github.com/openrosde/openrois-adapter-rosbridge/compare/v0.2.0-alpha.1...dev
[0.2.0-alpha.1]: https://github.com/openrosde/openrois-adapter-rosbridge/releases/tag/v0.2.0-alpha.1
