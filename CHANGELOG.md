# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/2.0.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- The adapter connects a robot of ROS behind `rosbridge` to OpenRoIS with the components System Information and Navigation, and one YAML file describes each robot (openrosde/openrosde#26).
- The settings describe the goal of a robot whose action is not that of Nav2 (#3).
- The adapter keeps a robot stopped after a suspend, and refuses to drive one without the goal watchdog of OpenRoSDE (#2).
- The adapter stays experimental, since it has never driven a real robot (#4).

[Unreleased]: https://github.com/openrosde/openrois-adapter-rosbridge/commits/dev
