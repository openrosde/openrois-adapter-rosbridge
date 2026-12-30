<p align="center">
  <a href="https://openrosde.org/">
    <img src="https://raw.githubusercontent.com/openrosde/.github/main/profile/assets/openrosde-logo.svg" alt="OpenRoSDE logo" width="96" height="96">
  </a>
</p>

# OpenRoIS Adapter for rosbridge

[![Check Adapter](https://github.com/openrosde/openrois-adapter-rosbridge/actions/workflows/check-adapter.yml/badge.svg?branch=main)](https://github.com/openrosde/openrois-adapter-rosbridge/actions/workflows/check-adapter.yml)
[![Python 3.12+](https://img.shields.io/badge/Python_3.12+-Language-blue?logo=python&logoColor=white)](https://www.python.org/)
[![ROS 2 Lyrical](https://img.shields.io/badge/ROS_2_Lyrical-Framework-blue?logo=ros&logoColor=white)](https://docs.ros.org/en/lyrical/)
[![OpenRoIS](https://img.shields.io/badge/OpenRoIS-Adapter-blue)](https://openrois.org/)

[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-green)](LICENSE)

This adapter connects a robot of ROS to [OpenRoIS](https://openrois.org/), an open-source middleware for the [OMG RoIS Framework 2.0](https://www.omg.org/spec/RoIS/2.0).
It speaks to the robot through [`rosbridge`](https://github.com/RobotWebTools/rosbridge_suite), so it needs no installation of ROS, and one YAML file describes each robot.
It was made for the platforms of [OpenRoSDE](https://github.com/openrosde/openrosde), whose sessions have a pane for `rosbridge`.

> [!WARNING]
> The component Navigation moves the robot.
> Only the simulated TurtleBot3 and the simulated Kachaka of OpenRoSDE were ever driven with it, so keep a person beside a real robot, with its emergency stop at hand.

> [!IMPORTANT]
> The platforms on ROS 2 and the goal watchdog are on the branch `feat/run-platforms-on-ros2` of the core of OpenRoSDE, until this pull request brings them into `dev`: https://github.com/openrosde/openrosde/pull/29

## 🧩 Served Components

| Component            | RoIS type         | What it does                                                                                 | Moves the robot |
| -------------------- | ----------------- | -------------------------------------------------------------------------------------------- | --------------- |
| `system_information` | SystemInformation | Reports the pose of the robot on its map, from its transforms, and the status of the engine. | No              |
| `navigation`         | Navigation        | Drives the robot to a place or a pose with an action of ROS 2, that of Nav2 by default.      | Yes             |

- The component `navigation` exists only when the settings have a section `navigation`, so an adapter without it only reads.
- The query `robot_position` answers with an error until the first pose arrives, a moment after the adapter connects, so an application asks again.
- A target is the name of a place of the settings, or a pose on the map as `x,y,theta`, in meters and radians.
- The commands `start`, `stop`, `suspend`, and `resume`, the event `reached_target`, and the parameter `time_limit` work as the profile describes them.
- The parameter `routing_policy` has no effect, since the robot plans its own routes.

## 🚀 Quick Start

Clone the adapter, then install it with a gateway and a simulated robot that needs no ROS:

```bash
git clone https://github.com/openrosde/openrois-adapter-rosbridge.git && cd openrois-adapter-rosbridge/
```

```bash
python3 -m venv .venv && .venv/bin/pip install -e '.[dev]'
```

Start each of the following in a terminal of its own:

```bash
.venv/bin/python -m openrois_adapter_rosbridge.simulated_robot
```

```bash
.venv/bin/openrois-gateway
```

```bash
.venv/bin/openrois-adapter-rosbridge --config robots/turtlebot3-ros2.yaml
```

An OpenRoIS application that connects to `ws://127.0.0.1:8765` then finds `turtlebot3/system_information` and `turtlebot3/navigation`.

For the TurtleBot3 of OpenRoSDE in Gazebo, start its session in place of that robot, and press `l` in the panes of the bringup, the navigation, and `rosbridge`.
Nav2 needs the position of the robot before its first goal, so give it with the tool `2D Pose Estimate` of RViz where the robot stands.
Then start the goal watchdog in a shell of the container:

```bash
ros2 launch openrosde_launch goal_watchdog_default.launch.xml
```

## 🔧 Robot Settings

Each file of `robots/` describes one platform of OpenRoSDE, and a copy of one describes another robot.

| File                                                         | Robot                    | Components                         |
| ------------------------------------------------------------ | ------------------------ | ---------------------------------- |
| [`robots/turtlebot3-ros2.yaml`](robots/turtlebot3-ros2.yaml) | The simulated TurtleBot3 | `system_information`, `navigation` |
| [`robots/kachaka-ros2.yaml`](robots/kachaka-ros2.yaml)       | The simulated Kachaka    | `system_information`, `navigation` |

A file holds these settings:

| Setting                  | Default                           | Meaning                                                                                |
| ------------------------ | --------------------------------- | -------------------------------------------------------------------------------------- |
| `engine_id`              |                                   | The name of the robot in OpenRoIS, required and different for each robot of a gateway. |
| `robot_address`          | `127.0.0.1:9090`                  | Where its `rosbridge` is.                                                              |
| `gateway_url`            | `ws://127.0.0.1:8765`             | Where the OpenRoIS gateway is.                                                         |
| `connection.timeout`     | `5.0`                             | The seconds to wait for an answer.                                                     |
| `connection.retry`       | `3.0`                             | The seconds between two attempts to connect.                                           |
| `connection.lost_after`  | `4.0`                             | The seconds without an answer after which `rosbridge` or the gateway counts as lost.   |
| `pose.map_frame`         | `map`                             | The frame of the map.                                                                  |
| `pose.robot_frame`       | `base_footprint`                  | The frame of the robot.                                                                |
| `pose.max_age`           | `5.0`                             | The seconds after which a pose that no longer comes is too old to report.              |
| `navigation.action`      | `/navigate_to_pose`               | The action that drives the robot.                                                      |
| `navigation.action_type` | `nav2_msgs/action/NavigateToPose` | The type of that action.                                                               |
| `navigation.goal`        | the goal of Nav2                  | The goal of that action, as the next section describes.                                |
| `navigation.places`      | none                              | The poses that a target may name, by their names.                                      |

The token of a gateway with authentication comes from the environment variable `OPENROIS_ADAPTER_GATEWAY_TOKEN`, never from a flag.

### Goals without Nav2

A robot that plans its own path needs no Nav2, since `navigation.goal` describes the goal that its action takes.
The adapter fills these values with each target:

| Value        | Meaning                                                  |
| ------------ | -------------------------------------------------------- |
| `$x`, `$y`   | The position on the map, in meters.                      |
| `$theta`     | The heading, in radians.                                 |
| `$qz`, `$qw` | The same heading, as the last two parts of a quaternion. |
| `$frame`     | The frame of the map, from `pose.map_frame`.             |

The Kachaka takes its command `MOVE_TO_POSE_COMMAND`, for example:

```yaml
navigation:
  action: /kachaka/kachaka_command/execute
  action_type: kachaka_interfaces/action/ExecKachakaCommand
  goal:
    kachaka_command:
      command_type: 13
      move_to_pose_command_x: $x
      move_to_pose_command_y: $y
      move_to_pose_command_yaw: $theta
```

- The adapter refuses settings whose goal leaves out the position or the heading, or names an unknown value.
- The action has to end with success only once the robot is there, and to stop the robot when its goal is canceled.
- Start the goal watchdog for the same action, such as with `actions:="['/kachaka/kachaka_command/execute']"`, since the adapter refuses to drive without it.

## 🛑 Lost Connections

`rosbridge` keeps a goal running after its client disconnects, so a robot could drive on with nobody in control.
The adapter therefore works together with the goal watchdog of OpenRoSDE, a node beside the robot that cancels the goals of a client that goes silent for one second.

| What goes away             | What stops the robot                                                  | How soon                                              |
| -------------------------- | --------------------------------------------------------------------- | ----------------------------------------------------- |
| The application            | The gateway ends its commands, and the adapter cancels the goal.      | At once when it closes, up to 50 s after a power cut  |
| The gateway                | The adapter cancels the goal.                                         | At once when it closes, about 5 s after a power cut   |
| The adapter or its machine | The heartbeat of the adapter ends, and the watchdog cancels the goal. | After one second                                      |
| `rosbridge` or the network | The heartbeat no longer arrives, and the watchdog cancels the goal.   | After one second                                      |

> [!WARNING]
> The gateway of OpenRoIS 0.2 takes up to 50 seconds to notice an application whose machine lost its power or its network, and a robot drives on meanwhile.
> Keep a person beside a real robot, with its emergency stop at hand.

- The adapter asks the robot about the watchdog before it drives to each target, and refuses to drive without it.
- A suspend that the robot does not confirm fails and ends the start, so no new goal follows the one that the watchdog cancels.
- A goal that the robot refuses or aborts ends the heartbeat with no last word, since the robot may drive on to another goal.
- The watchdog then cancels that other goal too, such as one that a person sent from RViz meanwhile, which has to be sent again.
- One watchdog serves one adapter, since it cannot tell the heartbeats of two adapters behind one `rosbridge` apart, so give each robot a `rosbridge` of its own.
- The watchdog is no emergency stop, since it relies on the software of the robot to stop it.
- A watchdog that dies during a drive goes unnoticed until the next target.

## 🧪 Local Checks

```bash
.venv/bin/ruff check . && .venv/bin/ruff format --check . && .venv/bin/mypy && .venv/bin/pytest
```

The tests run against the simulated robot, so they need neither ROS nor a network.
The workflow `.github/workflows/check-adapter.yml` runs the same checks on every pull request.

## 🤝 Contributing Guide

- Open pull requests into `dev`, with commit messages that follow the [Conventional Commits](https://www.conventionalcommits.org/en/v1.0.0/) specification.
- [`AGENTS.md`](AGENTS.md) holds the rules of this repository, for people and AI agents alike.
- The contributing guide of the organization applies here too: [https://github.com/openrosde/.github/blob/main/CONTRIBUTING.md](https://github.com/openrosde/.github/blob/main/CONTRIBUTING.md).
- Report an issue in the GitHub issue tracker: [https://github.com/openrosde/openrois-adapter-rosbridge/issues](https://github.com/openrosde/openrois-adapter-rosbridge/issues).
- Report a security vulnerability privately, as the security policy of the organization describes: [https://github.com/openrosde/.github/blob/main/SECURITY.md](https://github.com/openrosde/.github/blob/main/SECURITY.md).

## 📄 Project License

This project is licensed under the [Apache License 2.0](LICENSE), and [`NOTICE`](NOTICE) names the work that it builds on.
