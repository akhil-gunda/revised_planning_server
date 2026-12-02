# Docker

Runs the revised planning server and the trajectory conversion service. MoveIt,
ros2_control and robot_state_publisher are not started here.

## Workshop quick start

Start the workshop from [`tesseract_docker`](https://github.com/akhil-gunda/tesseract_docker/tree/ros2): its README has every command, from cloning to
planning and RViz. It uses the compose file of this folder, so you do not run anything here.

What this folder adds to the workshop:

- `revised_planning_server`: the planning server.
- `trajectory_conversion_service`: runs the package `tesseract_planning_conversions` of this
  repository, which is built into the same image.
- `kinematics_service`: FK, IK and collision checks for the web UI (packages
  `tesseract_planning_kinematics` and `tesseract_planning_kinematics_msgs`).
- `robot_rviz`: RViz with the TesseractWorkbench panel.

Planning requests come from the client, see
[Workshop quick start](../../revised_planning_client_py/README.md#workshop-quick-start) and
[Try other examples](../../revised_planning_client_py/README.md#try-other-examples) in its README.

The rest of this page describes running this repository on its own.

## Images

`Dockerfile` has two stages:

- `tesseract_ros2` → `tesseract_ros2:jazzy-0.35`: the upstream
  `ghcr.io/tesseract-robotics/tesseract_ros2:jazzy-0.35` image plus the packages
  in `dependencies.repos` (typed planning interfaces and the patched
  `tesseract_rosutils`).
- `tesseract_ros2_moveit_simple_planning_server` →
  `tesseract_ros2_moveit_simple_planning_server:jazzy-0.35`: builds
  `revised_planning_server` and `tesseract_planning_conversions` from this
  repository on top of the first stage.

The dependencies are cloned over HTTPS from public repositories; no credentials
are needed during the build.

```sh
export CURRENT_UID="$(id -u):$(id -g)"
docker compose build                                   # final image
docker compose --profile base build tesseract_ros2     # also tag the first stage
```

## Robot configuration

The planning server image contains no robot. The robot comes from a data-only
descriptions image that the robot's repository builds: an ament prefix in
`/opt/robot_descriptions` with the description packages, the MoveIt config (for
the SRDF), the apt description packages they depend on (e.g. `ur_description`)
and `robot.env`, which says how to load the robot. `revised_planning_server` and
`robot_rviz` mount it read-only (Docker image mount). `entrypoint.sh` appends it
to `AMENT_PREFIX_PATH`, so the packages of the planning server image take
precedence, and reads `robot.env`.

Selecting the image selects the robot (`ROBOT_DESCRIPTIONS_IMAGE` in `.env` or the
shell):

```sh
docker compose --profile descriptions build   # in simple_ur_cell/docker or dual_fr3_cell/docker
ROBOT_DESCRIPTIONS_IMAGE=dual_fr3_cell_descriptions:jazzy docker compose up -d --force-recreate revised_planning_server robot_rviz
```

The planning server image is not rebuilt. After rebuilding a descriptions image
under the same tag, recreate the containers too. The URDF has to be the plain
description, without ros2_control (no driver packages are needed).

`robot.env` sets these variables; a value set in `.env` or the shell takes
precedence, an empty one does not:

| Variable | Purpose |
| --- | --- |
| `ROBOT_DESCRIPTION_FILE` | URDF or xacro file. |
| `ROBOT_DESCRIPTION_SEMANTIC_FILE` | SRDF or xacro file. |
| `KINEMATICS_PLUGINS_FILE` | Optional Tesseract kinematics plugin config; replaces the one in the SRDF. |
| `INITIAL_POSITIONS_FILE` | Optional, passed to xacro as `initial_positions_file:=`. |
| `XACRO_ARGS` | Optional extra xacro arguments (`name:=value ...`). |
| `RVIZ_CONFIG_FILE` | Optional `robot_rviz` config; default `revised_planning_server_monitor.rviz`. |

File settings accept `package://<package>/<path>` or an absolute path inside the
container. `robot.env` holds `KEY=value` lines; only these keys are read, the
file is not sourced.

## Run

```sh
docker compose up -d revised_planning_server trajectory_conversion_service
docker compose logs -f revised_planning_server
```

`robot_rviz` starts RViz with the TesseractWorkbench display, showing the
environment published by the planning server and the joint states on
`/joint_states`. It needs X11 (`DISPLAY`, `XAUTHORITY`) and the host's
`VIDEO_GID` / `RENDER_GID` from `.env`:

```sh
docker compose up -d robot_rviz
```

The controller manager and `robot_state_publisher` are not part of this setup.
Start the robot (mock or real) on the same `ROS_DOMAIN_ID` first, so the
environment follows its `/joint_states`, e.g. for the UR cell:

```sh
docker compose up -d simple_ur_cell_mock   # in simple_ur_cell/docker
```

Only one robot's controller manager may run on that domain at a time.

After a network change (WiFi, VPN, suspend) recreate the containers with
`docker compose up -d --force-recreate`, since DDS keeps the address it
started with.

Interactive shell with the same environment:

```sh
docker compose run --rm revised_planning_server bash
```

Stop and remove the containers:

```sh
docker compose down
```
