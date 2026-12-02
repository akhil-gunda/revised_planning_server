# tesseract_planning_kinematics

Queries for planning user interfaces: effective planner profiles, and kinematics on a copy of the
planning server's environment
(the planning UI of `revised_planning_client_py`). The robot is whatever the planning server has
loaded: groups, joints, limits, IK solvers and named poses all come from it.

| Service (`/planning_kinematics/...`) | Type (`tesseract_planning_kinematics_msgs`) | Answers |
| --- | --- | --- |
| `get_kinematics_info` | `GetKinematicsInfo` | Environment id and revision, root link, and per group: joints and limits, default working frame and TCP (from the IK plugin config), IK solvers, named poses (SRDF group states). |
| `compute_fk` | `ComputeFK` | TCP pose, optionally the poses of the group's moving links (or of every link, `all_links`, to draw the scene) and a collision check. |
| `compute_ik` | `ComputeIK` | All solutions of the chosen IK solver, optionally with the ±2π copies (as OMPL and Descartes use them), joint limits and a collision check per solution, and the one closest to the seed. |
| `check_trajectory` | `CheckTrajectory` | Tesseract's `checkTrajectory` on a trajectory, with the settings of a `ContactCheckProfile` (all four check types), set up as `DiscreteContactCheckTask` does (group's active links, `applyContactManagerConfig`). Returns Tesseract's condensed summary and each contact: step and substep, the joint values it was found at, links, distance, nearest points, normal, `cc_time`; at most `max_contacts` (the closest, default 200). The check runs on one copy of the environment, whose revision the reply names, and is refused when it would look at more than 100000 states (a very short segment length). |
| `get_link_visuals` | `GetLinkVisuals` | Visual geometry of links (mesh files as the server resolved them), to draw ghost robots. |
| `resolve_profiles` | `ResolveProfiles` | The effective settings of planner profile messages: each entry through the server's converters and back. Defaults for an empty entry; an error for a value the server would reject. Needs no environment. |

Why `resolve_profiles`: in some profiles a nested block that is set in part keeps the profile's
other values, in others it replaces the whole block, so one field can change its neighbours (the
contact check falls back from `LVS_DISCRETE` to `DISCRETE` when only the segment length is set;
a TrajOpt move cost config turns the cost on). An editor asks instead of repeating those rules.

The copy follows scene changes through `tesseract_monitoring` (as the RViz Workbench does). A
restarted planning server (another robot, other xacro arguments) is detected by the new publisher of
its environment topic, and the copy is rebuilt.

Collision checks use the environment's contact manager and allowed collision matrix, with only the
group's moving links active; `contact_distance` reports pairs closer than that distance
(negative = penetration).

## Run

`kinematics_service` in `docker/compose.yaml`, or

```bash
ros2 launch tesseract_planning_kinematics kinematics_service.launch.py monitored_namespace:=revised_planning_server
```

`config/planning_ui.rviz` is the monitor RViz config plus the planning UI displays
(`RVIZ_CONFIG_FILE=package://tesseract_planning_kinematics/config/planning_ui.rviz`).

## Code

`kinematics_core` (library) holds the queries on a plain `tesseract::environment::Environment`, no
ROS; `kinematics_service_node.cpp` adapts it. `test/test_kinematics_core.cpp` runs it on the
simple_ur_cell (skipped when the description packages are not installed).
