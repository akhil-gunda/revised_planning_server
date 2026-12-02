# Revised Planning Server

This repository contains the server-side ROS 2 packages for the revised
Tesseract planning interface:

- `tesseract_planning_conversions`: converts typed profile messages to and from
  native Tesseract profile objects.
- `revised_planning_server`: baseline copy of the upstream Tesseract planning
  server from tag `0.35.0`.

The packages contain no robot. The robot (URDF, SRDF, kinematics) is given at
launch (`simple_planning_server.launch.py`), in Docker by the mounted descriptions
image of the robot; see [`docker/README.md`](docker/README.md).

Planning clients should depend on the message packages in
`tesseract_planning_interfaces`, not on these server-side packages.

The copied server intentionally still uses the XML input and output fields from
`tesseract_msgs/action/GetMotionPlan`. It provides the starting point for
replacing XML serialization incrementally with the typed instruction and
profile messages.

## Run it

See the [workshop quick start](docker/README.md#workshop-quick-start): mock robot, planning server,
RViz and a first plan, all in Docker.

## Converting profiles

```cpp
#include <tesseract_planning_conversions/profile_conversions.hpp>

auto msg = tesseract_planning_conversions::toMsg(profile);
auto restored_profile = tesseract_planning_conversions::fromMsg(msg);
```
