# CLAUDE.md

Notes for working in this repository (Air Bumper, ICRA 2024, DOI 10.1109/ICRA57147.2024.10611410).

## What it is

ROS 1 (Melodic/Noetic) package for a drone that bumps into obstacles its LiDAR cannot see, such as glass. It
detects the hit from the IMU, commands a short move away from it, and adds the hit surface to the map.

| Node | Source | Role |
|---|---|---|
| `imu_detection` | `src/imu_detection.cpp` | acceleration over 20 m/s2 on any axis, maximum of the next 10 samples -> `imu_detection/crash_point` (body frame, opposite to the acceleration) |
| `air_bumper_node` | `src/air_bumper.cpp` | waypoint and reaction state machine; publishes `move_act`, waits for `action_confrim`; reads `1` (normal) or `2` (reaction) from stdin |
| `add_point_cloud` | `src/add_point_cloud_node.cpp` | disc of points at the hit -> `/forbid_reg_cloud` |
| `grad_recover_node`, `GradMap` | `src/grad_recover*.cpp` | distance and gradient from the `cost_map` of the mapping package |

`simulation/` holds files to copy into PX4-Autopilot (world, vehicle, LiDAR model, launch files) and a copy of
`velodyne_simulator`. Not included: the PX4 position controller, the motion planner (GTO-MPC) and the CUDA mapper
(separate repository, Collision-Aware-GIE-Mapping).

## Build (without Docker)

`catkin build` as in the README. `CMakeLists.txt` does not make the targets depend on the generated messages, so a
clean parallel build can fail with `air_bumper/CostMap.h: No such file`; build `air_bumper_generate_messages_cpp`
first (a second build fails too), or add `add_dependencies(<target> ${PROJECT_NAME}_generate_messages_cpp)` for `grad_recover` and `air_bumper`. Keep the `Debug` build type: `GradMap::is_inside_local_volume(const Vector3d&)` has
no `return`, which is undefined behaviour in optimised builds.

## Docker demo

```
docker build -t osrr/ryrobotics__air_bumper:demo .
docker run --rm osrr/ryrobotics__air_bumper:demo              # baseline, then framework
docker run --rm osrr/ryrobotics__air_bumper:demo grad         # one part: baseline | framework | grad | yaw
```

CPU only (the LiDAR is rendered by Mesa under Xvfb). About 1 to 2 minutes per part.

- `docker/run_demo.sh` starts the authors' `px4_air_bumper.launch` (no GUI, PX4 v1.13 ports) and their `*_sitl.launch` files.
- `docker/controller_planner.py`: stand-ins for the controller, planner and map.
- `docker/recorder.py`, `docker/evaluate.py`: one JSON line per event, then the checks A-E.
- `docker/models/imu_gazebo`: empty stand-in for a model that the vehicle includes; the original is in XTDrone (`sitl_config/models/imu_gazebo`).

Checks: A without the framework WP1 is not reached; B WP1-WP3 reached; C both glass doors detected, first azimuth
within 30 deg of the true one; D reaction of 0.46 m +/- 0.01 m and no crash; E the LiDAR sees the door frame and not
the glass. Runs differ: with the 50 Hz IMU stream of PX4 the vehicle recovered from both doors in 3 of 10 planned runs, so
`RESULT: FAIL` is a possible outcome. The default asks for 200 Hz, which shortens the reaction delay from 0.30 to 0.16 s.

Environment variables: `DEMO_OUT` (keep logs), `DEMO_IMU_RATE` (requested Hz, default 200, gives 125; 0 = 50 Hz of PX4), `DEMO_YAW` (deg, part `yaw`),
`DEMO_INFLATION` (planner clearance, m), `DEMO_WALL` (wall-clock limit per part, s).
