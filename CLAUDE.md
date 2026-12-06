# CLAUDE.md

## What this is

Btraj (ICRA 2018, Gao, Wu, Lin, Shen): online quadrotor trajectory planner for unknown
environments. Front-end: Fast Marching (FM*) on a velocity field derived from the
Euclidean distance field (or A* on the occupancy grid); a flight corridor of
axis-aligned cubes is inflated around the path. Back-end: piecewise Bezier
(Bernstein basis) trajectory whose control points are constrained to the corridor
cubes and to velocity/acceleration limits (convex-hull property), solved as a QP
(originally with MOSEK) minimising a jerk/snap-like cost. Single ROS 1 (Kinetic)
catkin package `bezier_planer`.

## Build (native)

Ubuntu 16.04 + ROS Kinetic, `libarmadillo-dev`, PCL; `quadrotor_msgs` and
`waypoint_generator` from https://github.com/HKUST-Aerial-Robotics/plan_utils must be
built first (bezier_planer's package.xml does not declare quadrotor_msgs, so build
plan_utils in an underlay workspace). `catkin_make`. MOSEK 8.1 headers/libs are
bundled in `third_party/mosek`; running with them needs a MOSEK license in `~/mosek`.

## Run

`roslaunch bezier_planer simulation.launch` (RViz + 3D Nav Goal tool from plan_utils).

## Architecture

- `src/b_traj_node.cpp` - planner node: receives local sensed map
  (`random_forest_sensing/random_forest`), builds collision map + EDT (`third_party/sdf_tools`),
  FM* (`third_party/fast_methods`) or A* (`src/a_star.cpp`), corridor generation /
  inflation / simplification, time allocation, calls the QP, publishes
  `quadrotor_msgs/PolynomialTrajectory` (Bezier coefficients scaled by segment time);
  re-plans when the current trajectory is predicted to collide (`checkExecTraj`).
- `src/trajectory_generator.cpp` - QP formulation with the MOSEK C API.
- `src/bezier_base.cpp` - Bernstein basis matrices (orders 3..12).
- `src/traj_server.cpp` - evaluates the trajectory into `PositionCommand`s.
- `src/odom_generator.cpp` - perfect tracking "simulator" (odom = command).
- `src/random_forest_sensing.cpp` - random pillar map (random seed each run),
  publishes the global map (first second only) and a 15 m local sensed map.
- Launch: `launch/simulation.launch` (map 50x50x5 m, start (-20,-20,0.5), v_max = a_max = 2,
  order 8, minimise order 2.5, only the velocity limit enforced).

## Docker (replication)

- `Dockerfile` (ros:kinetic-ros-base-xenial, CPU only). Builds OSQP v0.6.3 and
  `docker/mosek_shim/mosek_osqp_shim.cpp`, a drop-in `libmosek64.so` implementing the
  MOSEK calls used by `trajectory_generator.cpp` with OSQP (no license, upstream code
  unchanged; the bundled MOSEK binaries are deleted inside the image).
- `docker/launch/headless_sim.launch` - simulation.launch without RViz + `docker/demo_runner.py`
  (sends goals on `/goal`, evaluates trajectories against limits, corridors and the true map).
- `docker/run_demo.sh` - runs it and `docker/summarize.py` (per-stage timing from the
  planner's own log lines, per-goal table, `[demo] RESULT: PASS|FAIL`).

```
docker build --progress=plain -t osrr/hkust-aerial-robotics__btraj:demo .
docker run --rm --name osrr_btraj --network none -e ROS_MASTER_PORT=11460 osrr/hkust-aerial-robotics__btraj:demo
```
