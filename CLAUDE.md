# CLAUDE.md

This file provides guidance to Claude Code when working with code in this repository.

## What this is

ROS 1 Noetic code of "Decentralized Planning for Car-Like Robotic Swarm in Cluttered Environments" (Ma et al., IROS 2023). Every car runs its own planner: kinodynamic A* with topology guidance, search-based speed planning on an S-T graph, and MINCO trajectory optimization with full-shape avoidance between cars. The CARLA scene and the MPC controller of the paper are not in the repository: a kinematic simulator places each car exactly on its planned trajectory.

## Build and run (upstream)

```
sudo apt-get install libompl-dev libgoogle-glog-dev     # not named in the README
catkin_make -DCMAKE_BUILD_TYPE=Release                  # may fail once: message headers have no declared dependency
source devel/setup.bash && roslaunch traj_planner swarm.launch   # then click "2D Nav Goal" in RViz
```

The clicked position is ignored; each planner has its goal as a parameter (`fsm/target_x`, `_y`, `_yaw`).

## Architecture (`src/`)

- `Minco/traj_planner`: the planner node, one per car.
  - `replan_fsm.cpp`: state machine; replans every 2.5 s, every 10 m, or when a collision is predicted. `TIME_BUDGET` 0.1 s.
  - `kino_astar.cpp`: path search (`search`), topology guidance (`last_path_pos_`), speed planning (`searchTime`).
  - `traj_manager.cpp`: driving corridors (`getRectangleConst`), trajectory exchange, collision checks.
  - `traj_optimizer.cpp`: L-BFGS over MINCO; fixed time step for speed, acceleration and other cars, fixed number of points for corridors and curvature.
  - `launch/advanced_param.xml`: all parameters. `search/max_vel` is a constant there, separate from the launch argument `max_vel`.
- `mapping`: 3D occupancy grid from the lidar, projected to 2D.
- `simulator/kinematics_simulator`, `laser_simulator`, `map_generator`: simulation. The simulated lidar sees obstacles only, not the other cars.
- `swarm_bridge`: UDP broadcast of trajectories (`/broadcast_traj_from_planner` to `/broadcast_traj_to_planner`).

## Docker (replication files)

- `Dockerfile`: Noetic image; builds the messages first, then the workspace, then a second planner binary with `docker/ablation.patch` (switches for Fig. 10). The full method always runs the unmodified binary.
- `docker/run_demo.sh`: default command, one trial of the `swarm.launch` scene, ends with `[demo] RESULT: PASS|FAIL`.
- `docker/run_batch.sh <scene> <planner> <vmax> <first> <last>`: several trials.
- `docker/carswarm/`: `scenes.py` (starts, goals, seeds), `make_launch.py` (headless launch file from the upstream ones), `sim_clock.py` (simulated time slower than real time, `RTF`), `random_map.py`, `run_trial.py` (trigger and recorder), `evaluate.py` (collision check from the recorded poses only).
