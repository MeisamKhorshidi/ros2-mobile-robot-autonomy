# ROS 2 Mobile Robot Autonomy

[![Offline validation](https://github.com/MeisamKhorshidi/ros2-mobile-robot-autonomy/actions/workflows/offline-validation.yml/badge.svg?branch=main)](https://github.com/MeisamKhorshidi/ros2-mobile-robot-autonomy/actions/workflows/offline-validation.yml)

Mobile robot navigation in Gazebo using ROS 2 Humble, TurtleBot3 Waffle Pi, SLAM Toolbox and Nav2. The project brings together odometry feedback control, LiDAR mapping, localization, autonomous waypoint missions and replanning after an unexpected obstacle is introduced.

The evaluation focuses on tracking accuracy, mission completion and how navigation behaves when the original path becomes blocked.

| Feedback control | Waypoint missions | Obstacle replanning |
|---|---|---|
| **86.7%** lower mean position closing error | **15/15** goals with results succeeded | **2/3** obstacle-insertion trials succeeded |
| 5 trials per controller | 5 completed missions / 6 attempts | 1 timeout; 2 successful baselines |

## Mapping and autonomous navigation

![Recorded occupancy map and five executed waypoint missions](docs/figures/mapping_missions.png)

The TurtleBot3 house environment was mapped through teleoperated 2D LiDAR exploration. The occupancy grid has a resolution of 0.05 m. After mapping, AMCL provides localization and Nav2 handles global planning, local control and recovery behaviors.

The mission manager executes configurable waypoints through the `NavigateToPose` action, monitors feedback, and records the outcome and estimated pose error for each goal.

| Mission benchmark | Result |
|---|---:|
| Completed missions | 5/6 |
| Successful goals with results | 15/15 |
| Mean summed goal execution time | 23.88 simulation s |
| Mean summed odometry distance | 3.715 m |
| Mean estimated final position error | 0.123 m |
| Recorded recoveries in completed missions | 0 |

During testing, one attempt stopped before a goal was sent because the simulation clock was not ready. The mission manager now waits for an advancing clock. The failed attempt remains in the dataset; a separate initial commissioning run is excluded from the benchmark.

## Replanning after an unexpected obstacle

![Initial and revised global paths alongside executed robot trajectories](docs/figures/obstacle_replanning.png)

The experiment places a cylinder (0.10 m radius) on the initial global path after the navigation goal is sent. Nav2 continues running and receives updated LiDAR observations. The experiment records global path messages, feedback, odometry and recovery events, then removes the obstacle after the trial.

| Route / scenario | Outcome | Time (simulation s) | Path (m) | Recoveries |
|---|---|---:|---:|---:|
| Exterior / baseline | Success | 5.1 | 1.394 | 0 |
| Exterior / obstacle #1 | Success | 115.3 | 2.790 | 9 |
| Exterior / obstacle #2 | Timeout | — | — | — |
| Interior / baseline | Success | 5.3 | 1.438 | 0 |
| Interior / obstacle #1 | Success | 45.1 | 2.393 | 2 |

In the successful interior trial, the initial plan intersected the obstacle center and a later plan passed approximately 0.530 m from its center. The minimum sampled robot-center distance was 0.458 m. These are center-distance metrics, not verified footprint clearance. A separate preparation failure is documented in the full dataset.

The exterior timeout shows that replanning alone does not guarantee that the controller will reach its goal. The route geometries differ, so these timings are not an algorithm-speed comparison.

## Open-loop vs. feedback control

![Reference and executed square paths with position and heading closing errors](docs/figures/control_benchmark.png)

The custom square controller executes four 0.50 m segments and four 90° turns. Open-loop control uses timed velocity commands; closed-loop control uses odometry to regulate travel and heading. The benchmark alternates controller modes and resets model poses before each trial.

| Metric (mean ± sample SD) | Open loop | Feedback |
|---|---:|---:|
| Completed trials | 5/5 | 5/5 |
| Position closing error (mm) | 28.27 ± 5.50 | **3.75 ± 0.79** |
| Heading closing error (°) | 6.43 ± 0.47 | **0.77 ± 0.05** |
| Odometry path length (m) | 2.027 ± 0.003 | 2.010 ± 0.001 |
| Duration (simulation s) | 32.80 ± 0.00 | 42.12 ± 0.08 |

Feedback reduced mean position closing error by **86.7%**, with a 28.4% increase in execution time. The reported errors are odometry-based, not independent ground-truth measurements.

## System architecture

```mermaid
flowchart LR
    G["Gazebo / TurtleBot3"] -->|scan, odom, TF| S["SLAM Toolbox"]
    S --> H["Saved map"]
    H --> A["AMCL"]
    H --> N["Nav2"]
    G -->|scan, odom, TF| A
    A -->|map to odom TF| N
    G -->|scan, odom| N
    M["Mission manager"] -->|NavigateToPose| N
    E["Obstacle experiment"] -->|NavigateToPose| N
    E -->|Spawn / delete| G
    N -->|cmd_vel| G
    C["Square controller"] -->|cmd_vel| G
    G -->|odom| C
    M --> L["CSV / JSON logs"]
    E --> L
    C --> L
    L --> P["Analysis and figures"]
```

Mapping, navigation and standalone controller benchmarking are separate sessions. Only one velocity-command source runs at a time.

Project-specific Python nodes handle motion control, mission sequencing, clock readiness, obstacle insertion, coordinate transforms and experiment logging. The established ROS 2 packages provide the robot simulation, SLAM, localization and navigation algorithms.

## Run the project

**Environment:** Ubuntu 22.04 · ROS 2 Humble · Gazebo Classic · TurtleBot3 Waffle Pi

See the [setup and execution guide](docs/REPRODUCIBILITY.md) for installing dependencies, building the workspace, mapping, launching Nav2 and running the experiments.

The recorded results can also be reproduced without ROS or Gazebo:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements-analysis.txt
python scripts/analyze_results.py
python -m unittest discover -s tests -v
```

Offline validation runs in GitHub Actions. A fresh workspace build and installed-package runtime checks were completed on December 28, 2026. Both goals in a two-waypoint interior mission succeeded. A separate obstacle-insertion check timed out after 120 s with successful obstacle cleanup. These checks are separate from the archived benchmarks.

| Directory | Contents |
|---|---|
| `src/mobile_autonomy/` | ROS nodes, map, Nav2 configuration and benchmark script |
| `data/recorded_runs/` | Original experiment telemetry and summaries |
| `data/derived/` | Metrics and trial-level tables |
| `scripts/` | Analysis and figure generation |
| `tests/` | Offline geometry, dataset and metric checks |

## Experiment notes

- All results were collected in simulation. Localization and odometry errors are estimates, not independent ground-truth errors.
- The map has incomplete and noisy areas; map accuracy was not independently measured.
- The added obstacle is stationary after insertion. More matched-start-position trials and footprint-aware collision measurements are needed before making general reliability claims.

[Experimental methods and dataset](docs/EXPERIMENTS.md) · [Derived metrics](data/derived/metrics.json) · [Third-party notices](THIRD_PARTY_NOTICES.md) · [License status](LICENSE_STATUS.md)

For technical questions, use the repository's Issues tab.
