# ROS 2 Mobile Robot Autonomy

**Closed-loop motion control, LiDAR mapping, autonomous waypoint navigation and runtime obstacle replanning in Gazebo.**

An integrated simulation project by Meisam Khorshidi, built on ROS 2 Humble and the TurtleBot3 Waffle Pi. The objective is to develop a measurable autonomy workflow, from low-level motion control to mission execution and evaluation under unexpected obstacles.

| Closed-loop control | Waypoint navigation | Runtime obstacle insertion |
| :--- | :--- | :--- |
| **86.7%** reduction in mean position closing error | **15/15** goals reached in five completed benchmark missions | **2/3** obstacle-insertion trials reached their goals |
| Five trials per controller | Six benchmark attempts; one startup failure | One timeout; both baseline trials succeeded |

## System architecture

```mermaid
flowchart LR
    G["Gazebo · TurtleBot3"] -->|LiDAR /scan| S["SLAM Toolbox"]
    S -->|Saved occupancy map| A["AMCL localization"]
    G -->|/odom, TF| A
    G -->|LiDAR| N["Nav2 planner, controller & recovery"]
    A -->|map → odom| N
    M["Mission manager"] -->|NavigateToPose action| N
    E["Obstacle experiment"] -->|Spawn/Delete entity| G
    E -->|NavigateToPose action| N
    N -->|/cmd_vel| G
    C["Square controller (standalone test)"] -->|/cmd_vel| G
    G -->|Odometry| C
    G -->|Odometry| D["Recorded CSV / JSON"]
    N -->|Plans & feedback| D
    M --> D
    E --> D
    C --> D
    D --> P["Offline metrics & plots"]
```

SLAM and AMCL are used in separate mapping and navigation sessions. The square controller is evaluated separately from Nav2 so that only one controller commands the robot at a time.

**Custom development:** ROS 2 Python nodes for timed and feedback-controlled square trajectories, sequential action-based waypoint execution, simulation-clock readiness checks, runtime obstacle placement, map-to-world coordinate transformation, experiment logging, timeout handling and quantitative post-processing.

**Integrated components:** TurtleBot3/Gazebo Classic, SLAM Toolbox, AMCL, Nav2 (NavFn global planner, DWB local controller), TF2 and RViz. This project integrates these established packages rather than reimplementing SLAM or Nav2.

## 1. Motion control and benchmarking

![Five open-loop and five closed-loop square trajectories and closing errors](docs/figures/control_benchmark.png)

The controller follows four 0.50 m straight segments and four 90° turns. Open-loop motion uses fixed time intervals. Feedback motion uses odometry to regulate travel and heading. The benchmark alternates each mode and resets model poses between trials.

| Metric (mean ± sample SD) | Open loop | Feedback |
|---|---:|---:|
| Completed trials | 5/5 | 5/5 |
| Position closing error (mm) | 28.27 ± 5.50 | **3.75 ± 0.79** |
| Heading closing error (°) | 6.43 ± 0.47 | **0.77 ± 0.05** |
| Odometry path length (m) | 2.027 ± 0.003 | 2.010 ± 0.001 |
| Duration (simulation s) | 32.80 ± 0.00 | 42.12 ± 0.08 |

Feedback reduced mean position closing error by 86.7%, with a 28.4% longer execution time. Errors are measured from simulated odometry, not an independent motion-capture reference.

## 2. LiDAR mapping and autonomous missions

![Saved SLAM occupancy grid and repeated three-waypoint missions](docs/figures/mapping_missions.png)

A 2D map of the TurtleBot3 house was built using SLAM Toolbox and keyboard-controlled exploration, then saved at 0.05 m resolution. In navigation mode, AMCL estimates the robot's pose and Nav2 plans and executes paths. The custom mission manager sequences three configurable waypoints, monitors action feedback, and records per-goal outcomes.

| Benchmark metric | Observed result |
|---|---:|
| Completed missions / attempts | 5/6 |
| Successful goals / goals with a result | 15/15 |
| Mean summed goal execution time | 23.88 simulation s |
| Mean summed odometry distance | 3.715 m |
| Mean estimated final position error | 0.123 m |
| Recorded recoveries in completed missions | 0 |

The unsuccessful benchmark attempt stopped before a goal was executed because the simulation clock was not ready. A clock-readiness check was added; the recorded attempt is retained. A separate initial commissioning run (3/3 goals) is archived but excluded from the benchmark above.

## 3. Response to an unexpected obstacle

![Original and revised Nav2 plans and executed trajectories for two obstacle routes](docs/figures/obstacle_replanning.png)

The experiment node first positions the robot at a start waypoint, observes the initial global path, then inserts a previously unmapped cylinder (radius 0.10 m) on that path. Gazebo and Nav2 remain running. The node records subsequent plans, action feedback, recovery counts, trajectory and outcome, and removes the inserted object on completion or failure.

| Scenario | Status | Sim. duration (s) | Odometry path (m) | Recoveries | Plans after insertion |
|---|---|---:|---:|---:|---:|
| Exterior baseline | Success | 5.1 | 1.394 | 0 | — |
| Exterior obstacle #1 | Success | 115.3 | 2.790 | 9 | 99 |
| Exterior obstacle #2 | Timeout | — | — | — | 102 |
| Interior baseline | Success | 5.3 | 1.438 | 0 | — |
| Interior obstacle #1 | Success | 45.1 | 2.393 | 2 | 39 |

The original planned paths intersected the inserted cylinder's center. The successful interior trial produced a revised global path with a center-to-path distance of approximately 0.530 m; the recorded minimum robot-center distance was 0.458 m. These metrics indicate a detour, not certified clearance or collision-free operation. Plan counts are message counts, not counts of unique routes. A separate interior preparation failure occurred before insertion and is retained in the archive. The two routes have different geometry and start conditions; their durations are not a controlled algorithm-speed comparison.

## Reproduce the project

Target environment: Ubuntu 22.04, ROS 2 Humble, Gazebo Classic, TurtleBot3 Waffle Pi. Simulation only.

- [Simulation setup and execution](docs/REPRODUCIBILITY.md) — install, launch mapping/navigation, run each scenario.
- [Experiment definitions and limitations](docs/EXPERIMENTS.md) — evaluation protocols, data provenance, and known failure modes.
- [Recorded experiment data](data/recorded_runs/) and [derived metrics](data/derived/metrics.json).

The results can be analyzed without ROS or Gazebo:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements-analysis.txt
python scripts/analyze_results.py
python -m unittest discover -s tests -v
```

The analysis script regenerates the three figures and all derived CSV/JSON reports from the archived logs. The recorded results were collected in the lab simulation on December 27–28, 2026. Packaging has been statically and offline tested; the repackaged entry points and setup commands should be smoke-tested in the target ROS environment before relying on them.

## Repository structure

```text
src/mobile_autonomy/
  mobile_autonomy/     # control, mission, obstacle and pose nodes
  config/              # waypoint mission and Nav2 configuration
  maps/                # generated occupancy grid
  scripts/             # repeatable square-controller benchmark
data/
  recorded_runs/       # original experiment CSV and JSON
  derived/             # reproducible summary tables and metrics
docs/
  figures/             # plots from recorded telemetry
scripts/
  analyze_results.py   # offline analysis
tests/                 # offline analysis and data integrity checks
```

## Limitations and next steps

- Results are simulation-only and use odometry and estimated localization, not independent ground truth.
- The recorded map includes incomplete or noisy regions; no formal mapping-accuracy evaluation was conducted.
- The obstacle experiment uses a static cylinder inserted during execution, not a moving agent. Success was not universal.
- Future work: repeated trials with matched start poses, independent ground-truth error, footprint-aware collision metrics, and a moving-obstacle scenario.

See [third-party notices](THIRD_PARTY_NOTICES.md) and [license status](LICENSE_STATUS.md).
