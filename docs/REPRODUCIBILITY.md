# Reproducibility guide

The archived dataset is from a ROS 2 Humble simulation with TurtleBot3 Waffle Pi and Gazebo Classic. These commands target that environment and are not intended for a physical robot. Keep one velocity command source active at a time. Install the upstream robot and simulation world packages as dependencies.

## Installation

On Ubuntu 22.04 with ROS 2 Humble and a configured ROS apt repository:

```bash
sudo apt update
sudo apt install ros-humble-desktop ros-dev-tools \
  ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-navigation2 \
  ros-humble-turtlebot3-teleop ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox python3-yaml
```

From the root of this repository (which is also the colcon workspace):

```bash
# Deactivate any active Conda/virtual environment first.
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=37
export ROS_LOCALHOST_ONLY=1
export TURTLEBOT3_MODEL=waffle_pi
ros2 pkg executables mobile_autonomy
```

Repeat the sourcing and exports in each newly opened ROS terminal, always from the repository root. Keep the same domain/environment in Gazebo, RViz and the experiment terminals. Confirm /clock, /odom, /scan and /tf are available.

## A. Square trajectory

Terminal 1:

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

Terminal 2 (single run):

```bash
ros2 run mobile_autonomy square_controller --ros-args \
  -p use_sim_time:=true -p mode:=open_loop
```

For the alternating five-trial benchmark, stop any other motion source, ensure the spawn area is clear, then use:

```bash
bash src/mobile_autonomy/scripts/run_square_benchmark.sh 5
```

The script calls /reset_world before each run, retains the simulation clock, saves the controller CSV/JSON and console log, and checks for a completed trial. New results go to results/ (gitignored). For a single feedback run, use `-p mode:=feedback`.

## B. Rebuild the map (optional)

Stop the square controller and Gazebo world. Start the house world in Terminal 1:

```bash
ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py
```

Terminal 2:

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

Terminal 3:

```bash
rviz2 --ros-args -p use_sim_time:=true
```

Set RViz's Fixed Frame to map; add Map, LaserScan (/scan), TF and RobotModel displays. In another terminal, use `ros2 run turtlebot3_teleop teleop_keyboard`. Explore slowly, stop near walls, and revisit areas to improve the map. Save without overwriting the recorded map:

```bash
mkdir -p results
ros2 run nav2_map_server map_saver_cli -f results/house_map --ros-args -p use_sim_time:=true
```

Stop teleoperation, SLAM Toolbox and its RViz instance before starting AMCL/Nav2. Keep Gazebo running, or start a fresh house world at the expected spawn.

## C. Localization and navigation using the recorded map

With the house world running, launch Nav2 in a separate terminal:

```bash
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=true autostart:=true use_composition:=False \
  map:="$(ros2 pkg prefix --share mobile_autonomy)/maps/house_map.yaml" \
  params_file:="$(ros2 pkg prefix --share mobile_autonomy)/config/nav2_params.yaml"
```

Start RViz in a new terminal:

```bash
rviz2 -d "$(ros2 pkg prefix --share nav2_bringup)/rviz/nav2_default_view.rviz" \
  --ros-args -p use_sim_time:=true
```

The shipped Nav2 config is specific to the saved map and original house setup. Use RViz 2D Pose Estimate to initialize or correct localization if required. Confirm that the laser scan aligns with physical features and that the displayed robot pose corresponds to Gazebo.

```bash
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
timeout 6s ros2 run tf2_ros tf2_echo map base_footprint
ros2 param get /rviz2 use_sim_time
```

A timeout after several valid transform samples is expected for the diagnostic command. A persistent missing map frame, timestamp mismatch or misaligned scan is not expected. Do not send goals until localization and navigation are active and aligned. The starting pose in the Nav2 config is a seed estimate, not a substitute for checking alignment.

### Three-waypoint mission

```bash
ros2 run mobile_autonomy mission_manager
```

The default configuration is installed from config/mission.yaml. To test a different mission, pass `--config /path/to/mission.yaml`. Use the RViz Publish Point tool and inspect `ros2 topic echo /clicked_point` for map coordinates. The manager saves a unique results directory per run; use `--results-dir results` to choose its parent. For the recorded benchmark, repeat the same mission after checking localization. Record any startup or navigation failures.

## D. Runtime obstacle experiments

Stop other goals and ensure the robot is upright and localized. From the original waypoint area (exterior route), run separately:

```bash
ros2 run mobile_autonomy obstacle_experiment --mode baseline
ros2 run mobile_autonomy obstacle_experiment --mode obstacle
```

The script prepares a starting position, sends a goal, and in obstacle mode inserts a cylinder on the initial path; the measured segment begins after preparation. Check that Gazebo exposes /spawn_entity and /delete_entity. Only use this map-to-world insertion method with Gazebo odometry verified to agree with world coordinates, as in the original simulation.

For the interior route, the configured start and goal are:

```bash
ros2 run mobile_autonomy obstacle_experiment --mode baseline \
  --start -6.298031 3.878194 --goal -6.419822 2.260840

ros2 run mobile_autonomy obstacle_experiment --mode obstacle \
  --start -6.298031 3.878194 --goal -6.419822 2.260840
```

If the robot cannot navigate from its current location to this start, first reposition it in Gazebo (simulation only) in a verified clear floor area. The original experiment used a world pose near x=-6.425, y=2.661, yaw=-1.550 rad. Verify the current map-to-odom transform and Gazebo/world correspondence; do not assume that these coordinates are valid in a new world or a new map. Cancel any active goal before relocation. After repositioning, initialize AMCL using the corresponding estimated map-frame pose via RViz or the helper:

```bash
ros2 run mobile_autonomy initialize_pose --x -6.298031 --y 3.878194 --yaw -1.646
for i in {1..5}; do
  ros2 service call /request_nomotion_update std_srvs/srv/Empty "{}"
  sleep 1
done
ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap "{}"
ros2 service call /local_costmap/clear_entirely_local_costmap nav2_msgs/srv/ClearEntireCostmap "{}"
timeout 6s ros2 run tf2_ros tf2_echo map base_footprint
```

The helper publishes a pose estimate, not a physical relocation. The coordinates above are only a seed used with the recorded map; correct them if scan alignment disagrees. Confirm the robot is in the intended room and that the estimated starting pose is accurate before running the paired experiment.

## E. Analysis

In a non-ROS terminal, use the analysis requirements as described in the README. The script is intentionally tied to the archived experiment cohort IDs for reproducibility, rather than automatically merging new runs into the reported results. Inspect new results separately before adding them to an explicitly defined cohort.

## Troubleshooting

| Symptom | Check |
|---|---|
| ros2 command not found | Source /opt/ros/humble/setup.bash and the built workspace. |
| map frame missing | AMCL must be active, receive scans and have a valid initial pose; check TF and /amcl_pose. |
| Transform data too old | All simulation nodes, action goals and RViz must use simulation time. |
| Planner plugin fails to load | Use this repository's Humble-compatible Nav2 config; do not mix ROS distribution-specific plugin identifiers. |
| Goal stationary or repeated turns | Inspect localization, global/local costmaps and room clearance; a blocked goal can time out. |
| A new trial fails to start | Verify robot pose, clear floor space and that the previous goal has terminated. |

The offline tests cover geometry, the recorded dataset, and result calculations. A fresh workspace build and package installation were verified on December 28, 2026.

## Release workspace validation

| Check | Outcome |
|---|---|
| Workspace build | Passed |
| Installed waypoint mission | 2/2 goals succeeded |
| Obstacle insertion experiment | Timeout; obstacle successfully removed |

The runtime checks used the existing Gazebo/Nav2 simulation. They are separate from the archived benchmark cohorts. The controller benchmark and a fresh launch using the packaged navigation configuration were not repeated.
