# Experimental methods and evidence

## Data provenance

Recorded CSV and JSON files were extracted from the supplied workspace snapshot. These files retain the recorded values and outcomes. Console log paths containing the original home directory have been replaced with a generic workspace marker. The generated occupancy map and mission/Nav2 configuration accompany the dataset. Figures are generated from the archived CSV and JSON, not manually drawn example trajectories.

The results describe one simulated robot and small cohorts, not performance guarantees.

## Controller benchmark

The square reference consists of four 0.50 m segments and four quarter turns. Each trial starts with a world-pose reset; the benchmark alternates open-loop and odometry-feedback mode. Position closing error is the Euclidean distance between final and initial odometry positions. Heading closing error is the absolute wrapped yaw difference. Path length accumulates successive odometry sample distances; duration uses simulation time. Plots align each recorded trajectory to its initial odometry position and orientation. Reported group statistics are arithmetic mean and sample standard deviation, five trials per condition. Relative improvement is (open-loop mean – feedback mean) / open-loop mean.

## Mapping and missions

The saved grid has 0.05 m cells (286 × 262). It was produced by manually exploring with 2D LiDAR and SLAM Toolbox. Map accuracy and coverage were not independently quantified. The mission manager calls Nav2 NavigateToPose for three goals, with headings derived from current position and goal direction. It records action status, estimated map-frame position/heading errors, simulation and wall duration, path length from odometry, and maximum recovery count observed in action feedback.

The designated benchmark is six attempts after the initial commissioning run, of which five completed. All 15 goals with results succeeded; the non-completed attempt failed at simulation-clock startup before a result was available. Thus the completed-mission goal success denominator differs from the attempted-mission denominator. The benchmark sums per-goal durations and distances, not the entire wall-clock session. The individual goal estimation errors are not independent ground-truth pose measurements. A repeated run may start from a different actual pose.

## Runtime obstacle protocol

The measured leg is a start-to-goal navigation action, excluding the preparation movement. The first global plan is recorded and an approximately midpoint obstacle (0.10 m radius, 0.35 m height) is inserted using the observed map-to-odom transform, treating odometry as Gazebo world coordinates. In the original setup, comparison at a stationary pose showed Gazebo pose matching odometry. This relationship must be reverified whenever the environment changes; AMCL corrections can change map-to-odom coordinates. Baselines do not insert an obstacle.

Two route geometries were used. For each, the archived baseline and actual obstacle trial(s) are retained. The exterior timeout had a 120 s wall limit; duration and final metrics were missing in its original summary. A separate interior attempt failed during preparation and is not counted as a completed or obstacle-insertion trial. There were two successful obstacle runs, one timeout with actual insertion, and two successful baseline runs. Do not pool the differing routes as if start conditions were standardized or claim a 100% success rate.

The offline analysis selects the first post-spawn plan that begins at least approximately 0.15 m upstream of the cylinder and has a minimum center-to-polyline distance of 0.32 m or more. This is an explicit descriptive filter for visualization, not the algorithm Nav2 uses. The first successful exterior and interior selected plans had center-to-path distances of 0.566 m and 0.530 m, respectively. The timed-out trial also had a selected detour, illustrating that a feasible-looking global plan does not guarantee execution.

The minimum robot-center distance is the nearest sampled robot center to the obstacle center, not footprint clearance. Actual collision/contact evidence was not logged. The original plan-obstacle distance is the geometric point-to-polyline distance. Each reported plan count includes repeated publications. In the executed-trajectory plots, the obstacles are marked in Gazebo coordinates, over odometry trajectories that were treated as world-referenced in this setup. Position error is estimated from a map-frame TF sample; some baseline estimates exceed the nominal 0.25 m goal tolerance, so action success and independent error certification should not be conflated.

## Dataset organization

- Individual square commissioning logs are retained but benchmark statistics use only the five trials per mode under the benchmark directory.
- Seven mission folders include the commissioning run and six benchmark attempts.
- Six obstacle folders preserve baseline, insertion, timeout and preparation outcomes.
- Derived tables translate raw error labels to TIMEOUT and PREPARATION_FAILED where applicable; raw status remains unchanged.
- Derived partial-run odometry distances and max feedback recoveries are marked separately from final summary metrics. Missing or inapplicable fields remain blank/null.

Run `python scripts/analyze_results.py` from the repository root to reproduce the analysis and figures from the fixed archived cohort.
