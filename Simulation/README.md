# Autonomous Mobile Robot — ROS 2 / Gazebo Simulation

This directory contains the team's validated simulation of the SolidWorks-designed autonomous mobile robot (AMR), its autonomous navigation software, adjustable controller settings, and engineering validation results.

**Status:** simulation baseline validated; physical vehicle integration and calibration are the next team responsibilities.

## 1. Repository layout

| Path | Purpose |
|---|---|
| [ros2_workspace/src/amr_description](ros2_workspace/src/amr_description/) | CAD-based robot model, visual meshes, collision geometry, inertia, sensors and drive plugins |
| [ros2_workspace/src/amr_gazebo](ros2_workspace/src/amr_gazebo/) | Gazebo worlds, task selection, robot spawning and ROS–Gazebo bridge |
| [ros_integration](ros_integration/) | Camera processing, mission controller, wheel PI controllers, sensor fusion, restart panel and YAML profiles |
| [ros_integration/validation](ros_integration/validation/) | Automated robustness test scripts and retained validation data |

The repository includes the optimized CAD meshes used in validation. The high-detail mesh set is not included; use the default optimized model. Generated ROS build/install/log directories are not source deliverables.

## 2. Requirements and installation

Validated environment: Ubuntu 22.04 (native Linux or WSL2 with WSLg for graphical applications), ROS 2 Humble, Gazebo Fortress (Ignition Gazebo), Python 3, OpenCV and NumPy.

Install ROS 2 Humble Desktop following the [official Ubuntu instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). Gazebo Fortress is the [supported pairing for ROS 2 Humble](https://gazebosim.org/docs/fortress/ros_installation/). Do not substitute Gazebo Classic or another ROS distribution without checking compatibility.

Once the ROS package repository is configured, install the simulation dependencies:

```bash
sudo apt update
sudo apt install -y ros-humble-ros-gz ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-cv-bridge \
  ros-humble-rqt-image-view python3-colcon-common-extensions \
  python3-opencv python3-numpy python3-tk
```

Clone the private team repository using your own GitHub account and accepted collaborator invitation. If GitHub CLI is configured, one option is:

```bash
cd ~
gh repo clone AdelRaef/Autonomous-Systems-Project
```

The examples below assume that the repository is cloned at `~/Autonomous-Systems-Project`. Substitute your own path if different.

## 3. Build the ROS 2 workspace (once after cloning)

```bash
cd ~/Autonomous-Systems-Project/Simulation/ros2_workspace
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep '^amr_'
```

The final command should show `amr_description` and `amr_gazebo`. Rebuild if the ROS source packages change. The Python controllers and YAML settings can be edited without rebuilding.

## 4. Run Task 1 (four terminals)

Task 1 is a 10 m straight course with a 0.40 m lane. The robot must center itself, track the lane and stop beyond the finish.

### Terminal 1 — Gazebo

```bash
cd ~/Autonomous-Systems-Project/Simulation/ros2_workspace
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch amr_gazebo simulation.launch.py task:=1 model:=cad
```

Wait for the robot to spawn, then click **Play** in Gazebo.

### Terminal 2 — Camera-based lane detector

```bash
cd ~/Autonomous-Systems-Project/Simulation/ros_integration
source /opt/ros/humble/setup.bash
python3 lane_detector.py
```

### Terminal 3 — Camera/debug visualization (optional)

```bash
source /opt/ros/humble/setup.bash
ros2 run rqt_image_view rqt_image_view
```

Select `/lane/debug_image` for detected boundaries, the lane center and heading error, or `/camera/image_raw` for the original image.

### Terminal 4 — Autonomous mission control

```bash
cd ~/Autonomous-Systems-Project/Simulation/ros_integration
source /opt/ros/humble/setup.bash
python3 mission_panel.py --task 1 --config driving_settings_real_car.yaml
```

Click **Start / Restart task**. The panel resets the robot pose, reloads the selected parameters, starts a new controller and resets the completion timer without closing Gazebo. Use **Stop controller** for manual interruption.

The controller holds the vehicle stationary during the initial gyro bias calibration. Completion time is printed in Terminal 4 using the simulated clock after motion starts, so computer rendering speed does not change the timing metric.

For a single run without the panel, ensure the car is at the fresh course spawn and Gazebo is playing, then use:

```bash
python3 mission_controller.py --ros-args --params-file driving_settings_real_car.yaml -p task:=1
```

Do not run a second controller or a manual velocity publisher at the same time.

## 5. Run Task 2

Task 2 has two lanes (0.40 m each), with a robot starting in the right lane. It must detect an obstacle in the right lane, switch left, detect the second obstacle in the left lane, switch right, and complete the 10 m course.

Stop the existing controller and close the Task 1 Gazebo instance. Keep the same camera detector and viewer if desired. Launch Task 2 in Terminal 1:

```bash
cd ~/Autonomous-Systems-Project/Simulation/ros2_workspace
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch amr_gazebo simulation.launch.py task:=2 model:=cad
```

In Terminal 4:

```bash
cd ~/Autonomous-Systems-Project/Simulation/ros_integration
source /opt/ros/humble/setup.bash
python3 mission_panel.py --task 2 --config driving_settings_real_car.yaml
```

Click **Play** in Gazebo, then **Start / Restart task**. The simulator provides the ToF-like range through the controller's integrated adapter; no fifth terminal is necessary.

## 6. Configuration profiles

| File | Intended use |
|---|---|
| [driving_settings_real_car.yaml](ros_integration/driving_settings_real_car.yaml) | **Recommended** — final motor-limited, robustness-validated simulation |
| [driving_settings_real_car_conservative.yaml](ros_integration/driving_settings_real_car_conservative.yaml) | Earlier 200 RPM conservative motor-limited experiment; not the final validated profile |
| [driving_settings_fast.yaml](ros_integration/driving_settings_fast.yaml) | Fastest ideal simulation experiment; not physically calibrated |
| [driving_settings_fast_balanced.yaml](ros_integration/driving_settings_fast_balanced.yaml) | Alternative faster ideal simulation trial |
| [driving_settings.yaml](ros_integration/driving_settings.yaml) | General tuning/experimentation profile |

Important parameters in the final real-car profile:

| Parameter | Value | Meaning |
|---|---:|---|
| `motor_rpm_limit` | 220 RPM | Assumed loaded per-wheel speed limit |
| `cruise_speed` | 0.77 m/s | Desired straight speed |
| `acceleration` | 0.75 m/s² | Acceleration ramp |
| `deceleration` | 0.90 m/s² | Normal braking ramp |
| `correction_speed` | 0.28 m/s | Speed during strong steering correction |
| `obstacle_slow_distance` | 1.43 m | Requested slowdown range |
| `switch_distance` | 1.10 m | ToF lane-change trigger range |
| `lane_change_speed` | 0.65 m/s | Maximum lane-change speed |
| `recenter_speed` | 0.26 m/s | Maximum rolling recovery speed |
| `emergency_stop_distance` | 0.20 m | Protective stopping threshold |
| `finish_speed` | 0.40 m/s | Requested final approach speed |
| `finish_deceleration` | 0.75 m/s² | Final braking rate |
| `independent_wheel_control` | true | Per-wheel encoder PI feedback |
| `robust_navigation` | true | Gyro bias calibration, guarded lane reacquisition and camera-assisted finish distance |

The actual selected speed may be lower because braking distance, turning rate, available wheel RPM and sensor safety conditions take precedence. To experiment, copy a profile, edit its parameters, and select that file with `--config`. Preserve the validated configuration as a reference.

## 7. Control architecture

```text
Camera image -> lane detection -> lateral + heading error / finish distance
                                             |
IMU -> gyro calibration + heading estimator -|
                                             v
Forward ToF -> obstacle distance -------> Mission controller
                                             |
                                             v
Wheel encoders <--- independent PI <- differential-drive targets
                                             |
                                             v
                               /cmd_vel -> Gazebo drive
```

The mission controller manages lane following, adaptive speed, obstacle-triggered lane switching, rolling recentering, and the final approach. It uses encoder and gyro odometry, and applies timestamped visual finish corrections when two marking endpoints agree. Independent wheel feedback compensates for differences in motor performance and scales the targets to respect available motor speed. Invalid/stale essential inputs and emergency obstacles cause protective stops.

### Vehicle and nominal hardware

| Quantity | Value |
|---|---:|
| CAD assembly mass | 1.69822 kg |
| Wheel diameter | 0.068 m |
| Wheel center separation | 0.20849 m |
| Wheel radius | 0.034 m |
| Nominal motor speed | 250 RPM (no-load rating supplied by team) |
| Theoretical straight speed at 250 RPM | approximately 0.89 m/s |
| Assumed loaded limit for validation | 220 RPM |

The rear drive axle is the `base_link` reference; ROS uses x forward, y left, z up. The two driven wheels are independently actuated; the front ball caster is passive.

Simulated sensor counterparts: Raspberry Pi Camera V1.3 (5 MP board, simulation output 320×240), MPU6050 (gyro and accelerometer), one forward VL53L0X ToF (narrow virtual ray fan converted to range), and two GA25-370 motor encoders. The camera pose and ground projection used by the simulation must be recalibrated for the actual mounting position.

### ROS interfaces for hardware and MATLAB/Simulink teams

| Topic | ROS message type | Meaning |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | Raw forward camera |
| `/imu/data` | `sensor_msgs/Imu` | IMU gyro/acceleration; SI units |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo-only internal ToF ray fan |
| `/tof/range` | `sensor_msgs/Range` | Single front distance in metres |
| `/joint_states` | `sensor_msgs/JointState` | Wheel encoder velocities in rad/s; joint names `left_wheel_joint`, `right_wheel_joint` |
| `/lane/error` | `std_msgs/Float32` | Normalized camera lateral error (not metres) |
| `/lane/heading_error` | `std_msgs/Float32` | Camera heading error in rad |
| `/lane/fused_heading_error` | `std_msgs/Float32` | Fused heading error in rad |
| `/lane/finish_distance` | `geometry_msgs/PointStamped` | Estimated finish distance in point.x, with image timestamp |
| `/lane/debug_image` | `sensor_msgs/Image` | Annotated camera view |
| `/lane/target_speed` | `std_msgs/Float32` | Target forward speed |
| `/lane/measured_speed` | `std_msgs/Float32` | Encoder-derived forward speed |
| `/mission/status` | `std_msgs/String` | Mission state |
| `/mission/pose` | `geometry_msgs/Pose2D` | Estimated course-relative x/y/heading |
| `/mission/lane_switches` | `std_msgs/Int32` | Completed lane changes |
| `/mission/completion_time` | `std_msgs/Float32` | Mission completion time in seconds |
| `/mission/commanded_peak_wheel_rpm` | `std_msgs/Float32` | Maximum absolute commanded wheel RPM |
| `/mission/measured_peak_wheel_rpm` | `std_msgs/Float32` | Maximum absolute measured wheel RPM |
| `/cmd_vel` | `geometry_msgs/Twist` | Linear x velocity (m/s), angular z velocity (rad/s) |

Simulator-specific nodes must not be used as physical sensor drivers. For hardware integration the adapter can be disabled with `-p simulate_range:=false` and replaced by a real VL53L0X ROS publisher. The physical team must determine the ESP32/Pi communication interface and where the per-wheel PI loop executes; do not duplicate two speed controllers in series without retuning. Validate encoder sign, scaling, timestamps, sensor calibration, emergency stop and command watchdog before autonomous driving.

## 8. Final robustness validation

The final profile passed all 32 recorded trials across Task 1 and Task 2 in Gazebo, including nominal repeats, ±4 cm starting offsets, ±12° heading errors, camera noise, reduced brightness, gyro bias/noise, ToF noise and one-second signal interruption, 15% left-drive imbalance, medium/low simulated tire friction and combined disturbances.

| Metric | Task 1 | Task 2 |
|---|---:|---:|
| Baseline pass count (before improvements) | 14/16 | 13/16 |
| Final pass count | **16/16** | **16/16** |
| Mean nominal completion time | 13.89 s | 16.20 s |
| Combined-disturbance time | 17.65 s | 19.11 s |
| Minimum outer lane clearance | 3.27 cm | 3.26 cm |
| Minimum modeled obstacle separation | N/A | 17.70 cm |
| Maximum observed wheel RPM | 220 | 220 |

Task 2 low-friction rear-edge finish overrun improved from 16.82 cm in the original test to 1.24 cm in the final test. The fastest **ideal** experiments separately recorded 10.43 s (Task 1) and 12.43 s (Task 2), but are not hardware-validated performance claims.

Data: [original robustness summary](ros_integration/validation/robustness_results.csv), [final 32-case summary](ros_integration/validation/final_validation_results.csv), and per-run final trajectory CSVs in the [validation directory](ros_integration/validation/). The clearance analysis uses sampled Gazebo ground-truth poses and conservative CAD body/tire envelopes; the results are not a proof of safety across all conditions.

### Reproduce tests

For the pure-Python controller tests:

```bash
cd ~/Autonomous-Systems-Project/Simulation/ros_integration
python3 -m unittest test_adaptive_speed test_motor_limits \
  test_wheel_feedback test_navigation_fusion
```

To reproduce the full robustness matrix, first close any interactive mission, then build/source the workspace as described above. Run:

```bash
cd ~/Autonomous-Systems-Project/Simulation/ros2_workspace
source /opt/ros/humble/setup.bash
source install/setup.bash
cd ../ros_integration
python3 -u validation/robust_suite.py team_rerun driving_settings_real_car.yaml
python3 validation/report_robustness.py team_rerun
```

This runs 32 headless Gazebo simulations in isolated namespaces, can take a substantial amount of time, and writes new logs, trajectory CSVs and `team_rerun_results.csv` under `validation/`. Existing results with the same prefix are skipped; use a new prefix to run again. No original final validation files are overwritten.

## 9. Troubleshooting and team handover

- Package not found: source both ROS Humble and the workspace `install/setup.bash` in the Gazebo terminal.
- No movement: verify Gazebo is playing, the correct task is selected, the lane detector is running, and wheel/IMU/ToF messages are available. Allow the stationary calibration to finish.
- Check available ROS topics with `ros2 topic list`; inspect mission state with `ros2 topic echo /mission/status`.
- If the restart panel cannot connect to Gazebo, ensure only one task world is running and its robot is named `amr`.
- If Gazebo graphics are slow on WSL, keep the included optimized meshes. The launch file uses software rendering for compatibility.
- For physical commissioning, measure loaded motor speed, encoder pulses per revolution, tire radius under load, wheel mismatch, acceleration, braking distance, traction, camera exposure/extrinsics, IMU bias and ToF reliable range before setting final competition speeds.

The simulation provides a reproducible engineering baseline for the MATLAB/Simulink, SolidWorks and hardware teams. It does not certify the actual vehicle or replace physical tests. Keep generated build files, private credentials, and unrelated team data out of commits.
