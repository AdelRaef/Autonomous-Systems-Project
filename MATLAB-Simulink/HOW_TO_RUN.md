# MATLAB / Simulink — how to run everything

All MATLAB commands are typed in the **MATLAB Command Window**.
All Ubuntu commands are typed in the **Ubuntu 22.04 (WSL2)** window.

---

## 0. Before anything (every MATLAB session)

```matlab
cd('C:\Users\pc\Documents\GitHub\Autonomous-Systems-Project\MATLAB-Simulink\Matlab')
```

Choose the task in `amr_params.m` (line ~37), then **save the file**:

```matlab
c.task = 1;   % 1 = lane following
c.task = 2;   % 2 = obstacles + lane changes (orange boxes visible)
```

All settings (speeds, trigger distance, rpm limit) are in `amr_params.m`
(`c.g.*` = the same values as Gazebo's `driving_settings_real_car.yaml`).

---

## 1. Quick test without Simulink (a few seconds)

```matlab
sim_mission(1)      % Task 1 on the simple model, prints time + plot
sim_mission(2)      % Task 2
```

Expected: Task 1 ≈ 13.9 s, Task 2 ≈ 15.9 s, peak wheel ≈ 217 rpm.

---

## 2. Simscape run (Chassis3)

Set `c.task` in `amr_params.m` first, save, then run. The model's Stop time is
`c.T_stop`, so it stops by itself at 15 s (Task 1) or 17 s (Task 2):

```matlab
out = sim('Chassis3');
```

(or open `..\Simscape\Chassis3.slx` and press **Run** — but don't `clear` afterwards,
or `out` is lost.)

Check lane keeping / collisions:

```matlab
[p, c] = amr_params;
v = out.pose_log.signals.values; if ndims(v)==3, v = squeeze(v)'; end
R = check_lane(out.pose_log.time, v, p, c)
```

Save a run to keep it:

```matlab
save('simscape_task2.mat', 'out')      % load later with: load('simscape_task2.mat')
```

---

## 2b. Demo for the TA: the car senses the boxes, it does not memorise them

Task 2 only. In `amr_params.m` set `c.task = 2` and `c.demo`, save, run `out = sim('Chassis3');`
(the Command Window prints where the boxes are):

| `c.demo` | What happens |
|---|---|
| 0 | Real course (boxes at 4 m and 8 m) |
| 1 | Boxes moved to 5.5 m / 8.5 m: lane changes move with them (≈1.4 m before each box) |
| 2 | Boxes at random positions, new every run: car still avoids both |
| 3 | Sensor switched OFF: car drives straight through the first box |

Show the scope with `d` (sensor) and the mode (Selector on `lsnew`, element 6:
0 cruise, 1 lane change, 2 recenter, 3 finish, 4 finished, 5 blocked):
the lane change starts exactly when `d` drops to 1.10 m.
Set `c.demo = 0` again afterwards.

---

## 3. Comparison plots (MATLAB vs Gazebo) for the report

The task number must match the `c.task` the Simscape run used.

```matlab
T = compare_runs(2)              % Gazebo (team) vs MATLAB model
T = compare_runs(2, out)         % + Simscape
T = compare_runs(2, out, R)      % + live MATLAB-drives-Gazebo run (section 4)
T = compare_runs(2, [], R)       % live run without Simscape

exportgraphics(gcf, 'task2_comparison.png', 'Resolution', 200)
writetable(T, 'task2_comparison.csv')
```

Same with `1` for Task 1.

---

## 4. MATLAB drives the Gazebo robot (live, over ROS 2)

### 4a. Ubuntu — start Gazebo

```bash
ros2 launch amr_gazebo simulation.launch.py task:=2 model:=cad
```

Check the car appears at the start of the right lane, then press **Play** ▶ in Gazebo.
Do **not** run `mission_panel.py` / `mission_controller.py` (MATLAB is the controller).

### 4b. MATLAB — connect and drive

```matlab
clear all
cd('C:\Users\pc\Documents\GitHub\Autonomous-Systems-Project\MATLAB-Simulink\Matlab')
ros2_check                 % must list /odom /scan /cmd_vel and print an odom position
R = gazebo_drive(2);       % drives the course, prints each mode, plots at the end
```

To run again: in Ubuntu press Ctrl+C, relaunch (4a), Play, then `R = gazebo_drive(2);`.

---

## 5. One-time setup (already done on this laptop — only for a new PC)

**Windows PowerShell (admin):**
```powershell
wsl --install -d Ubuntu-22.04
```

**Windows PowerShell (normal) — let MATLAB see Ubuntu:**
```powershell
Set-Content -Path "$env:USERPROFILE\.wslconfig" -Value "[wsl2]`nnetworkingMode=mirrored" -Encoding ascii
wsl --shutdown
```

**Ubuntu — ROS 2 Humble + Gazebo:**
```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y software-properties-common curl locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-humble-desktop ros-humble-ros-gz ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-cv-bridge \
  ros-humble-rqt-image-view python3-colcon-common-extensions \
  python3-opencv python3-numpy python3-tk
```

**Ubuntu — copy and build the repo:**
```bash
cp -r /mnt/c/Users/pc/Documents/GitHub/Autonomous-Systems-Project ~/
cd ~/Autonomous-Systems-Project/Simulation/ros2_workspace
rm -rf build install log
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

**Ubuntu — network profile so large ROS messages survive (needed with mirrored mode):**
```bash
cat > ~/fastdds_udp.xml << 'EOF'
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>udp_only</transport_id>
      <type>UDPv4</type>
      <maxMessageSize>1400</maxMessageSize>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="udp_only_profile" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>udp_only</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
EOF
```

**Ubuntu — load everything in every new terminal (`~/.bashrc`):**
```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "export ROS_DOMAIN_ID=0" >> ~/.bashrc
echo "source ~/Autonomous-Systems-Project/Simulation/ros2_workspace/install/setup.bash" >> ~/.bashrc
echo "export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds_udp.xml" >> ~/.bashrc
source ~/.bashrc
```

If the repo changes on GitHub: copy it again (`cp -r ...`) and rebuild (`colcon build`).

---

## 6. Troubleshooting

| Problem | Fix |
|---|---|
| `Unrecognized function or variable 'out'` | Run `out = sim('Chassis3');` again (a `clear` deletes it) |
| Simscape car ignores the boxes | `c.task` is 1 — set it to 2 in `amr_params.m`, save, rerun |
| Mechanics Explorer keeps replaying | Press Pause there or close it; the simulation is already finished |
| `ros2_check` lists topics but times out | Gazebo not playing (press ▶), or the car didn't spawn — check `ros2 topic hz /odom` in Ubuntu |
| No car in Gazebo | Ctrl+C, `ros2 daemon stop`, relaunch; check `~/fastdds_udp.xml` exists |
| `ros2_check` lists no topics | Check `.wslconfig` (section 5), run `wsl --shutdown`, allow MATLAB through Windows Firewall |
| Commands with `Set-Content` / `wsl` | Those go in **Windows PowerShell**, not Ubuntu |

---

## Files

| File | What it is |
|---|---|
| `Matlab/amr_params.m` | All robot, course, sensor and controller settings |
| `Matlab/mission_step.m` | The controller (port of Gazebo's `mission_controller.py`) |
| `Matlab/range_sensor.m` | Virtual front ToF sensor (Simscape / simple model) |
| `Matlab/sim_mission.m` | Quick test on the simple model |
| `Matlab/compare_runs.m` | MATLAB vs Gazebo comparison plots + table |
| `Matlab/gazebo_drive.m` | MATLAB controls the Gazebo robot over ROS 2 |
| `Matlab/ros2_check.m` | Checks MATLAB can see Gazebo's topics |
| `Matlab/check_lane.m` | Lane clearance / collision check of a run |
| `Simscape/Chassis3.slx` | The Simscape Multibody model |
