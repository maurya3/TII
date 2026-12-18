# System Identification  + Gazebo Sim learned-model MPC for the Polaris GEM e2

This is a complete ROS 2 C++ solution for system identification and CSV-path
tracking. It targets the supported Ubuntu 24.04 combination:

- ROS 2 Jazzy;
- Gazebo Sim Harmonic (Gazebo Sim 8), not Gazebo Classic;
- the current `UIUC-Robotics/gem_simulator` ROS 2 simulator;
- C++17, `ament_cmake`, and `colcon`.

The package records simulator data, learns a dynamic model, validates it with
held-out RMSE, tracks an `x,y[,yaw]` CSV path with MPC, enforces 20 km/h, sends
paths to RViz2, and generates the assignment figures.
![DEMO](src/results/demo.gif) 

## Measured assignment result

The checked-in model and figures are from a real Gazebo experiment performed
on 11 December 2026, not placeholder values. The run collected 1,072 vehicle
transitions, used 80% for fitting and 20% for unseen validation, and then
tracked the supplied CSV path from a fresh simulator reset.
![Demo Video](demo_video.mp4)

| Measurement | Result |
|---|---:|
| Speed prediction RMSE | 0.029168 m/s |
| Yaw-rate prediction RMSE | 0.009047 rad/s |
| One-step position RMSE | 0.021753 m |
| Cross-track RMSE | 0.255029 m |
| Maximum cross-track error | 0.437227 m |
| Samples satisfying the 1 m limit | 100% |
| Maximum measured tracking speed | 2.1728 m/s (7.82 km/h) |

![System Identification Plot](src/results/system_identification_validation.png)

![Cross Track Error Data](src/results/cross_track_error.png)

The complete method, equations, coefficients, evidence, and interpretation are
in [results/EXPERIMENT_REPORT.md](results/EXPERIMENT_REPORT.md). The required
figures are [results/system_identification_validation.png](results/system_identification_validation.png)
and [results/cross_track_error.png](results/cross_track_error.png).

## ROS 2 interfaces

| Purpose | ROS 2 interface |
|---|---|
| Car command | `/ackermann_cmd`, `ackermann_msgs/msg/AckermannDrive` |
| Car state | `/odom`, `nav_msgs/msg/Odometry` |
| Reference route | `/mpc/reference_path`, `nav_msgs/msg/Path` |
| MPC prediction | `/mpc/predicted_path`, `nav_msgs/msg/Path` |
| Driven trail | `/mpc/driven_path`, `nav_msgs/msg/Path` |
| Tracking error | `/mpc/cross_track_error`, `std_msgs/msg/Float64` |

All online nodes set `use_sim_time:=true` so their clocks follow Gazebo's
bridged `/clock`. The odometry subscribers use sensor-data QoS so they can
receive either reliable or best-effort Gazebo bridge output.

## Native installation on Ubuntu 24.04 (no Docker)

This is the supported and documented workflow for this repository. First set
up a UTF-8 locale and the official ROS 2 package repository:

```bash
sudo apt update
sudo apt install -y locales software-properties-common curl
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository universe
```

```bash
export ROS_APT_SOURCE_VERSION=$(curl -s \
  https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F "tag_name" | awk -F\" '{print $4}')

curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"

sudo dpkg -i /tmp/ros2-apt-source.deb
```

Install ROS 2 Jazzy Desktop, Gazebo Harmonic integration, and build tools:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop ros-dev-tools \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ackermann-msgs ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers python3-colcon-common-extensions \
  python3-rosdep python3-matplotlib
```

Verify the native installations:

```bash
source /opt/ros/jazzy/setup.bash
ros2 --help
gz sim --versions
```

Create the workspace. Because this checkout is currently located at
`/home/dm/TII/src`, link that directory into a normal ROS 2 workspace:

```bash
mkdir -p ~/gem_ws/src
cd ~/gem_ws/src
git clone https://github.com/UIUC-Robotics/gem_simulator.git
cd gem_simulator
git checkout 7f8d37f711372079349677750c2dae4157737394
git submodule update --init --recursive
ln -s /home/dm/TII/src ~/gem_ws/src/gem_learned_mpc

cd ~/gem_ws
source /opt/ros/jazzy/setup.bash
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

The symbolic link means edits made in `/home/dm/TII/src` are immediately seen
by the workspace. Re-run `colcon build --symlink-install` after C++ changes.

## Complete assignment workflow

Every new terminal needs:

```bash
source /opt/ros/jazzy/setup.bash
source ~/gem_ws/install/setup.bash
```

### One-command live Gazebo + RViz demonstration

This starts the simulator, spawns the GEM, loads the identified model and CSV
path, runs MPC, and opens RViz with all path displays already configured:

```bash
ros2 launch gem_learned_mpc live_demo.launch.py \
  evaluation_csv:=/tmp/mpc_tracking.csv \
  target_speed:=3.0
```

In RViz, green is the CSV reference, blue is the current MPC prediction, and
red is the vehicle's actual driven path.

For the 120-metre smooth wavy route, use the obstacle-free world:

```bash
ros2 launch gem_learned_mpc live_demo.launch.py \\
  world_name:=empty.world \\
  path_csv:=$HOME/TII/src/data/long_wavy_path.csv \\
  model_file:=$HOME/TII/src/config/learned_model.yaml \\
  evaluation_csv:=$HOME/TII/src/results/long_wavy_tracking.csv \\
  target_speed:=5.555555556
```

The speed is a maximum target. MPC automatically slows where path curvature
requires it to protect the one-metre cross-track-error limit.

### 1. Launch modern Gazebo Sim and RViz2

```bash
ros2 launch gem_learned_mpc simulator.launch.py \
  world_name:=smaller_track.world \
  x:=0.0 y:=-3.0 yaw:=0.0 \
  start_rviz:=true
```

Confirm the interfaces before collecting data:

```bash
ros2 topic list | grep -E 'ackermann_cmd|odom|clock'
ros2 topic info /odom
ros2 topic echo /odom --once
```

The current simulator also supports, for example,
`world_name:=sonoma_raceway.world`. Choose a world with enough free space for
the automatic identification manoeuvre.

### 2. Collect varied simulator data

```bash
ros2 launch gem_learned_mpc collect_data.launch.py \
  output_csv:=/tmp/gem_training.csv \
  duration:=120.0
```

The node sends smooth changing speed and steering commands and records aligned
`current state + input -> next state` rows. Watch for obstacles. For manual
driving, set `automatic_commands:=false` and run the simulator teleop:

```bash
ros2 launch gem_launch gem_drive.launch.py max_speed:=4.0
```

### 3. Learn and validate the model

Use a source-tree model path so the fitted coefficients persist and can be
reviewed:

```bash
ros2 launch gem_learned_mpc identify.launch.py \
  input_csv:=/tmp/gem_training.csv \
  model_file:=$HOME/gem_ws/src/gem_learned_mpc/config/learned_model.yaml \
  validation_csv:=/tmp/model_validation.csv
```

The node uses 80% for least-squares fitting and keeps 20% unseen for validation.
It prints speed, yaw-rate, x, y, and position RMSE with units.

### 4. Prepare the CSV route

The simplest accepted format is:

```csv
x,y
0.0,-3.0
0.5,-3.0
1.0,-3.0
```

An optional `yaw` column uses radians. With no yaw, the C++ loader computes it.
Coordinates must be in the same `odom` frame as `/odom`, and the first point
must be close to the spawn pose. The loader automatically interpolates gaps to
at most 0.4 m, although naturally smooth source points are still better. Update
`data/example_path.csv` for the selected Gazebo world. The supplied example
starts at the simulator's default `(0,-3)` pose but still must be checked for
obstacles in the chosen world.

### 5. Run learned-model MPC

```bash
ros2 launch gem_learned_mpc track_path.launch.py \
  path_csv:=$HOME/gem_ws/src/gem_learned_mpc/data/example_path.csv \
  model_file:=$HOME/gem_ws/src/gem_learned_mpc/config/learned_model.yaml \
  evaluation_csv:=/tmp/mpc_tracking.csv \
  target_speed:=3.0
```

The C++ controller independently caps every command at 5.5556 m/s (20 km/h).
It slows for bends and the final waypoint.

### 6. Display the result in RViz2

Set **Fixed Frame** to `odom`. Add three **Path** displays:

- `/mpc/reference_path` in green;
- `/mpc/predicted_path` in blue;
- `/mpc/driven_path` in red.

If RViz2 was not launched with the simulator, run `rviz2` in another sourced
terminal. Check live CTE with:

```bash
ros2 topic echo /mpc/cross_track_error
```

### 7. Generate the required figures

```bash
ros2 run gem_learned_mpc plot_results.py \
  --validation /tmp/model_validation.csv \
  --tracking /tmp/mpc_tracking.csv \
  --output-dir results
```

Outputs are `system_identification_validation.png` and
`cross_track_error.png`. Report these measured values; do not report the
placeholder YAML coefficients as experiment results.

## Troubleshooting

### No `/odom`

```bash
ros2 topic list
gz topic -l | grep odom
ros2 node list | grep bridge
```

The simulator's `gem_init.launch.py` starts the `ros_gz_bridge`. Ensure Gazebo
is running and unpaused and that `/clock` changes.

### Package not found

```bash
cd ~/gem_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 pkg prefix gem_learned_mpc
```

### Gazebo GUI does not open

Check `echo "$DISPLAY"`; on Ubuntu Desktop it should normally be set. To test
rendering without GPU acceleration, run `LIBGL_ALWAYS_SOFTWARE=1 gz sim`.

### Tracking error exceeds one metre

Verify the coordinate frame and start point first. Identification data must
cover the controller's complete operating range: up to 5.5556 m/s and about
`+/-0.48` rad steering. Use `empty.world` when collecting the high-speed data
so the automatic excitation has clear space. Then refit the model before
running MPC.

Remember that 20 km/h is a maximum limit, not a required speed at every path
point. The controller uses identified steering dynamics and path curvature to
reach the target on straights and slow before bends. Forcing 20 km/h through a
tight curve can violate the 1 m CTE requirement even with a correct model.

## Verification

The model and CSV code has a standalone C++ test in `test/model_csv_test.cpp`.
Run all package tests after building:

```bash
cd ~/gem_ws
colcon test --packages-select gem_learned_mpc
colcon test-result --verbose
```
