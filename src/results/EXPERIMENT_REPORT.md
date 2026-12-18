# System identification and learned-model MPC experiment report

## 1. Assignment result

This experiment satisfies the requested three technical steps:

1. simulator data were recorded as `current state + command -> next state`;
2. a dynamics model was fitted and used inside Model Predictive Control (MPC);
3. the reference path was loaded from `data/example_path.csv`.

The car completed the path with a maximum cross-track error of **0.437227 m**.
Every recorded tracking sample was below the assignment limit of 1 m. The
controller's hard speed-command limit is 5.5556 m/s, which equals 20 km/h.

## 2. Experimental setup

- ROS 2 Jazzy on Ubuntu 24.04
- Gazebo Sim Harmonic 8.15.0
- Polaris GEM e2 simulator
- World: `smaller_track.world`
- Spawn pose: `x=0`, `y=-3`, `yaw=0`
- Controller update rate: 10 Hz
- MPC horizon: 18 steps, or 1.8 seconds
- Candidate control sequences per update: 500
- Requested path-tracking speed: 3.0 m/s
- Random seeds are fixed, making fitting and MPC sampling reproducible

Gazebo Transport was restricted to loopback (`GZ_IP=127.0.0.1`) and the private
partition `gem_learned_mpc`. This prevents VPN or stale Gazebo sessions from
injecting a second clock or world into the experiment.

## 3. System-identification data

The collector generated smooth, time-varying speed and steering commands for
120 simulated seconds. It recorded 1,072 transitions at approximately 0.1 s
per transition. The measured coverage was:

| Quantity | Minimum | Maximum |
|---|---:|---:|
| Measured speed | 0.0591 m/s | 4.0035 m/s |
| Measured yaw rate | -0.4636 rad/s | 0.6076 rad/s |
| Speed command | 0.5553 m/s | 3.8046 m/s |
| Steering command | -0.3694 rad | 0.3650 rad |

Both steering directions and a broad speed range are important. A dataset that
only drives straight cannot identify turning behavior.

Each row in `data/gem_training.csv` contains time, time step, current pose and
velocity, applied command, and the next measured pose and velocity.

## 4. Learned model

The state is:

```text
state = [x, y, yaw, speed, yaw_rate]
input = [requested_speed, steering_angle]
```

Least squares learned the speed and yaw-rate dynamics:

```text
next_speed = 0.9638580855 * speed
           + 0.0362440295 * requested_speed
           + 0.0000673498

next_yaw_rate = 0.8915397635 * yaw_rate
              + 0.0482648522 * speed * tan(steering_angle)
              - 0.0004884149
```

The remaining pose states use known planar motion equations:

```text
middle_yaw = yaw + 0.5 * next_yaw_rate * dt
next_x     = x + next_speed * cos(middle_yaw) * dt
next_y     = y + next_speed * sin(middle_yaw) * dt
next_yaw   = yaw + next_yaw_rate * dt
```

This hybrid approach is permitted by the assignment: data learn the difficult
actuator/turning response, while geometry supplies the exact relationship
between velocity and planar position.

## 5. Honest validation

The 1,072 samples were shuffled using a fixed seed. Approximately 80% (857
rows) fitted the coefficients; the remaining 20% (215 rows) were never shown
to the fitter. Their errors were:

| Held-out metric | RMSE |
|---|---:|
| Speed | 0.029168 m/s |
| Yaw rate | 0.009047 rad/s |
| One-step x position | 0.013457 m |
| One-step y position | 0.017091 m |
| One-step 2D position | 0.021753 m |

RMSE squares each error, averages the squares, and then takes the square root.
It therefore has the same unit as the quantity being measured.

![System-identification inputs, outputs, predictions and error](system_identification_validation.png)

## 6. MPC implementation

At every 0.1 s control update, MPC:

1. reads the newest `/odom` state;
2. creates 500 possible future speed/steering sequences;
3. rolls each sequence through the learned model for 18 steps;
4. scores cross-track, heading, speed, command size, and command smoothness;
5. sends only the first command from the lowest-cost sequence;
6. repeats using the next measured state.

The main cost is:

```text
22.0 * cross_track_error^2
+ 4.0 * heading_error^2
+ 1.2 * speed_error^2
+ steering and command-change penalties
```

Commands are clamped to a maximum speed of 5.5556 m/s (20 km/h) and steering
of +/-0.48 rad. The controller also slows for curves and near the final point.

## 7. CSV path-tracking result

`data/example_path.csv` contains human-readable `x,y` points. The loader
computes missing headings and interpolates the route to at most 0.4 m spacing,
producing 97 internal reference points.

The measured tracking run contained 244 control samples over 23.967 s:

| Tracking metric | Result |
|---|---:|
| Cross-track RMSE | 0.255029 m |
| Maximum cross-track error | 0.437227 m |
| Samples at or below 1 m | 100% |
| Maximum measured speed | 2.1728 m/s = 7.82 km/h |
| Assignment speed limit | 5.5556 m/s = 20 km/h |

The vehicle stopped when it reached the final path region. The last logged
nearest index was 94 of 96; the goal rule accepts this final two-point region
when the vehicle is within the 1 m goal tolerance.

![Absolute cross-track error and one-metre limit](cross_track_error.png)

## 8. Reproducing the evidence

With the simulator running, execute:

```bash
ros2 launch gem_learned_mpc collect_data.launch.py \
  output_csv:=$HOME/TII/src/data/gem_training.csv duration:=120.0

ros2 launch gem_learned_mpc identify.launch.py \
  input_csv:=$HOME/TII/src/data/gem_training.csv \
  model_file:=$HOME/TII/src/config/learned_model.yaml \
  validation_csv:=$HOME/TII/src/results/model_validation.csv
```

Reset the simulator to `(0,-3,0)`, then run:

```bash
ros2 launch gem_learned_mpc track_path.launch.py \
  path_csv:=$HOME/TII/src/data/example_path.csv \
  model_file:=$HOME/TII/src/config/learned_model.yaml \
  evaluation_csv:=$HOME/TII/src/results/mpc_tracking.csv \
  target_speed:=3.0

ros2 run gem_learned_mpc plot_results.py \
  --validation $HOME/TII/src/results/model_validation.csv \
  --tracking $HOME/TII/src/results/mpc_tracking.csv \
  --output-dir $HOME/TII/src/results
```

The raw evidence is retained in `data/gem_training.csv`,
`results/model_validation.csv`, and `results/mpc_tracking.csv`.
