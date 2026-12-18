# Assignment solution in three simple steps

This is the submission-friendly explanation of the complete ROS 2 C++
solution. The three parts are deliberately kept separate:

1. **System identification:** watch the simulated car and learn how it moves.
2. **Model Predictive Control (MPC):** use the learned model to choose safe
   speed and steering commands.
3. **CSV path tracking and evaluation:** read the required path, follow it,
   and prove that the error stays below 1 metre.

The checked-in numbers are measurements from the completed Gazebo run, not
invented example results.

---

# Before starting: launch the simulator

Open a terminal and run:

```bash
cd ~/TII
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch gem_learned_mpc simulator.launch.py \
  world_name:=smaller_track.world \
  x:=0.0 y:=-3.0 yaw:=0.0 \
  start_rviz:=true
```

Leave this terminal running. Gazebo is the pretend real world, the GEM e2 is
the pretend real car, and ROS 2 carries messages between Gazebo and our C++
programs.

| Topic | Plain meaning |
|---|---|
| `/odom` | Gazebo tells us where the car is and how it is moving |
| `/ackermann_cmd` | Our code tells the car its requested speed and steering |

---

# Step 1 — System identification

## 1.1 Goal

We need a small mathematical copy of the Gazebo car. It only has to answer:

> If the car is here now and I give it this command, where will it be 0.1
> seconds later?

Learning this mathematical copy from observations is called **system
identification**.

## 1.2 State and input

A **state** is a small set of numbers describing the car now:

```text
state = [x, y, yaw, speed, yaw_rate]
```

| Value | Easy meaning | Unit |
|---|---|---|
| `x` | map position in one direction | m |
| `y` | map position in the other direction | m |
| `yaw` | direction in which the car points | rad |
| `speed` | forward movement per second | m/s |
| `yaw_rate` | how quickly the direction changes | rad/s |

The **input** is what we ask the car to do:

```text
input = [speed_command, steering_angle]
```

## 1.3 Collect the training data

Open a second terminal:

```bash
cd ~/TII
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch gem_learned_mpc collect_data.launch.py \
  output_csv:=$HOME/TII/src/data/gem_training.csv \
  duration:=120.0
```

The collector gently changes speed and steering using smooth sine waves. If
we only drive straight, the data cannot teach the model how the car turns.
The completed experiment recorded:

- 1,072 before-and-after observations;
- speeds from 0.0591 to 4.0035 m/s;
- left and right steering from -0.3694 to +0.3650 rad;
- yaw rates from -0.4636 to +0.6076 rad/s.

One CSV row is like two photographs with a driving instruction between them:

```text
current state + command + time gap -> next measured state
```

The responsible C++ file is `src/data_collector_node.cpp`.

## 1.4 Learn the equations

Run this after data collection has finished:

```bash
ros2 launch gem_learned_mpc identify.launch.py \
  input_csv:=$HOME/TII/src/data/gem_training.csv \
  model_file:=$HOME/TII/src/config/learned_model.yaml \
  validation_csv:=$HOME/TII/src/results/model_validation.csv
```

The program learns these equations:

```text
next_speed = a_v * current_speed
           + b_v * requested_speed
           + c_v

next_yaw_rate = a_r * current_yaw_rate
              + b_r * current_speed * tan(steering)
              + c_r
```

Why are these terms present?

- `current_speed` matters because a car cannot change speed instantly.
- `requested_speed` is where we ask the speed to go.
- `current_yaw_rate` remembers that an already-turning car continues turning.
- `speed * tan(steering)` is the basic turning relationship of a car.
- `c_v` and `c_r` catch tiny constant biases.

The program uses **least squares** to find the six unknown numbers. Imagine
trying some numbers, comparing every answer with Gazebo, squaring every
mistake, and adding those squares. Least squares finds the numbers that make
the total as small as possible. Eigen's QR solver performs this calculation
reliably in C++.

The learned values are:

```text
a_v =  0.9638580855
b_v =  0.0362440295
c_v =  0.0000673498

a_r =  0.8915397635
b_r =  0.0482648522
c_r = -0.0004884149
```

They are stored in `config/learned_model.yaml`, so they can be reviewed and
loaded without training again.

## 1.5 Predict position

Once the next speed and yaw rate are known, geometry gives position:

```text
middle_yaw = yaw + 0.5 * next_yaw_rate * dt
next_x     = x + next_speed * cos(middle_yaw) * dt
next_y     = y + next_speed * sin(middle_yaw) * dt
next_yaw   = yaw + next_yaw_rate * dt
```

Here, `dt` is about 0.1 seconds. `cos` finds the x part of forward movement,
and `sin` finds the y part. Using the middle direction improves accuracy while
the car turns.

This is a **hybrid model**: data teaches actuator behaviour, while known
geometry calculates planar movement. It is implemented in
`src/vehicle_model.cpp`.

## 1.6 Test honestly

The 1,072 rows are shuffled using a fixed seed:

- 857 rows (80%) teach the model;
- 215 rows (20%) are hidden during teaching and only validate it.

This is like learning from one question sheet and taking the test on a
different sheet. Testing on training rows would give an unfair score.

The score is RMSE, or Root Mean Squared Error:

```text
error = prediction - measurement
RMSE  = square_root(average(error * error))
```

Smaller is better. The held-out results are:

| Validation measurement | RMSE |
|---|---:|
| Speed | 0.029168 m/s |
| Yaw rate | 0.009047 rad/s |
| One-step x position | 0.013457 m |
| One-step y position | 0.017091 m |
| One-step 2D position | 0.021753 m |

**Step 1 conclusion:** the learned model predicts unseen simulator data
closely enough for short MPC predictions.

---

# Step 2 — Model Predictive Control

## 2.1 Goal

MPC is the driver. It repeatedly asks:

> Which speed and steering choices make my predicted future path best?

The name explains the idea:

- **Model:** use the equations learned in Step 1.
- **Predictive:** look into the future before acting.
- **Control:** choose and send a command.

## 2.2 One complete MPC cycle

Every 0.1 seconds, `src/mpc_controller_node.cpp` does this:

1. Read the newest car state from `/odom`.
2. Create 800 possible future command sequences.
3. Predict each sequence for 25 steps using the learned model.
4. Give each predicted future a badness score called a **cost**.
5. Select the sequence with the smallest cost.
6. Publish only its first command to `/ackermann_cmd`.
7. Read the next real measurement and solve everything again.

Twenty-five steps at 0.1 seconds means the controller looks 2.5 seconds ahead.
Sending only the first command matters because prediction is never perfect.
The controller corrects its plan after every real measurement. This is a
**receding horizon**.

## 2.3 Cost function

The controller compares futures using this main cost:

```text
cost = 36.0 * cross_track_error^2
     +  7.0 * heading_error^2
     +  1.0 * speed_error^2
     + steering effort penalty
     + speed-change penalty
     + steering-change penalty
```

- **Cross-track error** says how far the car is sideways from the route.
- **Heading error** says how different the car direction is from the route.
- **Speed error** says how far speed is from the desired speed.
- Change penalties prevent jerky pedal and steering commands.

The number 22 is largest because staying near the route is the most important
task. Squaring makes large mistakes especially expensive and prevents
positive and negative errors from cancelling.

## 2.4 Constraints and safety

The assignment speed limit is 20 km/h. ROS uses metres per second:

```text
20 / 3.6 = 5.5556 m/s
```

The C++ controller always clamps speed commands to at most 5.5556 m/s and
steering to +/-0.48 rad. Its large CTE weight continuously discourages moving
away from the route. The achieved error is logged separately and checked
against the 1-metre requirement; the experiment stayed inside it.

The experiment target is 3.0 m/s, but the controller slows for corners and
near the final point. A target is a request, not an order to drive dangerously
fast everywhere.

## 2.5 Why this is MPC

This is **sampling-based MPC**, also called random shooting MPC. It samples
legal command sequences and chooses the lowest-cost one. It does not need a
large QP or nonlinear solver, but it has every essential MPC property:

- an identified prediction model;
- a prediction horizon;
- a cost function;
- input and speed constraints;
- repeated closed-loop replanning;
- only the first best action being applied.

This keeps the C++ implementation small and readable while meeting the
assignment objective.

**Step 2 conclusion:** the controller uses Step 1's model to compare future
actions, obey the 20 km/h limit, and continuously choose the best action.

---

# Step 3 — CSV path tracking and proof

## 3.1 Goal

The MPC driver needs a road. It is stored in `data/example_path.csv` as x and
y coordinates:

```csv
x,y
0.0,-3.0
0.5,-3.0
1.0,-3.0
```

Coordinates must use the car's `odom` coordinate frame. The first point
should be close to the spawn position `(0, -3)`.

## 3.2 What the CSV loader does

The code in `src/csv_utils.cpp`:

1. reads the column names safely;
2. reads every x and y value;
3. rejects missing, invalid, or too-short paths;
4. computes yaw with `atan2(delta_y, delta_x)` if yaw is absent;
5. inserts points so neighbouring internal points are at most 0.4 m apart.

The supplied CSV becomes 97 smooth internal reference points. Even spacing
helps MPC look a consistent distance ahead.

## 3.3 Cross-track error

Cross-track error (CTE) is the shortest sideways distance from the car to a
nearby route segment. For segment direction `(dx, dy)` and car offset
`(car_x-a_x, car_y-a_y)`, the signed error is:

```text
CTE = (dx * (car_y-a_y) - dy * (car_x-a_x))
      / sqrt(dx*dx + dy*dy)
```

The sign tells which side of the route the car is on. The absolute value gives
the distance. The requirement is:

```text
absolute CTE <= 1.0 metre
```

The controller remembers progress and searches near its previous path index.
This prevents it jumping backwards when a route bends or crosses itself.

## 3.4 Run the path-following experiment

Reset or relaunch Gazebo at `(0, -3, 0)` after the identification drive. Then
run in a new sourced terminal:

```bash
cd ~/TII
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch gem_learned_mpc track_path.launch.py \
  path_csv:=$HOME/TII/src/data/example_path.csv \
  model_file:=$HOME/TII/src/config/learned_model.yaml \
  evaluation_csv:=$HOME/TII/src/results/mpc_tracking.csv \
  target_speed:=3.0
```

In RViz, set `Fixed Frame` to `odom`, then add:

| Topic | Suggested colour | Meaning |
|---|---|---|
| `/mpc/reference_path` | green | route read from CSV |
| `/mpc/predicted_path` | blue | future currently predicted by MPC |
| `/mpc/driven_path` | red | actual route travelled by the car |

Watch live error with:

```bash
ros2 topic echo /mpc/cross_track_error
```

## 3.5 Generate evidence plots

After the vehicle stops near the final point:

```bash
ros2 run gem_learned_mpc plot_results.py \
  --validation $HOME/TII/src/results/model_validation.csv \
  --tracking $HOME/TII/src/results/mpc_tracking.csv \
  --output-dir $HOME/TII/src/results
```

This generates `results/system_identification_validation.png` and
`results/cross_track_error.png`.

## 3.6 Measured final result

The completed path-tracking run recorded 244 samples over 23.967 seconds:

| Measurement | Result |
|---|---:|
| Cross-track RMSE | 0.255029 m |
| Maximum absolute CTE | 0.437227 m |
| Samples within the 1 m limit | 100% |
| Maximum measured speed | 2.1728 m/s = 7.82 km/h |
| Hard speed limit | 5.5556 m/s = 20 km/h |

The largest error was 0.437227 m, less than 1 m. Every recorded sample passed
the tracking limit. Maximum speed was also below 20 km/h.

**Step 3 conclusion:** the car read and followed the CSV route, stayed inside
the 1-metre requirement, obeyed the speed limit, and stopped at the end.

---

# Final assignment conclusion

```text
Gazebo observations
        |
        v
Step 1: learned vehicle model
        |
        v
Step 2: learned-model MPC controller
        |
        v
Step 3: CSV route + measured CTE proof
```

Model RMSE and path CTE measure different things. Low model RMSE proves the
model predicts the car well. Low CTE proves the complete closed-loop system
follows the route well. This solution demonstrates both.

# Code-to-requirement map

| Requirement | Main implementation |
|---|---|
| Collect varied data | `src/data_collector_node.cpp` |
| Fit and validate dynamics | `src/system_identifier_node.cpp` |
| Predict one vehicle step | `src/vehicle_model.cpp` |
| Read and prepare CSV path | `src/csv_utils.cpp` |
| MPC, cost, limits, and commands | `src/mpc_controller_node.cpp` |
| Start individual tasks | `launch/*.launch.py` |
| Learned coefficients | `config/learned_model.yaml` |
| Raw evidence | `data/gem_training.csv`, `results/*.csv` |
| Plots | `scripts/plot_results.py` |

# Short viva explanation

> First, I drove the Gazebo GEM vehicle with varied smooth speed and steering
> inputs and recorded 1,072 state transitions. I fitted first-order speed and
> yaw-rate dynamics using least squares and tested them on a separate 20%
> validation set. Second, I used that identified model in a sampling-based MPC
> that predicts 2.5 seconds ahead, scores 800 command sequences, applies only
> the first best command, and replans at 10 Hz. Third, I loaded an x-y path
> from CSV, generated headings and evenly spaced reference points, and measured
> cross-track error. Maximum CTE was 0.437 m, all samples were within the
> required 1 m, and vehicle speed remained below 20 km/h.
