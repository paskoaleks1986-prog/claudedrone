# Gazebo flight-state records: wall touches, hits and falls

27 short flights of a small quadrotor **in simulation** (Gazebo + ArduPilot SITL). Nothing here was recorded on real hardware.

Each row of a record holds two answers to "what is the drone doing now":

- `state_true` — from the simulator, which knows the real pose, speed and wall clearance;
- `state_est` — from onboard data only (accelerometer, tilt against command, height estimate).

Comparing the two shows where the drone is wrong. Example: in `wall_v09_front` the drone hits a wall, but the
accelerometer peak stays below the impact threshold, so the onboard estimate misses it.

Good for testing an impact or fall detector without breaking a real drone. Too small to train a neural network.

## Files

| Path | Content |
|---|---|
| `records.zip` | all 27 records: `*.csv` (data) and `*.meta.json` (world, sensor layout, run settings) |
| `index.csv` | one line per record: description, world, true and estimated states seen |
| `samples/` | five records unpacked, to browse on GitHub |

## States

| Code | Name |
|---|---|
| 0 | ground |
| 1 | takeoff |
| 2 | flight |
| 3 | wall_contact |
| 4 | impact |
| 5 | fall |
| 6 | on_side |
| 7 | landed |

## How to read `state_est`

- The column holds what the onboard code reported **when the flight was recorded**. The code was improved later;
  the current version passes the checks for all 27 records (`simulation/help_scripts/layer_check.py --golden`).
  So a column can miss a state that the current code finds, for example `on_side` in `fast_descent_on_side`.
- `impact` is decided from different signals: the simulator sees a sharp change of true speed, the drone sees an
  accelerometer spike. The two can disagree on the same hit.

## Main columns

One row every 0.05 s. Read columns **by name**: some records have more columns than others.

| Column | Meaning |
|---|---|
| `t` | simulation time from the start of the episode, s |
| `roll_cmd`, `pitch_cmd`, `yaw_rate_cmd`, `thrust_cmd` | command sent to the autopilot |
| `x`, `y`, `z`, `yaw` | true pose from Gazebo, m and rad |
| `tof0` … `tof7` | eight range sensors every 45 degrees, `tof0` on the nose, 25 degree cone, up to 2 m |
| `roll_gt`, `pitch_gt`, `vx_gt`, `vy_gt`, `vz_gt` | true tilt and velocity |
| `height` | downward rangefinder, m |
| `roll_imu`, `pitch_imu` | tilt estimated by the autopilot |
| `gyro_*`, `acc_*` | IMU, rad/s and m/s2, body frame (forward, left, up) |
| `alt_z`, `alt_vz`, `alt_sigma` | height estimate and its uncertainty |
| `s1_*`, `s2_*` | the same sensors taken directly from Gazebo (`s1`) and through ROS 2 / MAVROS (`s2`) |

Full column list and recorder: `simulation/src/drone_sim/drone_sim/worm_recorder_node.py`.
State logic: `simulation/src/drone_sim/drone_sim/flight_state.py`.

## Limits

- Simulation only; sensor noise values are estimates, not measured on hardware.
- Only a few falls and on-side cases.
- Onboard detection is known to miss some wall hits.

License: same as the repository (MIT).
