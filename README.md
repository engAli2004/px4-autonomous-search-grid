# Autonomous UAV Search Grid (ROS 2 + PX4 Offboard)

<video src="https://github.com/user-attachments/assets/4c487a65-d2ad-4164-88a3-d9ef8bfdcea1" controls="controls" muted="muted" width="100%"></video>

## Overview
A ROS 2 node that flies a PX4 quadcopter (Gazebo `gz_x500`, SITL) over a 30 × 30 m lawnmower (boustrophedon) search pattern in Offboard mode, plus a script that compares the commanded setpoints with the flown trajectory from the PX4 flight log.

## How it works
| Part | Details |
|---|---|
| `src/grid_pilot.py` | Builds the waypoint list (30 × 30 m, 10 m row spacing, 5 m altitude), publishes `OffboardControlMode` and `TrajectorySetpoint` at 10 Hz, switches PX4 to Offboard and arms after 3 s, then moves to the next waypoint every 10 s |
| Setpoints | Position only; unused velocity, acceleration and jerk fields are set to `NaN` so PX4 tracks position alone (zeros would be read as a zero-velocity feed-forward) |
| Middleware | ROS 2 Humble, `px4_msgs`, Micro XRCE-DDS Agent |
| `src/analyze_flight.py` | Loads the `vehicle_local_position` and `trajectory_setpoint` CSVs exported from the `.ulg` log, interpolates setpoints onto the position timestamps, prints per-axis RMSE and saves a 3D plot |

Waypoints flown: (0, 0) → (30, 0) → (30, 10) → (0, 10) → (0, 20) → (30, 20) → (30, 30) → (0, 0), at 5 m altitude (NED `z = -5`).

## Results
![Flight trajectory](results/thesis_flight_plot.png)
*Red dashed: ROS 2 setpoints. Blue: position from PX4 telemetry.*

`analyze_flight.py` computes the x / y / z RMSE between the setpoints and the PX4 position from a flight log (the log itself is not included in this repository).

Because the setpoint jumps to the next corner (10–30 m away) every 10 s, this RMSE includes the time the drone spends travelling between corners, not just how closely it holds a path. A smoother reference (interpolated setpoints along each leg) would give a fairer tracking metric.

## Run it
Requirements: Ubuntu 22.04, ROS 2 Humble, PX4-Autopilot with Gazebo, Micro XRCE-DDS Agent, a workspace with `px4_msgs`, and `pip3 install pandas numpy matplotlib pyulog`.

1. **PX4 SITL**
   ```bash
   cd ~/PX4-Autopilot
   make px4_sitl gz_x500
   # in the PX4 shell: disable the RC-loss failsafe for simulation
   param set NAV_RCL_ACT 0
   ```
2. **Micro XRCE-DDS Agent**
   ```bash
   MicroXRCEAgent udp4 -p 8888
   ```
3. **Grid pilot**
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/px4_ros_ws/install/setup.bash   # workspace with px4_msgs
   python3 src/grid_pilot.py
   ```
4. **Analysis** (after landing)
   ```bash
   # convert the newest PX4 log to CSV, then analyse
   ulog2csv -m vehicle_local_position,trajectory_setpoint <log>.ulg
   python3 src/analyze_flight.py   # run in the folder containing the CSV files
   ```
   PX4 SITL logs are under `PX4-Autopilot/build/px4_sitl_default/rootfs/log/`.

## Limitations
- Simulation only (Gazebo SITL).
- Time-based waypoint switching (every 10 s), not distance-based: the drone moves on whether or not it reached the corner.
- Step setpoints with no trajectory shaping, so the vehicle accelerates hard at each corner.

## License
MIT. See [LICENSE](LICENSE).
