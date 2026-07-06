# ros2_ekf_fusion

![CI](https://github.com/Aditya2545/ros2_ekf_fusion/actions/workflows/ci.yml/badge.svg)
![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue)
![License: MIT](https://img.shields.io/badge/License-MIT-green)

A **5-state Extended Kalman Filter** fusing **wheel-encoder odometry** and **IMU**
for planar mobile-robot localization.

- **ROS-free C++17 / Eigen core** (`src/ekf.cpp`) — unit-testable, reusable outside ROS
- **ROS 2 Humble wrapper node** subscribing `nav_msgs/Odometry` + `sensor_msgs/Imu`,
  publishing `odometry/filtered` and an optional `odom → base_link` TF
- **11 gtest unit tests** covering the motion model, angle wrapping across the ±π seam,
  covariance health (symmetry / positive semi-definiteness via Joseph-form updates),
  and a full fusion cycle against biased odometry
- **Reproducible offline evaluation** quantifying drift reduction (fixed seed — run it yourself)
- **GitHub Actions CI**: colcon build + test + evaluation on every push

## Why

Wheel odometry drifts: velocity scale errors (tire wear, pressure) and yaw-rate bias
(wheel-diameter mismatch, slip) accumulate into unbounded position error. An IMU
provides absolute heading with bounded error but no position. Fusing the two keeps
the encoder's good velocity information while letting the IMU pin down heading —
which is where most dead-reckoning position error actually comes from.

## Filter design

State: `[x, y, yaw, v, omega]`

**Motion model** (constant velocity / yaw rate):

```
x     += v · cos(yaw) · dt
y     += v · sin(yaw) · dt
yaw   += omega · dt
v, omega : constant, driven by process noise
```

**Measurement models**

| Sensor | Measures | Notes |
|---|---|---|
| Wheel odometry | `[v, omega]` | yaw-rate variance deliberately inflated — encoders are the biased sensor |
| IMU | `[yaw, omega]` | innovation is angle-wrapped across the ±π seam |

Covariance updates use the **Joseph form** for numerical stability.

## Results — offline evaluation

120 s weaving trajectory, 100 Hz ground truth. Wheel odometry (50 Hz) with 2 %
velocity scale error and 0.005 rad/s yaw-rate bias; IMU (100 Hz) with σ = 0.05 rad
heading noise and a 0.002 rad/s gyro bias. Fixed seed (42):

| Estimator | Position RMSE | Final drift (120 s) |
|---|---|---|
| Dead reckoning (wheel odometry only) | 4.230 m | 9.379 m |
| **EKF (odometry + IMU)** | **0.349 m** | **0.618 m** |

**≈ 92 % drift reduction** (91.8–92.6 % across random seeds).

![Evaluation](docs/evaluation.png)

Reproduce it:

```bash
ros2 run ros2_ekf_fusion offline_eval trajectory.csv
python3 src/ros2_ekf_fusion/scripts/plot_results.py trajectory.csv
```

## Build

```bash
sudo apt install libeigen3-dev
cd ~/ros2_ws/src && git clone https://github.com/Aditya2545/ros2_ekf_fusion.git
cd ~/ros2_ws
colcon build --packages-select ros2_ekf_fusion
source install/setup.bash
```

## Test

```bash
colcon test --packages-select ros2_ekf_fusion
colcon test-result --verbose
```

## Run (live, e.g. TurtleBot3 in Gazebo)

```bash
# Terminal 1 — simulation
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Terminal 2 — EKF
ros2 launch ros2_ekf_fusion ekf_fusion.launch.py

# Terminal 3 — drive around and watch the fused estimate
ros2 run turtlebot3_teleop teleop_keyboard
ros2 topic echo /odometry/filtered
```

Topics and frames are remappable; noise parameters live in
[`config/ekf_params.yaml`](config/ekf_params.yaml).

## Package layout

```
ros2_ekf_fusion/
├── include/ros2_ekf_fusion/ekf.hpp   # 5-state EKF core (ROS-free)
├── src/ekf.cpp
├── src/ekf_fusion_node.cpp           # ROS 2 wrapper node
├── eval/offline_eval.cpp             # reproducible drift evaluation
├── test/test_ekf.cpp                 # 11 gtest unit tests
├── launch/ekf_fusion.launch.py
├── config/ekf_params.yaml
├── scripts/plot_results.py
└── .github/workflows/ci.yml
```

## License

MIT
