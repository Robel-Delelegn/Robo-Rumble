# Robo-Rumble Standard: rc2

Written by `./play standard`; do not edit by hand.

**Draft, not locked: do not train for the competition yet.** Fine for trying things out; anything may still change until version 1.

## Robot

|  |  |
|---|---|
| Name | Unitree Go2 |
| Version | Go2 EDU: the only version with foot force sensors and with full low-level access for your own programs |
| Source | MuJoCo Menagerie, folder unitree_go2, commit 0b8773ab17a2472e819ac366cd9f73d4df352435 |
| Total mass (kg) | 15.206408 |
| Motors | 12 |
| Body friction | 0.5 |
| Foot friction | 0.8 |

## Motors, in order

| Index | Joint | Low (rad) | High (rad) | Stand (rad) | Torque driving (Nm) | Torque braking (Nm) | Full torque up to (rad/s) | Top speed (rad/s) |
|---|---|---|---|---|---|---|---|---|
| 0 | FR_hip_joint | -1.0472 | 1.0472 | 0.0 | 20.2 | 23.4 | 13.5 | 30.0 |
| 1 | FR_thigh_joint | -1.5708 | 3.4907 | 0.9 | 20.2 | 23.4 | 13.5 | 30.0 |
| 2 | FR_calf_joint | -2.7227 | -0.83776 | -1.8 | 38.7 | 44.9 | 7.0 | 15.7 |
| 3 | FL_hip_joint | -1.0472 | 1.0472 | 0.0 | 20.2 | 23.4 | 13.5 | 30.0 |
| 4 | FL_thigh_joint | -1.5708 | 3.4907 | 0.9 | 20.2 | 23.4 | 13.5 | 30.0 |
| 5 | FL_calf_joint | -2.7227 | -0.83776 | -1.8 | 38.7 | 44.9 | 7.0 | 15.7 |
| 6 | RR_hip_joint | -1.0472 | 1.0472 | 0.0 | 20.2 | 23.4 | 13.5 | 30.0 |
| 7 | RR_thigh_joint | -0.5236 | 4.5379 | 0.9 | 20.2 | 23.4 | 13.5 | 30.0 |
| 8 | RR_calf_joint | -2.7227 | -0.83776 | -1.8 | 38.7 | 44.9 | 7.0 | 15.7 |
| 9 | RL_hip_joint | -1.0472 | 1.0472 | 0.0 | 20.2 | 23.4 | 13.5 | 30.0 |
| 10 | RL_thigh_joint | -0.5236 | 4.5379 | 0.9 | 20.2 | 23.4 | 13.5 | 30.0 |
| 11 | RL_calf_joint | -2.7227 | -0.83776 | -1.8 | 38.7 | 44.9 | 7.0 | 15.7 |

## Sensor positions

|  |  |
|---|---|
| Frame | metres from the centre of the body (base link): x ahead, y left, z up |
| Body imu | [-0.02557, 0.0, 0.04232] |
| Lidar | [0.28945, 0.0, -0.046825] |
| Lidar turned about y (rad) | 2.8782 |
| Front camera | [0.32715, -3e-05, 0.04297] |
| Front camera width of view (degrees) | 120.0 |

## Topics

| Topic | Message | Direction | Rate |
|---|---|---|---|
| /lowstate | unitree_go/msg/LowState | you subscribe | 50 Hz |
| /utlidar/cloud | sensor_msgs/msg/PointCloud2 | you subscribe | 15.4 Hz |
| /utlidar/imu | sensor_msgs/msg/Imu | you subscribe | 50 Hz |
| /frontvideostream | unitree_go/msg/Go2FrontVideoData | you subscribe | 15 Hz (assumption) |
| /lowcmd | unitree_go/msg/LowCmd | you publish | one for every /lowstate |

## What the topics contain

| Topic | Reading | Size | Unit | Meaning | Noise |
|---|---|---|---|---|---|
| /lowstate | tick | 1 | ms | LowState.tick: the robot's clock, 0 at the start of the round | none |
| /lowstate | motor_q | 12 | rad | MotorState.q: angle of each motor | ±0.01 (Unitree's training code) |
| /lowstate | motor_dq | 12 | rad/s | MotorState.dq: speed of each motor | ±1.5 (Unitree's training code) |
| /lowstate | motor_ddq | 12 | rad/s² | MotorState.ddq: acceleration of each motor | ±5 (assumption) |
| /lowstate | motor_tau_est | 12 | Nm | MotorState.tau_est: torque each motor estimates it gives | ±0.5 (assumption) |
| /lowstate | imu_quaternion | 4 | w, x, y, z | IMUState.quaternion: orientation of the body. Its heading starts at a random value every round, so it says nothing about the ring, and drifts by up to 1 degree a minute (assumption) | ±0.05 rad on each axis (Unitree's training code) |
| /lowstate | imu_rpy | 3 | rad | IMUState.rpy: the same orientation as roll, pitch, yaw | as imu_quaternion |
| /lowstate | imu_gyroscope | 3 | rad/s | IMUState.gyroscope: turning speed, body frame | ±0.2 (Unitree's training code) |
| /lowstate | imu_accelerometer | 3 | m/s² | IMUState.accelerometer, body frame: about 0, 0, 9.8 when standing | ±0.3 (assumption) |
| /lowstate | foot_force | 4 | N | LowState.foot_force: push on each foot (FR, FL, RR, RL). The real robot gives raw numbers without a published unit; here it is newtons | ±5 (assumption) |
| /utlidar/imu | lidar_imu_gyroscope | 3 | rad/s | The IMU inside the lidar: turning speed, lidar frame | ±0.2 (assumption) |
| /utlidar/imu | lidar_imu_accelerometer | 3 | m/s² | The IMU inside the lidar: accelerometer, lidar frame | ±0.3 (assumption) |
| /utlidar/cloud | lidar_points | 4156 x 4 | m, m, m, s | Latest point cloud, lidar frame: x, y, z and the time since lidar_stamp. Rays that hit nothing are left out; unused rows at the end are 0 | distance ±0.02 m (Unitree's data sheet) |
| /utlidar/cloud | lidar_stamp | 1 | s | Time of the first point of the latest cloud, on the clock of tick. It changes when a new cloud arrives | none |
| /frontvideostream | camera_720p | 720 x 1280 x 3 | 0-255 | Front camera, red green blue, rows from the top, 1280x720 | none |
| /frontvideostream | camera_360p | 360 x 640 x 3 | 0-255 | Front camera, red green blue, rows from the top, 640x360 | none |
| /frontvideostream | camera_180p | 180 x 320 x 3 | 0-255 | Front camera, red green blue, rows from the top, 320x180 | none |
| /frontvideostream | camera_stamp | 1 | s | Time of the latest picture, on the clock of tick. It changes when a new picture arrives | none |

## Lidar

|  |  |
|---|---|
| Model | Unitree L2 |
| Points per message at most | 4156 |
| Points per second | 64000 |
| Turns per second | 5.55 |
| Sweeps per second | 216.0 |
| View (degrees) | [360, 90] |
| Range (m) | [0.05, 30.0] |

## Camera

|  |  |
|---|---|
| Sizes | 720p 1280 x 720, 360p 640 x 360, 180p 320 x 180 |
| Format | JPEG, quality 95 |

## Motor command

|  |  |
|---|---|
| Motor model | torque = tau + kp * (q - angle) + kd * (dq - speed), worked out again at every physics step and then limited to the motor's torque, which fades to zero between the full-torque speed and the top speed |
| Mode | 1 = motor on, anything else = off |
| Accepted range | q ±100 rad, dq ±1000 rad/s, tau ±1000 Nm, kp 0 to 1000, kd 0 to 50; values beyond are cut to it. These ranges are ours, Unitree publishes none |
| No target | q = 2.146e9 means no position target, dq = 16000 no speed target, as in Unitree's SDK |
| Until the first command | standing, kp 60, kd 5 |
| Invalid | a command with NaN or infinity counts as missed |
| Motors 12 to 19 | ignored |
| Crc | not checked |

## Ring and physics

|  |  |
|---|---|
| Simulator | MuJoCo 3.9.0 |
| Timestep (s) | 0.004 |
| Control rate (Hz) | 50.0 |
| Gravity (m/s²) | -9.81 |
| Ring radius (m) | 1.5 |
| Ring height (m) | 0.2 |
| Distance from centre to walls (m) | 4.3 |
| Wall height (m) | 0.56 |

## Starting positions

| Name | Sideways (m) | Heading (degrees) |
|---|---|---|
| Face to face | 0.0 | 0.0 |
| Offset | 0.4 | 0.0 |
| Angled | 0.0 | 45.0 |
| Side on | 0.0 | 90.0 |
| Back to back | 0.0 | 180.0 |

## About the starts

|  |  |
|---|---|
| Distance from centre (m) | 0.85 |
| Random variation | distance 0.05, sideways 0.05, heading 0.08, joints 0.03 |
| Mirrored | both robots get the same start, turned by 180 degrees |

## Match

|  |  |
|---|---|
| Rounds | 5 |
| Round (s) | 120.0 |
| Winner | most rounds won |
| Sudden death rounds if level | 3 |
| Sides | swapped every round |
| Loses | body centre outside the ring, knocked over, or the program failed |
| Knocked over | body tilted more than 60 degrees for 3.0 s |
| When time runs out | the robot whose body centre is nearer the ring's centre wins; less than 0.01 m apart is a draw |
| Draw | both lose in the same control step, or the physics breaks down |

## Limits

|  |  |
|---|---|
| From start to first command (s) | 60.0 |
| First command of a round (s) | 10.0 |
| Every other command (s) | 0.1 |
| Answering time per round (s) | 60.0 |
| Misses in a row to be out | 50 |

## Your entry

|  |  |
|---|---|
| File | a folder, or a ZIP of it, with robot.yaml, your ROS 2 program and everything it loads |
| Largest zip (MB) | 300 |
| Largest unpacked (MB) | 1000 |
| Most files | 2000 |

## robot.yaml

| Field | Required | Most characters | Meaning |
|---|---|---|---|
| standard | yes | 16 | the version of the standard the entry was made for |
| robot_name | yes | 24 | the name of your robot, shown in the match |
| competitor | yes | 32 | your name or nickname, shown in the match |
| program | yes | 200 | the file that starts your ROS 2 node, for example main.py. A .py file is started with Python, any other file is run directly |
| team | no | 32 | your team, shown next to the competitor |
| color | no | 7 | the colour of your robot and score, as "#rrggbb" in quotes |
| description | no | 200 | one or two sentences about the robot |

## Software

|  |  |
|---|---|
| Ubuntu | 24.04 |
| Ros | ROS 2 Jazzy with Cyclone DDS |
| Python | 3.12 |
| Graphics card | hidden from entries, models run on the processor |
| Python packages | mujoco==3.9.0, numpy==2.6.0, PyYAML==6.0.5, opencv-python-headless==5.1.0.95, onnx==1.24.0, onnxruntime==1.32.0 |
