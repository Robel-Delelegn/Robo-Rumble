# Sumo Standard: draft

Written by `./play standard`; do not edit by hand.

This is a draft. The robot has not been chosen yet, so do not train a final model on it.

## Robot

|  |  |
|---|---|
| Name | Unitree Go2 |
| Status | placeholder until the competition robot is chosen |
| Source | MuJoCo Menagerie, folder unitree_go2, commit 0b8773ab17a2472e819ac366cd9f73d4df352435 |
| Total mass (kg) | 15.206408 |
| Motors | 12 |
| Position gain kp | 150.0 |
| Damping gain kd | 1.5 |
| Body friction | 0.5 |
| Foot friction | 0.8 |
| Motor model | torque = kp * (target - angle) - kd * speed, limited to the motor's torque. In the last 20% before top speed the torque in the direction of motion fades to zero. |

## Motors, in order

| Joint | Low (rad) | High (rad) | Stand (rad) | Torque (Nm) | Speed (rad/s) |
|---|---|---|---|---|---|
| FL_hip_joint | -1.0472 | 1.0472 | 0.0 | 23.7 | 30.1 |
| FL_thigh_joint | -1.5708 | 3.4907 | 0.9 | 23.7 | 30.1 |
| FL_calf_joint | -2.7227 | -0.83776 | -1.8 | 45.43 | 15.7 |
| FR_hip_joint | -1.0472 | 1.0472 | 0.0 | 23.7 | 30.1 |
| FR_thigh_joint | -1.5708 | 3.4907 | 0.9 | 23.7 | 30.1 |
| FR_calf_joint | -2.7227 | -0.83776 | -1.8 | 45.43 | 15.7 |
| RL_hip_joint | -1.0472 | 1.0472 | 0.0 | 23.7 | 30.1 |
| RL_thigh_joint | -0.5236 | 4.5379 | 0.9 | 23.7 | 30.1 |
| RL_calf_joint | -2.7227 | -0.83776 | -1.8 | 45.43 | 15.7 |
| RR_hip_joint | -1.0472 | 1.0472 | 0.0 | 23.7 | 30.1 |
| RR_thigh_joint | -0.5236 | 4.5379 | 0.9 | 23.7 | 30.1 |
| RR_calf_joint | -2.7227 | -0.83776 | -1.8 | 45.43 | 15.7 |

## What your model receives (obs), in order

| Name | Size | Meaning |
|---|---|---|
| joint_pos | 12 | joint angles, rad |
| joint_vel | 12 | joint speeds, rad/s |
| gyro | 3 | IMU angular velocity, body frame, rad/s |
| accel | 3 | IMU accelerometer, body frame, m/s^2 |
| gravity | 3 | direction of down in the body frame; (0, 0, -1) when level |
| lin_vel | 3 | own velocity, body frame, m/s |
| pos | 3 | own body centre, ring frame, m; z is the height above the ring |
| yaw | 1 | own heading, ring frame, rad |
| ring_radius | 1 | current legal radius, m |
| opp_rel | 2 | opponent position seen from you: ahead, left, m |
| opp_height | 1 | opponent body centre above the ring, m |
| opp_yaw | 1 | opponent heading minus yours, rad (pi = facing you) |
| opp_up | 1 | 1 = opponent upright, 0 = on its side, -1 = on its back |
| time | 1 | seconds since the round started |

## Your model

|  |  |
|---|---|
| Input | obs: float32 [1, 47] |
| Output | action: float32 [1, 12] |
| Action meaning | target angle of each joint in rad, in motor order; clipped to the joint range |
| Optional memory | state_in / state_out: float32 [1, S], S up to 4096; zero at the start of each round |
| Runtime | ONNX Runtime 1.32.0, processor only, one thread |
| Operators | standard ONNX operators only, no custom operators, no external data files |

## Your ZIP file

|  |  |
|---|---|
| Zip contents | exactly manifest.json and model.onnx |
| Manifest | {"competitor": "...", "robot": "...", "standard": "..."}, each 1 to 40 characters |
| Max model (MB) | 50 |
| Isolation | no network, no other files, no access to the opponent |

## Limits

|  |  |
|---|---|
| Load (s) | 30.0 |
| One step (s) | 0.1 |
| All steps of a round (s) | 30.0 |
| Misses in a row to forfeit | 50 |
| Memory (MB) | 1024 |
| Processor percent | 100 |

## Ring and physics

|  |  |
|---|---|
| Simulator | MuJoCo 3.9.0 |
| Timestep (s) | 0.002 |
| Control rate (Hz) | 50.0 |
| Gravity (m/s²) | -9.81 |
| Ring radius (m) | 1.5 |
| Ring height (m) | 0.2 |
| Shrink start (s) | 20.0 |
| Shrink end (s) | 50.0 |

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
| Winner | most rounds won |
| Sudden death rounds if level | 3 |
| Sides | swapped every round |
| Loses | body centre outside the legal ring, knocked over, or forfeit |
| Knocked over | tilted more than 60 degrees for 3.0 s |
| Draw | both lose in the same control step |
