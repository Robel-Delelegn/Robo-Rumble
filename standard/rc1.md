# Robo-Rumble Standard: rc1

**Superseded by rc2. Kept for reference only: rc1 described model-only entries, which no longer exist.**

Written by `./play standard`; do not edit by hand.

**This is a release candidate and may still change.** Fine for trying out training; wait for v1 before training your final model.

## Robot

|  |  |
|---|---|
| Name | Unitree Go2 |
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

| Index | Name | Unit | Source | Usual range | Meaning |
|---|---|---|---|---|---|
| 0-11 | joint_pos | rad | robot | joint range | angle of each joint, in motor order |
| 12-23 | joint_vel | rad/s | robot | +-30 | speed of each joint, in motor order |
| 24-26 | gyro | rad/s | robot | +-10 | IMU: turning speed, body frame |
| 27-29 | accel | m/s^2 | robot | +-50, short peaks above | IMU: accelerometer, body frame; about (0, 0, 9.8) when standing |
| 30-32 | gravity | - | robot | -1 to 1 | IMU: direction of down, body frame; (0, 0, -1) when level |
| 33-44 | last_action | rad | robot | joint range | your previous answer as it was applied; the standing pose at the start |
| 45-47 | lin_vel | m/s | arena | +-3 | your velocity, body frame |
| 48-50 | pos | m | arena | x, y: +-1.5; z: 0 to 0.4 | your body centre, ring frame; z is the height above the ring |
| 51 | yaw | rad | arena | -pi to pi | your heading, ring frame |
| 52 | ring_radius | m | arena | 1.5 down to 0 | current size of the legal ring |
| 53-54 | opp_rel | m | arena | +-3 | opponent's position seen from you: ahead, left (heading frame) |
| 55-56 | opp_vel | m/s | arena | +-3 | opponent's velocity over the ground: ahead, left (your heading frame) |
| 57 | opp_height | m | arena | 0 to 0.4 | opponent's body centre above the ring |
| 58 | opp_yaw | rad | arena | -pi to pi | opponent's heading minus yours; pi = facing you |
| 59 | opp_up | - | arena | -1 to 1 | 1 = opponent upright, 0 = on its side, -1 = on its back |
| 60 | time | s | arena | 0 to 50 | time since the round started |

## About the observation

|  |  |
|---|---|
| Source | robot: a real Go2 has this sensor. arena: measured from outside; a real Go2 does not know it |
| Ring frame | origin at the ring centre; you always start on the negative x side, whichever side you are on |
| Body frame | x ahead, y left, z up, fixed to the body. Heading frame: the same, but kept level |
| Noise and delay | none, and no delay: the values are exact, from the moment before your answer is used |

## Your model's input and output

|  |  |
|---|---|
| Input | obs: float32 [1, 61] |
| Output | action: float32 [1, 12] |
| Action meaning | target angle of each joint in rad, in motor order; clipped to the joint range |
| Action example | stand still = 0.0, 0.9, -1.8 for every leg |
| Optional memory | state_in / state_out: float32 [1, S], S up to 4096; zero at the start of each round |
| Runtime | ONNX Runtime 1.32.0, processor only, one thread |
| Opset | 13 to 23 |
| Operators | standard ONNX operators only, no custom operators, no external data files |
| Normalization | put any scaling inside the model; the platform sends and expects plain units |

## Your file

|  |  |
|---|---|
| File | one .onnx file with the weights inside |
| Metadata | robo_rumble_standard = the name of this standard (the export tool writes it) |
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
| Timestep (s) | 0.004 |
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
| Draw | both lose in the same control step, or the physics breaks down |
