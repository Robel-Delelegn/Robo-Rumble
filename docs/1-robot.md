# 1. The robot

Both sides use the same simulated **Unitree Go2 EDU**. EDU is the version with foot force sensors and full
low-level access. The model is Unitree's robot as published in MuJoCo Menagerie, 15.2 kg.

## Motors

Twelve motors, in the order of Unitree's SDK. The same order is used in `/lowstate` and `/lowcmd`.

| Number | Leg | Number | Leg |
|---|---|---|---|
| 0, 1, 2 | front right: hip, thigh, calf | 6, 7, 8 | rear right: hip, thigh, calf |
| 3, 4, 5 | front left: hip, thigh, calf | 9, 10, 11 | rear left: hip, thigh, calf |

- Hip moves the leg sideways, thigh and calf move it forwards and backwards.
- Standing is about `0.0, 0.9, -1.8` rad for every leg.
- Hip and thigh motors give 20.2 Nm in the direction they move and 23.4 Nm against it; calf motors 38.7 and 44.9 Nm.
- The full torque is available up to 13.5 rad/s (calf 7.0). From there it falls evenly to zero at 30.0 rad/s (calf 15.7).

Joint limits are in [the standard](../standard/rc2.md#motors-in-order).

## Where the sensors sit

Measured in metres from the centre of the body: x ahead, y left, z up.

| Sensor | Position | Direction |
|---|---|---|
| IMU | -0.0256, 0, 0.0423 | as the body |
| Lidar and its IMU | 0.2895, 0, -0.0468 | turned 2.8782 rad about the y axis, so it looks ahead and down |
| Front camera | 0.3272, 0, 0.0430 | straight ahead, 120 degrees wide |

To turn a lidar point into the body's frame:

```python
c, s = math.cos(2.8782), math.sin(2.8782)
body = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ point + [0.28945, 0, -0.046825]
```

## What the lidar can see

It sits under the nose. It sees well ahead and to the sides, and nothing behind the robot. It also sees parts of
its own legs. Of roughly 4,000 points in one cloud, this many land on a standing opponent (middle value of 12
directions the opponent may face):

| Distance between the robots' centres | Ahead | 45 degrees | Beside | Behind |
|---|---|---|---|---|
| 0.62 m | 369 | 115 | 19 | 0 |
| 1.2 m | 56 | 39 | 5 | 0 |
| 1.7 m | 13 | 22 | 2 | 0 |

At 1.2 m and more, single clouds can miss the opponent completely. The drop at the ring's edge shows up as points
on the lower floor: about 990 when a standing robot is 0.4 m from an edge ahead of it, 46 when the edge is behind it.
