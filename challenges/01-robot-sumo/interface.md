# Interface: topics in and out

The robot is a [Unitree Go2](robot/README.md).

Names and messages are those of a real Go2. `unitree_go` is Unitree's own message package; `./setup.sh` builds it.
Both robots use the same names. The match starts your program inside its robot's own ROS domain, so it sees only its own robot
and runs unchanged on either side. Don't set `ROS_DOMAIN_ID` or `domain_id` yourself.

| Topic | Message | You | Rate |
|---|---|---|---|
| `/lowstate` | `unitree_go/msg/LowState` | **subscribe** | 50 Hz |
| `/utlidar/cloud` | `sensor_msgs/msg/PointCloud2` | if you like | 15.4 Hz |
| `/utlidar/imu` | `sensor_msgs/msg/Imu` | if you like | 50 Hz |
| `/frontvideostream` | `unitree_go/msg/Go2FrontVideoData` | if you like | 15 Hz (assumed) |
| `/lowcmd` | `unitree_go/msg/LowCmd` | **publish** | one for every `/lowstate` |

`/lowstate` and `/lowcmd` are required, the rest is optional. A topic nobody listens to is not computed, so leaving out lidar and camera makes
testing faster. Use the default (reliable) quality of service. The rates count simulated time.

## /lowstate

| Field | Unit | Content |
|---|---|---|
| `tick` | ms | The robot's clock. **It goes back to 0 when a new round starts**: reset your memory then |
| `motor_state[0..11].q`, `.dq`, `.ddq` | rad, rad/s, rad/s² | Angle, speed and acceleration of each motor |
| `motor_state[0..11].tau_est` | Nm | Torque the motor gives |
| `motor_state[0..11].mode` | | Always 1 |
| `imu_state.quaternion` | w, x, y, z | Orientation of the body |
| `imu_state.rpy` | rad | The same as roll, pitch, yaw |
| `imu_state.gyroscope` | rad/s | Turning speed, body frame |
| `imu_state.accelerometer` | m/s² | Body frame; about 0, 0, 9.8 when standing |
| `foot_force[0..3]` | N | Push on each foot: front right, front left, rear right, rear left |

The heading in `quaternion` and `rpy` starts at a random value every round. It tells you how far you have turned,
not where the ring or the opponent is.

**Not simulated, always 0:** all other fields of `LowState`, `MotorState` and `IMUState` (such as battery, power,
temperatures, fans, `foot_force_est`, `q_raw`, `lost`, `wireless_remote`, `crc`), and motors 12 to 19, which a Go2 does not have.

## /utlidar/cloud

Raw points in the lidar's own frame (`utlidar_lidar`), up to 4,156 per message, 32 bytes each.

| Field | Type | Content |
|---|---|---|
| `x`, `y`, `z` | float32 | Metres, lidar frame. [Turn them into the body frame](robot/README.md#where-the-sensors-sit) |
| `time` | float32 | Seconds after `header.stamp` at which this point was measured |
| `intensity`, `ring` | float32, uint16 | Not simulated, always 0 |

`header.stamp` uses the same clock as `tick`. The robot moves while a cloud is being measured. Rays that hit nothing are left out.
Find a field by its name in `fields`, not by a fixed position: the order inside a point is our assumption.

## /utlidar/imu

`angular_velocity` (rad/s) and `linear_acceleration` (m/s²) of the IMU inside the lidar, in the lidar's frame.
`orientation` is not simulated (`orientation_covariance[0]` is -1, the ROS way to say so).

## /frontvideostream

`video720p`, `video360p` and `video180p` each hold one JPEG picture (1280 x 720, 640 x 360 and 320 x 180).
`time_frame` is the time in ms on the clock of `tick`. The robots appear in the colours chosen in the two `robot.yaml` files, so don't rely on
the opponent having a certain colour. Pictures show the ring, the walls and the opponent, without the audience and lettering of the match window.

```python
picture = cv2.imdecode(np.frombuffer(message.video360p, np.uint8), cv2.IMREAD_COLOR)   # blue, green, red
```

## /lowcmd

Fill `motor_cmd[0..11]`. Everything else in the message is ignored, including `crc`.

| Field | Unit | Meaning |
|---|---|---|
| `mode` | | **1 = motor on.** Anything else switches the motor off |
| `q` | rad | Wanted angle; `2.146e9` = none |
| `dq` | rad/s | Wanted speed; `16000` = none |
| `tau` | Nm | Extra torque |
| `kp` | Nm/rad | Stiffness, 0 to 1000 |
| `kd` | Nm s/rad | Damping, 0 to 50 |

The motor gives `tau + kp * (q - angle) + kd * (dq - speed)`, worked out again 250 times a second, and never more
than [its limits](robot/README.md#motors). The ranges for `kp` and `kd` are ours, because Unitree publishes none.
Larger values are cut.

| What happens | What the simulator does |
|---|---|
| No command within 100 ms | Counts a miss; the motors keep following your last command |
| A command contains NaN or infinity | The same |
| 50 misses in a row | Your program is out of the match |
| A command arrives late | It is used in the next step if that step has no newer one yet; otherwise it is dropped |
| No command yet in this round | The robot stands (kp 60, kd 5) |

## Three rules for your code

1. **Publish exactly one `/lowcmd` in the callback of `/lowstate`**, and nowhere else. The simulator waits for that
   answer. If your camera or lidar code decides something, store it and use it at the next `/lowstate`.
2. **Create the `/lowstate` subscription last.** When a cloud and a `/lowstate` wait at the same time, ROS 2 then
   handles the cloud first.

3. **In Python, put plain numbers into messages**: `motor.q = float(x)`. ROS 2 doesn't accept NumPy numbers such as `np.float32`;
   your program stops with "must be of type 'float'".

Take the time from `tick`, never from the computer's clock: the simulation usually runs faster than real time.
