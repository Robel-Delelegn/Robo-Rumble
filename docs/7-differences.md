# 7. Differences to a real Go2

The aim is that code for this competition looks like code for the real robot. **None of it has been tested on a real Go2.**

## Taken from Unitree

- Topic names: `/lowstate`, `/lowcmd` and `/utlidar/cloud` are used in Unitree's code and guides; `/utlidar/imu` and `/frontvideostream` appear in the
  topic list of a real robot in [Unitree's ROS 2 guide](https://github.com/unitreerobotics/unitree_ros2).
- The messages, the motor order, the motor torque and speed curve, the sensor positions, and the lidar's rate, range, view and accuracy.
- Noise of joint angles, joint speeds, gyroscope and tilt: the values Unitree uses for training.

Every source is listed in [robots/go2.json](../robots/go2.json).

## Different, and why it matters

| Here | Real robot |
|---|---|
| `/lowstate` 50 times a second | Much more often; Unitree's examples send commands every 2 ms |
| The simulation waits for your answer | Nothing waits; a late command is late |
| Camera pictures are single JPEGs | The topic carries an H.264 video stream, according to users. Unitree's own video client returns JPEGs |
| `crc` in `/lowcmd` is not checked | The robot checks it, and its own walking software must be switched off first |
| Foot force in newtons | Raw numbers without a published unit |
| No delay in any sensor | Some delay |
| Unknown fields stay 0 | Filled |

## Assumptions

- The pattern of the lidar's rays is worked out from its published speeds. The order of the fields inside a point is assumed.
- The camera's rate (15 a second), and that its 120 degrees are the width. The real lens also bends straight lines; ours does not.
- Noise of torque, acceleration, foot force and the lidar's IMU; the slow drift of the heading (up to 1 degree a minute).
- Friction, and that the ground and the robots don't bend.
- The accepted ranges of `kp` and `kd`. In 475,000 steps with extreme commands the physics never broke and no motor exceeded its limits.

## Left out on purpose

A real Go2 also offers values its own software works out, such as position (`/sportmodestate`, `/utlidar/robot_odom`) and height maps.
This competition gives raw sensor data only.
