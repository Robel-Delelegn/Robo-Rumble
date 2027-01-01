# Change log

## v1 (1 January 2027)

- The first fixed version. Physics, topics, rules, limits and `robot.yaml` are the same as in rc2, so entries marked `standard: rc2` still fit.

## rc2

- An entry is now a folder or ZIP with `robot.yaml`, your own ROS 2 program and its files. Classical control is allowed.
- The inputs are the raw sensors of a Go2 on its real topic names, including lidar and camera. Nothing is calculated for you.
- The output is the robot's real motor command (`q`, `dq`, `tau`, `kp`, `kd`) in Unitree's motor order.
- Rounds last up to 2 minutes, the ring no longer shrinks, and the robot nearer the centre wins when time runs out.
- The arena has four walls.
- The repository is arranged by challenge. Entries, topics, physics and rules did not change.
- Before Start, the match checks that every program is connected to its own robot and to no other.

## rc1

- An entry was a single model file with exact positions as input. These files no longer work.
