# Third-party parts

Robo-Rumble's own code and pages are under the [MIT license](LICENSE). The parts below come from others and keep their own licenses.

## Included in this repository

| Part | Where | From | License |
|---|---|---|---|
| Unitree Go2 model | [robot/unitree_go2](challenges/01-robot-sumo/robot/unitree_go2) | Unitree Robotics, prepared for MuJoCo by [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) ([exact version](challenges/01-robot-sumo/robot/SOURCE.txt)) | [BSD 3-Clause](challenges/01-robot-sumo/robot/unitree_go2/LICENSE) |
| ROS 2 messages `unitree_go` | [engine/ros2/src/unitree_go](engine/ros2/src/unitree_go) | [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2); messages unchanged, build file shortened | [BSD 3-Clause](engine/ros2/src/unitree_go/LICENSE) |
| three.js r188, with OrbitControls and RoomEnvironment | [engine/web/vendor](engine/web/vendor) | [three.js](https://github.com/mrdoob/three.js) | [MIT](engine/web/vendor/LICENSE-three.txt) |
| Font Barlow Condensed | [engine/web/vendor](engine/web/vendor) | [The Barlow Project](https://github.com/jpt/barlow) | [SIL Open Font License 1.1](engine/web/vendor/LICENSE-barlow-condensed.txt) |

The sounds are computed by [engine/sound.py](engine/sound.py), without recordings. `examples/model/model.onnx` is made by the script next to it.

## Installed separately, not included

| Software | License |
|---|---|
| MuJoCo, ONNX, OpenCV | Apache 2.0 |
| NumPy | BSD 3-Clause, with parts under 0BSD, MIT and CC0 1.0 |
| ONNX Runtime, PyYAML, Gymnasium, pytest, pytest-xdist | MIT |
| ROS 2 Jazzy, Cyclone DDS, Chrome or Chromium, FFmpeg | see each project |

Robo-Rumble is not connected to or endorsed by Unitree Robotics. Unitree and Go2 are their names.
