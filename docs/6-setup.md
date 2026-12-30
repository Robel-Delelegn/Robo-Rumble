# 6. Install, train, test

## Install

You need a 64-bit PC with **Ubuntu 24.04**.

1. Install ROS 2 Jazzy as described at <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>, up to the point where its package source is set up. Then:

   ```bash
   sudo apt install git build-essential python3-venv ros-jazzy-ros-base ros-jazzy-rmw-cyclonedds-cpp python3-colcon-common-extensions ffmpeg
   ```

2. For the match window, install Google Chrome or Chromium. Without it the match opens in your normal browser, and videos can't be made.

3. Get the platform and prepare it. This changes nothing outside the folder:

   ```bash
   git clone https://github.com/Robel-Delelegn/Robo-Rumble.git
   ```
   ```bash
   cd Robo-Rumble
   ```
   ```bash
   ./setup.sh
   ```

4. Try it:

   ```bash
   ./play fight examples/classic examples/classic
   ```

You don't have to set up ROS 2 in your terminal: `./play` does that, and ignores other ROS settings you may have.
Match traffic stays on the computer, so other ROS 2 machines in the same network don't interfere.

## Example 1: classic (no training)

[examples/classic](../examples/classic) is hand-written. `main.py` is the ROS 2 node, `fighter.py` the control. It turns the lidar points into the
body's frame, finds its own place from the four walls, and takes points that stand on the ring for the opponent. Then it walks there and pushes outwards.
In our tests it knew its distance from the centre to about 2 cm.

## Example 2: learned (a trained model)

[examples/learned](../examples/learned) loads `model.onnx` from its folder. `observe.py` turns sensor readings into the numbers for the network,
and training uses the same file. The repository contains no trained model, so train one first:

```bash
.venv/bin/pip install torch
```
```bash
.venv/bin/python train/ppo.py --minutes 30 --name first
```

This writes `runs/first/entry`, a complete entry with your model in it:

```bash
./play check runs/first/entry
```

**Not finished:** how strong a robot this makes, and after how long, is still being measured.

## Example 3: cpp (a C++ node)

[examples/cpp](../examples/cpp) is the smallest useful C++ entry. It only keeps the robot standing, and shows how to build one:

```bash
examples/cpp/build.sh
```
```bash
./play check examples/cpp
```

## Your own training

Any method is fine: reinforcement learning, imitation, human feedback, or none. The environments in [sumo/env.py](../sumo/env.py) use the same
physics and sensors as the match, without ROS, and are much faster. A test makes sure both give the same data, bit for bit.

- `SumoEnv` paints the robots in random colours when you use the camera, because entries choose their own.
- `SumoEnv` is a standard [Gymnasium](https://gymnasium.farama.org) environment with one robot. You choose the sensors; the action is the motor command `[12, 5]`.
- `VecSumo` runs many fights at once on all cores and can play your robot against itself.
- `truth` holds exact positions. Use it for rewards or a critic if you like. Your robot doesn't get it in a match.
- The sparring robots in `train/sparring` (shovel, anchor, bulldozer, flanker) are given exact positions too, so they only exist in training.

## Find mistakes

- Everything your program prints is in `log_A.txt` or `log_B.txt` in the match folder.
- `./play match a b --seed 3` computes a match without a window. The same seed gives the same start.
- `./play match a b` can run several at a time; `./play tournament a b c` plays everyone against everyone.
- To use ROS tools beside a running match, open a terminal in this folder, run `source ros/env.sh`, set `ROS_DOMAIN_ID` to 20 (first robot) or 21 (second robot),
  then for example `ros2 topic list`. The numbers are higher if other matches are running. Listening may change the timing, so don't do it in an official match.
- `./play test` runs the platform's own tests.
