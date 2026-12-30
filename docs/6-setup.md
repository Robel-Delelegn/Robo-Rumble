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

## The examples

| Example | What it shows |
|---|---|
| [starter](../examples/starter) | The smallest entry: subscribe, publish, stand. **Start here** |
| [model](../examples/model) | How to load a model file from your own folder and run it. The model only stands, it was never trained |
| [classic](../examples/classic) | A hand-written fighter without training: finds the walls and the opponent in the lidar points, walks there and pushes |
| [cpp](../examples/cpp) | The starter in C++. Build it first with `examples/cpp/build.sh` |

## Training your own model

This part is up to you. Any method is fine: reinforcement learning, imitation, human feedback, or none. The environments in [sumo/env.py](../sumo/env.py) use the same
physics and sensors as the match, without ROS, and are much faster. A test makes sure both give the same data, bit for bit.

- `SumoEnv` is a standard [Gymnasium](https://gymnasium.farama.org) environment with one robot. You choose the sensors; the action is the motor command `[12, 5]`.
  With the camera, it paints the robots in random colours, because entries choose their own.
- `VecSumo` runs many fights at once on all cores and can play your robot against itself.
- `truth` holds exact positions. Use it for rewards or a critic if you like. Your robot doesn't get it in a match.
- The sparring robots in `train/sparring` (shovel, anchor, bulldozer, flanker) are given exact positions too, so they only exist in training.

## Find mistakes

- Everything your program prints is in `log_A.txt` (robot 1) or `log_B.txt` (robot 2) in the match folder.
- `./play check my_robot` tests one entry alone: connection, speed and invalid commands.
- `./play fight a b --seed 3 --no-window` computes a match quickly. The same seed gives the same start.
- To use ROS tools during a match, open a terminal in this folder and run `source ros/env.sh`. Then set `ROS_DOMAIN_ID` to 20 (robot 1) or 21 (robot 2)
  and use for example `ros2 topic list --no-daemon`. The numbers are higher if something else is using these domains. Only listen: a second publisher
  for `/lowcmd` stops the match.
