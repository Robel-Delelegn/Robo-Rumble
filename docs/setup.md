# Install and test

## Install

You need a 64-bit PC with **Ubuntu 24.04**.

1. Install ROS 2 Jazzy as described at <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>, up to the point where its package source is set up. Then:

   ```bash
   sudo apt install git build-essential python3-venv ros-jazzy-ros-base ros-jazzy-rmw-cyclonedds-cpp python3-colcon-common-extensions ffmpeg
   ```

2. For the match window, install Google Chrome or Chromium. Without it the match opens in your normal browser, and videos can't be made.

3. Get the platform and prepare it. (To download only one challenge, see that challenge's page.) This changes nothing outside the folder:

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
   ./play fight challenges/01-robot-sumo/examples/classic challenges/01-robot-sumo/examples/classic
   ```

After updating with `git pull`, run `./setup.sh` again.

You don't have to set up ROS 2 in your terminal: `./play` does that, and ignores other ROS settings you may have.
Match traffic stays on the computer, so other ROS 2 machines in the same network don't interfere.

## Find mistakes

- Everything your program prints is in `log_A.txt` (robot 1) or `log_B.txt` (robot 2) in the match folder.
- `./play check my_robot` tests one entry alone: connection, speed and invalid commands.
- `./play fight a b --seed 3 --no-window` computes a match quickly. The same seed gives the same start.
- To use ROS tools during a match, open a terminal in this folder and run `source engine/ros2/env.sh`. Then set `ROS_DOMAIN_ID` to 20 (robot 1) or 21 (robot 2)
  and use for example `ros2 topic list --no-daemon`. The numbers are higher if something else is using these domains. Only listen: a second publisher
  for `/lowcmd` stops the match.
