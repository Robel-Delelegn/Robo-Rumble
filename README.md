# Robo-Rumble

> **Draft, not locked: don't train for the competition yet.** Try everything out, but anything may still
> change until version 1 is announced here. The current draft is called `rc2`.

Robot sumo in simulation. Two Unitree Go2 robots stand on a round ring, and each tries to push the other
one off. The robots are the same. What differs is the program that controls them, and you write that program.

Your program is an ordinary **ROS 2** node. It subscribes to the topics a real Go2 has (motors, IMU, foot
force, lidar, camera) and publishes motor commands. How it decides is up to you: a trained model, classical
control or a mix. It only gets what the robot's own sensors measure, never the opponent's position.

## From download to match day

1. **Install** (Ubuntu 24.04 with ROS 2 Jazzy): `git clone https://github.com/Robel-Delelegn/Robo-Rumble.git`,
   then `cd Robo-Rumble` and `./setup.sh`. Details: [Install, train, test](docs/6-setup.md)
2. **Look at a match**: `./play fight examples/classic examples/classic`
3. **Copy an example** and change it: `cp -r examples/classic my_robot`, then edit `my_robot/robot.yaml`
4. **Test it**: `./play check my_robot` and `./play fight my_robot examples/classic`
5. **Pack it**: `./play pack my_robot` checks it once more and writes a ZIP
6. **Send the ZIP** to the person who runs the match. In WhatsApp, send it **as a document**
7. **Match day**: `./play fight player_a.zip player_b.zip` opens the match window. Press Start

## The guide

| Page | What it answers |
|---|---|
| [1. The robot](docs/1-robot.md) | Motors, their order and limits, where the sensors sit |
| [2. Topics](docs/2-topics.md) | Every input and output: message, fields, units, rate, what is not simulated |
| [3. Arena and rules](docs/3-rules.md) | The ring, the rounds, how a match is won, what is not allowed |
| [4. How a match is computed](docs/4-match.md) | Steps, time limits, seeds, recordings, checking a result again |
| [5. What to submit](docs/5-entry.md) | The folder, `robot.yaml`, allowed packages, packing and checking |
| [6. Install, train, test](docs/6-setup.md) | From a clean Ubuntu to your own trained robot; the two examples explained |
| [7. Differences to a real Go2](docs/7-differences.md) | What is simplified or assumed, and what is untested |
| [Change log](CHANGELOG.md) | What changed between versions |

All exact numbers are in [the standard, rc2](standard/rc2.md). It is written by the code itself.

**Only run entries from people you trust.** An entry is a normal program with the rights of whoever runs the
match. Nothing isolates it.
