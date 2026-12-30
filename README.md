# Robo-Rumble

> **Draft, not locked: don't train for the competition yet.** Try everything out, but anything may still
> change until version 1 is announced here. The current draft is called `rc2`.

Robot sumo in simulation. Two Unitree Go2 robots stand on a round ring, and each tries to push the other
one off. The robots are the same. What differs is the program that controls them, and you write that program.

Your program is an ordinary **ROS 2** node. It subscribes to the topics a real Go2 has (motors, IMU, foot
force, lidar, camera) and publishes motor commands. How it decides is up to you: a trained model, classical
control or a mix. It only gets what the robot's own sensors measure, never the opponent's position.

## From download to match day

You need Ubuntu 24.04 with ROS 2 Jazzy ([how to install it](docs/6-setup.md)).

1. **Get it ready, once:**
   ```bash
   git clone https://github.com/Robel-Delelegn/Robo-Rumble.git && cd Robo-Rumble && ./setup.sh
   ```
2. **Copy the starter** and write your control into `my_robot/main.py`. Put your names into `my_robot/robot.yaml`:
   ```bash
   cp -r examples/starter my_robot
   ```
3. **Try it** against an example:
   ```bash
   ./play fight my_robot examples/classic
   ```
4. **Pack it.** This checks your entry and writes the ZIP:
   ```bash
   ./play pack my_robot
   ```
5. **Send the ZIP** to the person who runs the match. In WhatsApp, send it **as a document**.

On match day, that person runs `./play fight player_a.zip player_b.zip`. The first ZIP drives robot 1, the second robot 2. The window shows
who is connected to which robot, and then Start.

## What your program does

```
/lowstate, lidar, camera  ->  your program  ->  /lowcmd
```

It subscribes to the sensors it wants and publishes one motor command for every `/lowstate`. That is all.
[The starter](examples/starter/main.py) does it in about 30 lines. You never choose a robot, a side or a ROS domain: the same program works on both sides.

## The guide

| Page | What it answers |
|---|---|
| [1. The robot](docs/1-robot.md) | Motors, their order and limits, where the sensors sit |
| [2. Topics](docs/2-topics.md) | Every input and output: message, fields, units, rate, what is not simulated |
| [3. Arena and rules](docs/3-rules.md) | The ring, the rounds, how a match is won, what is not allowed |
| [4. How a match is computed](docs/4-match.md) | Steps, time limits, seeds, recordings, checking a result again |
| [5. What to submit](docs/5-entry.md) | The folder, `robot.yaml`, allowed packages, packing and checking |
| [6. Install, train, test](docs/6-setup.md) | From a clean Ubuntu to a tested robot; the examples explained; training your own model |
| [7. Differences to a real Go2](docs/7-differences.md) | What is simplified or assumed, and what is untested |
| [Change log](CHANGELOG.md) | What changed between versions |

All exact numbers are in [the standard, rc2](standard/rc2.md). It is written by the code itself.

**Only run entries from people you trust.** An entry is a normal program with the rights of whoever runs the
match. Nothing isolates it.
