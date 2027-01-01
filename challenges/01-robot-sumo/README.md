# Challenge 01: Robot sumo

> **Draft, not locked: don't train for the competition yet.** Try everything out, but anything may still
> change until version 1 is announced here. The current draft is called `rc2`.

Robot sumo in simulation. Two Unitree Go2 robots stand on a round ring, and each tries to push the other
one off. The robots are the same. What differs is the program that controls them, and you write that program.

Your program is an ordinary **ROS 2** node. It subscribes to the topics a real Go2 has (motors, IMU, foot
force, lidar, camera) and publishes motor commands. How it decides is up to you: a trained model, classical
control or a mix. It only gets what the robot's own sensors measure, never the opponent's position.

## Get only this challenge

You need Ubuntu 24.04 with ROS 2 Jazzy ([how to install it](../../docs/setup.md)). This downloads robot sumo and the shared parts it needs, without other challenges:

```bash
git clone --filter=blob:none --sparse https://github.com/Robel-Delelegn/Robo-Rumble.git
```
```bash
cd Robo-Rumble
```
```bash
git sparse-checkout set docs engine challenges/01-robot-sumo
```
```bash
./setup.sh
```

To get everything, use a normal `git clone` and then `./setup.sh`.

## First steps

```bash
cp -r challenges/01-robot-sumo/examples/starter my_robot
```
```bash
./play fight my_robot challenges/01-robot-sumo/examples/classic
```
```bash
./play pack my_robot
```

Write your control into `my_robot/main.py` and your names into `my_robot/robot.yaml`. Then send the ZIP that the last command writes: [How to enter](../../docs/how-to-enter.md)

## What your program does

```
/lowstate, lidar, camera  ->  your program  ->  /lowcmd
```

It subscribes to the sensors it wants and publishes one motor command for every `/lowstate`. That is all.
[The starter](examples/starter/main.py) does it in about 30 lines. You never choose a robot, a side or a ROS domain: the same program works on both sides.

## The pages of this challenge

| Page | What it answers |
|---|---|
| [Rules](rules.md) | The ring, the rounds, how a match is won |
| [Interface](interface.md) | Every input and output: topics, messages, fields, units, rates |
| [The robot](robot/README.md) | Motors, their order and limits, where the sensors sit |
| [How a match is computed](match.md) | Steps, time limits, seeds, recordings, checking a result again |
| [Differences to a real Go2](differences.md) | What is simplified or assumed, and what is untested |
| [The standard, rc2](standard/rc2.md) | All exact numbers, written by the code itself |
| [Winners](winners/README.md) | The best entries so far |
| [Change log](CHANGELOG.md) | What changed between versions |

## The examples

| Example | What it shows |
|---|---|
| [starter](examples/starter) | The smallest entry: subscribe, publish, stand. **Start here** |
| [model](examples/model) | How to load a model file from your own folder and run it. The model only stands, it was never trained |
| [classic](examples/classic) | A hand-written fighter without training: finds the walls and the opponent in the lidar points, walks there and pushes |
| [cpp](examples/cpp) | The starter in C++. Build it first with `challenges/01-robot-sumo/examples/cpp/build.sh` |

## Training your own model

This part is up to you. Any method is fine: reinforcement learning, imitation, human feedback, or none. The environments in [environment/sumo/env.py](environment/sumo/env.py) use the same
physics and sensors as the match, without ROS, and are much faster. A test makes sure both give the same data, bit for bit.

- `SumoEnv` is a standard [Gymnasium](https://gymnasium.farama.org) environment with one robot. You choose the sensors; the action is the motor command `[12, 5]`.
  With the camera, it paints the robots in random colours, because entries choose their own.
- `VecSumo` runs many fights at once on all cores and can play your robot against itself.
- `truth` holds exact positions. Use it for rewards or a critic if you like. Your robot doesn't get it in a match.
- The sparring robots in `environment/sparring` (shovel, anchor, bulldozer, flanker) are given exact positions too, so they only exist in training.
- In your own script: `import sys; sys.path.insert(0, "challenges/01-robot-sumo/environment")`, then `from sumo.env import SumoEnv, VecSumo`.

