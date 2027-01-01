# Robo-Rumble

Robot competitions in simulation. Everyone gets the same robot, the same arena and the same sensors. What differs is the
program that controls the robot, and you write that program as an ordinary **ROS 2** node: a trained model, classical control or a mix.

## Challenges

| Challenge | Game | Robot | Status |
|---|---|---|---|
| [01 Robot sumo](challenges/01-robot-sumo/README.md) | Push the other robot off the ring | Unitree Go2 | **Open**, version 1 |

Start with the challenge's own page. It says how to download only that challenge, what your program receives and sends, and how to win.

## For every challenge

| Page | What it answers |
|---|---|
| [How to enter](docs/how-to-enter.md) | From download to match day |
| [Install and test](docs/setup.md) | From a clean Ubuntu 24.04 to a tested robot |
| [What to submit](docs/submit.md) | The folder, `robot.yaml`, allowed packages, packing and checking |
| [Match day](docs/match-day.md) | How to run a match, watch it again and make a video |
| [Fair play](docs/fair-play.md) | What is not allowed |
| [Versions](docs/versions.md) | What is fixed, and how changes are made |
| [Winners](docs/winners.md) | How winning entries are published |

## What is in this repository

```
docs/                      rules that hold for every challenge
engine/                    runs matches: starts the programs, ROS 2, window, recordings
challenges/
  01-robot-sumo/
    README.md              the game, and how to get only this challenge
    rules.md               arena, rounds, how to win
    interface.md           the robot's topics, in and out
    robot/                 the robot: model, motors, sensor positions
    environment/           the simulation, also for training
    examples/              small entries to start from
    standard/              all exact numbers, written by the code
    winners/               the best entries
  template/                outline for the next challenge
```

**Only run entries from people you trust.** An entry is a normal program with the rights of whoever runs the match. Nothing isolates it.

## Build on it

Robo-Rumble is open source. [CONTRIBUTING.md](CONTRIBUTING.md) explains the code, the tests and how to add a challenge.

Our own code and pages are under the [MIT license](LICENSE). The robot model, Unitree's messages, three.js and the font keep their own licenses, listed in [THIRD_PARTY.md](THIRD_PARTY.md).
