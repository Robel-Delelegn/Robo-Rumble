# Contributing

Everyone may use, change and build on Robo-Rumble. Contributions come in under the same [MIT license](LICENSE).
Only add work from others if its license allows it, and list it in [THIRD_PARTY.md](THIRD_PARTY.md).

## How the code is organized

| Where | What |
|---|---|
| `play` | The command line; `./play --help` lists the commands |
| `engine/` | `match.py` starts the programs and runs the rounds, `ros.py` is the robot's topics, `entry.py` reads and packs entries, `window.py` and `web/` show the match, `recording.py` and `sound.py` prepare what is shown, `standard.py` writes down all exact numbers |
| `challenges/01-robot-sumo/environment/sumo/` | `sim.py` is the physics and the referee, `robot.py` the motors, `sensors.py` the sensors, `env.py` the training environments |
| `tests/` | The tests |

## Set up and test

Install what [Install and test](docs/setup.md) lists. Get everything with a normal `git clone`, because the download of a single challenge leaves the tests out. Then:

```bash
./setup.sh
```
```bash
./play test
```

The tests take about a minute. `./play test -k docs` runs only those with "docs" in their name.

## Make a change

1. Fork the repository and make a branch.
2. Keep it small, and add a test if something can break.
3. Changes to the physics, sensors, topics, rules or entry format change the **standard**, and need a [new version](docs/versions.md). Discuss them in an issue first. Then add a line to the challenge's
   [change log](challenges/01-robot-sumo/CHANGELOG.md), and run `./play standard declare`. Otherwise matches refuse to start. This also holds for any other edit to the files that `engine/standard.py` lists.
4. Run the tests and open a pull request.

Never commit entries, trained models or recordings. Git ignores the usual files. [Winners](docs/winners.md) are the exception.

## Add a challenge

Start from the [template](challenges/template/README.md). It also lists which parts of `engine/` are still made for robot sumo. Open an issue first, so that the game and its rules can be discussed.

## Report a problem

Open an issue with what you ran, what you expected and what happened. Add the output, and `log_A.txt` or `log_B.txt` from the match folder if a program failed.
Remove anything you don't want to be public, such as your model or your control code.
