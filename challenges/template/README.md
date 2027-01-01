# Template for a new challenge

An outline, not working code. Copy this folder to `challenges/<number>-<name>/` and replace each part. [Robot sumo](../01-robot-sumo/README.md) shows a finished one.

| Part | What belongs in it |
|---|---|
| `README.md` | The game in two sentences, status, how to download only this challenge, first steps |
| `rules.md` | Arena, start, how long it lasts, how to win, ties, what happens when a program fails |
| `interface.md` | Every topic: name, message, fields, units, rate, what is not simulated. The command the robot accepts |
| `robot/` | The robot of this challenge: model, motor limits, sensor positions, sources and licenses |
| `environment/` | The simulation and the referee, usable for training without ROS |
| `examples/` | At least a starter of a few dozen lines |
| `standard/` | All exact numbers, as a version that never changes after it is published |
| `winners/` | A README with an empty table |

General rules are in [docs](../../docs) and need no copy.

**The engine still has to be extended for a second game.** These parts of `engine/` are made for two robots on a sumo ring today:
`play` (which challenge is loaded), `match.py` (rounds, sides, score), `ros.py` (the Go2's topics), `ros2/src/unitree_go` (its messages),
`standard.py`, `recording.py`, `sound.py` and `web/` (the ring, the robots, the score).
Entries, packing, starting programs, ROS domains, time limits and the connection check don't depend on the game.
