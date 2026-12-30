# Robot sumo

Two identical simulated robot dogs (Unitree Go2) try to push each other out of a ring.
You write the brain. Everything runs on your own computer; nothing is uploaded.

The rules are in [RULES.md](RULES.md).

> Work in progress. The robot and the standard are drafts, and the submission site
> (`./play serve`) is not built yet.

## Setup

Linux with Python 3.12 (this is what it was tested on). Videos also need `ffmpeg`.

```bash
python3 -m venv .venv
```
```bash
env -u PYTHONPATH .venv/bin/pip install -r requirements.txt
```

## Play

```bash
./play match entries/shovel entries/flanker --view
```

| Command | What it does |
|---|---|
| `./play match A B` | One match, best of 3. Add `--view` to watch live, `--video` for an MP4, `--seed 7` for other starts |
| `./play tournament entries/*` | Everyone plays everyone, twice per pair (`--matches 4` for more) |
| `./play view FILE.sumo` | Watch a recorded match in a window |
| `./play video FILE.sumo` | Turn a recorded match into an MP4 |
| `./play verify FILE.sumo` | Re-simulate a match and check that the result is right |
| `./play check A` | Test that your entry loads and can play |

Matches are saved in `matches/`, each in its own folder: `match.sumo` (the replay),
`log_A.txt` and `log_B.txt` (whatever each controller printed, and its errors).

## Make your own entry

1. Copy a sample: `cp -r entries/bulldozer entries/mybot`
2. Put your name in `entries/mybot/manifest.json`.
3. Change `entries/mybot/controller.py`.
4. Run `./play check entries/mybot`, then play against the samples.

An entry is a folder (or a ZIP of it) with `manifest.json`, `controller.py` and any files your
controller needs, such as a trained model:

```python
import sumokit                      # helpers: walking, turning, getting up

class Controller:
    def reset(self, info):          # start of each round; info = {"round": 1, "score": [mine, theirs]}
        self.gait = sumokit.Trot()

    def act(self, obs):             # 50 times per simulated second
        x, y = sumokit.opponent_in_ring(obs)
        return self.gait.step(obs, vx=0.8, turn=sumokit.face(obs, x, y))
```

`act` returns 12 joint angles. `obs` is a dictionary; every item is listed at the top of
[sumo/kit.py](sumo/kit.py), which is also `sumokit`. Open extra files relative to
`os.path.dirname(__file__)`. Controllers can use the packages in `requirements.txt`; anything else
(such as PyTorch) must be installed in `.venv` on the computer that runs the match.

The samples, roughly from easy to hard:

| Entry | Style |
|---|---|
| `flanker` | Circles round to push from the side. Loses to most, but troubles Shovel |
| `bulldozer` | Walks straight at you |
| `anchor` | Holds the centre, low and wide |
| `shovel` | Crouches very low and gets under you |

Getting low matters most: a robot that gets under the other one lifts weight off its feet.

### Reinforcement learning

`sumo.env.SumoEnv` is a [Gymnasium](https://gymnasium.farama.org) environment:

```python
from sumo.env import SumoEnv
env = SumoEnv(opponent="entries/bulldozer")
```

It has a simple example reward that you should expect to change. No trained controller is included.

## Play a friend

Your friend zips their entry and sends it to you:

```bash
python3 -m zipfile -c mybot.zip entries/mybot/
```

Run it like a folder: `./play match entries/yours mybot.zip --view`. To agree on what was played,
compare the entry's SHA-256 that `./play check mybot.zip` prints.

> **Only run entries from people you trust.** Each controller runs in its own process and is
> given only its own observations, but that is not a security sandbox. A malicious entry could still
> read or delete your files or use the network. Before strangers can enter, this needs container isolation.

## What `verify` proves

A replay stores the start seeds, every action, the entries' SHA-256, and hashes of the environment
and of each round's final state. `verify` runs the physics again from those actions and compares.

- It shows that the recorded actions lead to the recorded result. It does **not** show that the
  recorded actions came from that entry, and a forfeit (crash or timeout) cannot be confirmed.
- Exact matches are expected with the same software on the same kind of computer. Another processor
  or operating system may differ in the last digits; `verify` then notes the different environment.
- Playing the same match twice can differ if a controller uses randomness or misses its time limit.

## Files

`sumo/sim.py` physics and rules · `sumo/match.py` matches and verify · `sumo/entry.py` loading entries ·
`sumo/worker.py` the controller's process · `sumo/show.py` video and live view · `sumo/env.py` training ·
`tests/` run with `env -u PYTHONPATH .venv/bin/python -m pytest`

The robot model is from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
(see `assets/SOURCE.txt` and `assets/unitree_go2/LICENSE`).
