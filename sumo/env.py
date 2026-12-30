"""A Gymnasium environment for training a controller with reinforcement learning.

Action: 12 numbers in [-1, 1], added (times `scale`) to the standing pose.
Observation: the flat vector described by sumokit.OBS_LAYOUT.
You fight an opponent that runs in this process, so only train against code you trust.
"""
import importlib.util
import math
import sys
from pathlib import Path

import gymnasium
import numpy as np

from . import kit, sim


def load_controller(folder):
    """Create the Controller of an entry folder in this process."""
    sys.modules.setdefault("sumokit", kit)
    path = Path(folder) / "controller.py"
    spec = importlib.util.spec_from_file_location(f"sumo_opponent_{path.parent.name}", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.Controller()


class SumoEnv(gymnasium.Env):
    metadata = {"render_modes": []}

    def __init__(self, opponent=None, scale=0.6):
        """opponent: an entry folder, an object with reset/act, or None for one that stands still."""
        self.observation_space = gymnasium.spaces.Box(-np.inf, np.inf, (kit.OBS_SIZE,), np.float32)
        self.action_space = gymnasium.spaces.Box(-1.0, 1.0, (12,), np.float32)
        self.arena, self.scale = sim.Arena(), scale
        self.opponent = load_controller(opponent) if isinstance(opponent, (str, Path)) else opponent

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.arena.reset(int(self.np_random.integers(2**31)))
        self.side = int(self.np_random.integers(2))
        if self.opponent:
            self.opponent.reset(dict(round=1, score=[0, 0]))
        return self._obs(), {}

    def _obs(self):
        return self.arena.observe(self.side).astype(np.float32)

    def _radii(self):
        d, q = self.arena.data, self.arena.q
        return [math.hypot(*d.qpos[q[s]:q[s] + 2]) for s in (self.side, 1 - self.side)]

    def step(self, action):
        targets = [kit.STAND, kit.STAND]
        mine = sim.clean_action(kit.STAND + self.scale * np.clip(action, -1, 1))
        if mine is None:
            raise ValueError("action must be 12 finite numbers")
        targets[self.side] = mine
        if self.opponent:
            theirs = sim.clean_action(self.opponent.act(kit.unpack(self.arena.observe(1 - self.side))))
            targets[1 - self.side] = kit.STAND if theirs is None else theirs
        me, them = self._radii()
        result = self.arena.step(targets)
        me2, them2 = self._radii()
        # Example reward: drive the opponent outwards, stay inside, stay upright, win.
        reward = 2.0 * (them2 - them) - 1.0 * (me2 - me) + 0.01 * (self.arena.up(self.side) - 1)
        info = {}
        if result:
            losers, info["reason"] = result
            info["won"] = losers == [1 - self.side]
            reward += 10.0 if info["won"] else 0.0 if len(losers) == 2 else -10.0
        return self._obs(), float(reward), result is not None, False, info
