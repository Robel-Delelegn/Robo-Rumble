"""Training environments. They use the official Arena from sim.py itself, not a copy, so
training and matches share the same physics, observation, starts and rules.

  SumoEnv   one robot, standard Gymnasium interface, for any RL library
  VecSumo   many fights at once on all processor cores, both robots controllable (self-play)

Actions here are target joint angles in rad, exactly what a submitted model must output.
Opponents run in this process, so only train against code you trust. Works without the sandbox.
"""
import importlib.util
import math
import multiprocessing as mp
import sys
from pathlib import Path

import gymnasium
import numpy as np

from . import kit, sim
from .robot import ROBOT, ROOT, STAND
JOINT_HIGH, JOINT_LOW, OBS_SIZE = STAND, STAND, 1


class Statue:
    """Stands still."""

    def reset(self, info):
        pass

    def act(self, obs):
        return STAND


def opponent(name):
    """A sparring robot by name ("shovel"), "statue", an entry folder, or an object with reset/act."""
    if not isinstance(name, (str, Path)):
        return name
    if name == "statue":
        return Statue()
    folder = ROOT / "entries" / name if (ROOT / "entries" / name).is_dir() else Path(name)
    sys.modules.setdefault("sumokit", kit)
    spec = importlib.util.spec_from_file_location(f"sparring_{folder.name}", folder / "controller.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.Controller()


def radii(arena):
    d, q = arena.data, arena.q
    return [math.hypot(d.qpos[q[s]], d.qpos[q[s] + 1]) for s in (0, 1)]


def example_reward(arena, before, targets, previous):
    """Rewards for sides 0 and 1. Only an example: a better reward is part of the competition."""
    now = state(arena)
    out = np.zeros(2)
    for s in (0, 1):
        o = 1 - s
        r = 0.0
        r += 3.0 * (now["radius"][o] - before["radius"][o])                 # drive the opponent outwards
        r -= 1.0 * (now["radius"][s] - before["radius"][s])                 # stay near the centre
        if now["apart"] > 0.6:
            r += 1.5 * (before["apart"] - now["apart"])                     # get to the opponent
        r += 0.02 * now["facing"][s]                                        # look at it
        r += 0.02 * min(now["up"][s] - 1, 0)                                # stay upright
        r -= 0.0004 * float(np.square(targets[s] - previous[s]).sum())      # move smoothly
        out[s] = r
    if arena.result:
        losers = arena.result[0]
        for s in losers:
            out[s] -= 10
        if len(losers) == 1:
            out[1 - losers[0]] += 10
    return out, now


def state(arena):
    d = arena.data
    p = [d.qpos[q:q + 7] for q in arena.q]
    dx, dy = p[1][0] - p[0][0], p[1][1] - p[0][1]
    apart = math.hypot(dx, dy)
    facing = []
    for s, sign in ((0, 1), (1, -1)):
        yaw = sim._heading(p[s][3:7])
        facing.append(sign * (math.cos(yaw) * dx + math.sin(yaw) * dy) / max(apart, 1e-6))
    return dict(radius=radii(arena), apart=apart, facing=facing, up=[arena.up(0), arena.up(1)])


class SumoEnv(gymnasium.Env):
    """You are one robot, on a random side, from a random official starting position."""
    metadata = {"render_modes": []}

    def __init__(self, opponent_name="statue"):
        self.observation_space = gymnasium.spaces.Box(-np.inf, np.inf, (OBS_SIZE,), np.float32)
        self.action_space = gymnasium.spaces.Box(JOINT_LOW.astype(np.float32), JOINT_HIGH.astype(np.float32))
        self.arena, self.opponent = sim.Arena(), opponent(opponent_name)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.arena.reset(int(self.np_random.integers(2**31)), int(self.np_random.integers(len(sim.STARTS))))
        self.side = int(self.np_random.integers(2))
        self.opponent.reset(dict(round=1, score=[0, 0]))
        self.before = state(self.arena)
        return self.arena.observe(self.side).astype(np.float32), {}

    def step(self, action):
        a, me = self.arena, self.side
        targets = [None, None]
        targets[me] = sim.clean_action(action)
        if targets[me] is None:
            raise ValueError("action must be one finite number per motor")
        theirs = sim.clean_action(self.opponent.act(kit.unpack(a.observe(1 - me))))
        targets[1 - me] = a.last[1 - me].copy() if theirs is None else theirs
        previous = [x.copy() for x in a.last]
        a.step(targets)
        reward, self.before = example_reward(a, self.before, targets, previous)
        info = {}
        if a.result:
            info = dict(reason=a.result[1], won=a.result[0] == [1 - me])
        return a.observe(me).astype(np.float32), float(reward[me]), a.result is not None, False, info


def _worker(pipe, shapes, names, first, count, seed, opponents, reward):
    """Runs `count` fights; exchanges data through shared memory."""
    from multiprocessing import shared_memory
    blocks = [shared_memory.SharedMemory(name=n) for n in names]
    obs, act, rew, done, won, kind = [np.ndarray(s, t, b.buf)[first:first + count] for b, (s, t) in zip(blocks, shapes)]
    rng = np.random.default_rng([seed, first])
    arenas = [sim.Arena() for _ in range(count)]
    before, bots = [None] * count, [None] * count
    ready = {i: opponent(n) for i, n in enumerate(opponents) if n != "self"}
    weights = np.array(list(opponents.values()), float)
    # controllers keep a memory, so every fight needs its own
    pool = [{i: (opponent(n) if n != "self" else None) for i, n in enumerate(opponents)} for _ in range(count)]
    del ready

    def begin(e):
        i = int(rng.choice(len(weights), p=weights / weights.sum()))
        kind[e], bots[e] = i, pool[e][i]
        arenas[e].reset(int(rng.integers(2**31)), int(rng.integers(len(sim.STARTS))))
        if bots[e]:
            bots[e].reset(dict(round=1, score=[0, 0]))
        before[e] = state(arenas[e])

    def look(e):
        # Slot 0 is always the learner; it plays either side, picked per fight.
        for k in (0, 1):
            obs[e, k] = arenas[e].observe(k ^ flip[e])
    flip = [0] * count
    for e in range(count):
        flip[e] = int(rng.integers(2))
        begin(e)
        look(e)
    pipe.send(True)
    while pipe.recv():
        for e, a in enumerate(arenas):
            f, targets = flip[e], [None, None]
            for k in (0, 1):
                s = k ^ f
                raw = act[e, k]
                if k == 1 and bots[e]:
                    raw = bots[e].act(kit.unpack(a.observe(s)))
                t = sim.clean_action(raw)
                targets[s] = a.last[s].copy() if t is None else t
            previous = [x.copy() for x in a.last]
            a.step(targets)
            r, before[e] = reward(a, before[e], targets, previous)
            rew[e] = r[f], r[1 - f]
            done[e] = a.result is not None
            won[e] = 0
            if a.result:
                losers = a.result[0]
                won[e] = 0 if len(losers) == 2 else 1 if losers[0] == 1 - f else -1
                flip[e] = int(rng.integers(2))
                begin(e)
            look(e)
        pipe.send(True)
    for b in blocks:
        b.close()


class VecSumo:
    """Many fights at once.

    obs[e, 0] is the learner and obs[e, 1] its opponent. Give actions for both, shape
    (fights, 2, motors); in fights against a built-in opponent, actions[e, 1] is ignored.
    opponents: name -> share of the fights; "self" means you control the opponent too.
    step() returns obs, rewards (fights, 2), done (fights,), won (fights,): 1, 0 or -1 for the
    learner when done. Finished fights restart by themselves; obs then belongs to the new one.
    """

    def __init__(self, fights=512, workers=8, opponents=None, seed=0, reward=example_reward):
        from multiprocessing import shared_memory
        self.opponents = opponents or {"statue": 1.0}
        self.names, self.fights = list(self.opponents), fights
        shapes = [((fights, 2, OBS_SIZE), np.float32), ((fights, 2, ROBOT.motors), np.float32),
                  ((fights, 2), np.float32), ((fights,), np.bool_), ((fights,), np.int8), ((fights,), np.int8)]
        self.blocks = [shared_memory.SharedMemory(create=True, size=int(np.prod(s)) * np.dtype(t).itemsize)
                       for s, t in shapes]
        arrays = [np.ndarray(s, t, b.buf) for b, (s, t) in zip(self.blocks, shapes)]
        self.obs, self.actions, self.rewards, self.done, self.won, self.kind = arrays
        ctx, self.pipes, self.procs = mp.get_context("spawn"), [], []
        edges = np.linspace(0, fights, workers + 1).astype(int)
        for i in range(workers):
            here, there = ctx.Pipe()
            p = ctx.Process(target=_worker, daemon=True, args=(
                there, shapes, [b.name for b in self.blocks], int(edges[i]), int(edges[i + 1] - edges[i]), seed,
                self.opponents, reward))
            p.start()
            self.pipes.append(here), self.procs.append(p)
        self._wait()

    def _wait(self):
        for pipe in self.pipes:
            pipe.recv()

    def step(self, actions):
        """Also see .kind: which opponent (index into .names) each fight has, before the step."""
        self.actions[:] = actions
        for pipe in self.pipes:
            pipe.send(True)
        self._wait()
        return self.obs.copy(), self.rewards.copy(), self.done.copy(), self.won.copy()

    def close(self):
        for pipe in self.pipes:
            try:
                pipe.send(False)
            except OSError:
                pass
        for p in self.procs:
            p.join(5)
        for b in self.blocks:
            b.close()
            b.unlink()
