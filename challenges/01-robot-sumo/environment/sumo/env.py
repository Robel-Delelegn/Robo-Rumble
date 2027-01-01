"""Training environments. They use the official Arena and sensors, not a copy, so training and
matches share the same physics, readings, starts and rules. ROS 2 is not needed here.

  SumoEnv   one robot, standard Gymnasium interface, for any RL library
  VecSumo   many fights at once on all processor cores, both robots controllable (self-play)

The built-in opponents are given exact positions, which no entry gets: good sparring partners,
but not a measure of what is possible with sensors only.
"""
import importlib.util
import math
import multiprocessing as mp
import sys
from pathlib import Path

import gymnasium
import numpy as np

from . import kit, sim
from .robot import CHALLENGE, HOLD, LARGEST, ROBOT, clean_command
from .sensors import SENSORS, Eyes, Sensors


class Statue:
    """Stands still."""

    def reset(self, info):
        pass

    def act(self, obs):
        return None


def opponent(name):
    """A sparring robot by name ("shovel"), "statue", a folder with controller.py, or an object with reset/act."""
    if not isinstance(name, (str, Path)):
        return name
    if name == "statue":
        return Statue()
    folder = CHALLENGE / "environment/sparring" / name if (CHALLENGE / "environment/sparring" / name).is_dir() else Path(name)
    sys.modules.setdefault("sumokit", kit)
    spec = importlib.util.spec_from_file_location(f"sparring_{folder.name}", folder / "controller.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.Controller()


def act(bot, arena, side):
    """The motor command of a built-in opponent."""
    angles = bot.act(kit.unpack(arena.truth(side)))
    return HOLD if angles is None else sim.sparring_command(angles)


def radii(arena):
    d, q = arena.data, arena.q
    return [math.hypot(d.qpos[q[s]], d.qpos[q[s] + 1]) for s in (0, 1)]


def example_reward(arena, before, previous):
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
        r -= 0.0004 * float(np.square(arena.held[s][:, 0] - previous[s][:, 0]).sum())      # move smoothly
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
    """You are one robot, on a random side, from a random official starting position.

    names: the sensors you want (see sensors.py); only these are computed. The observation is a dict
    of raw readings, the same numbers a ROS 2 program gets in a match. The action is the motor
    command [motors, 5]: q, dq, tau, kp, kd. info["truth"] has exact values for rewards and critics
    (kit.unpack makes a dict of it); a robot in a match never gets them.
    """
    metadata = {"render_modes": []}

    def __init__(self, opponent_name="statue", names=("tick", "motor_q", "motor_dq", "imu_rpy", "imu_gyroscope"),
                 seconds=sim.RULES["round_seconds"]):
        box = gymnasium.spaces.Box
        self.observation_space = gymnasium.spaces.Dict({
            n: box(0, 255, SENSORS[n].shape, np.uint8) if SENSORS[n].kind == "uint8" else
            box(-np.inf, np.inf, SENSORS[n].shape, np.float32) for n in names})
        high = np.tile(LARGEST, (ROBOT.motors, 1)).astype(np.float32)
        self.action_space = box(high * np.array([-1, -1, -1, 0, 0], np.float32), high)
        self.arena, self.opponent, self.seconds = sim.Arena(), opponent(opponent_name), seconds
        self.sensors = Sensors(self.arena, names, Eyes() if any(n.startswith("camera") for n in names) else None)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        number = int(self.np_random.integers(2**31))
        self.arena.reset(number, int(self.np_random.integers(len(sim.STARTS))))
        self.side = int(self.np_random.integers(2))
        self.sensors.reset(number, self.side)
        if self.sensors.eyes:                   # entries choose their colours, so the camera must cope with any
            self.sensors.eyes.colors(self.np_random.uniform(0, 1, (2, 3)))
        self.opponent.reset(dict(round=1, score=[0, 0]))
        self.before = state(self.arena)
        return self._read(), dict(truth=self.arena.truth(self.side))

    def _read(self):
        return {n: v.copy() for n, v in self.sensors.read().items()}     # slow sensors repeat their array

    def step(self, action):
        a, me = self.arena, self.side
        commands = [None, None]
        commands[me] = clean_command(action)
        if commands[me] is None:
            raise ValueError("the action must be [motors, 5] finite numbers")
        commands[1 - me] = act(self.opponent, a, 1 - me)
        previous = [x.copy() for x in a.held]
        a.step(commands)
        reward, self.before = example_reward(a, self.before, previous)
        info = dict(truth=a.truth(me))
        if a.result:
            info.update(reason=a.result[1], won=a.result[0] == [1 - me])
        ended = a.result is not None
        return self._read(), float(reward[me]), ended, not ended and a.time >= self.seconds, info


def _worker(pipe, shapes, names, first, count, seed, opponents, reward, make, wanted, seconds):
    """Runs `count` fights; exchanges data through shared memory."""
    from multiprocessing import shared_memory
    blocks = [shared_memory.SharedMemory(name=n) for n in names]
    obs, truth, action, rew, done, won, kind = [
        np.ndarray(s, t, b.buf)[first:first + count] for b, (s, t) in zip(blocks, shapes)]
    rng = np.random.default_rng([seed, first])
    arenas = [sim.Arena() for _ in range(count)]
    senses = [[Sensors(a, wanted) for _ in (0, 1)] for a in arenas]
    before, bots, flip = [None] * count, [None] * count, [0] * count
    brains = [[None, None] for _ in range(count)]
    weights = np.array(list(opponents.values()), float)
    # controllers keep a memory, so every fight needs its own
    pool = [{i: (opponent(n) if n != "self" else None) for i, n in enumerate(opponents)} for _ in range(count)]

    def begin(e):
        i, number = int(rng.choice(len(weights), p=weights / weights.sum())), int(rng.integers(2**31))
        kind[e], bots[e], flip[e] = i, pool[e][i], int(rng.integers(2))
        arenas[e].reset(number, int(rng.integers(len(sim.STARTS))))
        if bots[e]:
            bots[e].reset(dict(round=1, score=[0, 0]))
        for k in (0, 1):
            senses[e][k].reset(number, k ^ flip[e])
            brains[e][k] = make()
        before[e] = state(arenas[e])

    def look(e):
        # Slot 0 is always the learner; it plays either side, picked per fight.
        for k in (0, 1):
            truth[e, k] = arenas[e].truth(k ^ flip[e])
            if k == 0 or not bots[e]:
                obs[e, k] = brains[e][k].see(senses[e][k].read())
    for e in range(count):
        begin(e)
        look(e)
    pipe.send(True)
    while pipe.recv():
        for e, a in enumerate(arenas):
            f, commands = flip[e], [None, None]
            for k in (0, 1):
                s = k ^ f
                commands[s] = act(bots[e], a, s) if k == 1 and bots[e] else clean_command(brains[e][k].command(action[e, k]))
            previous = [x.copy() for x in a.held]
            a.step(commands)
            r, before[e] = reward(a, before[e], previous)
            rew[e] = r[f], r[1 - f]
            done[e] = a.result is not None or a.time >= seconds
            won[e] = 0
            if a.result:
                losers = a.result[0]
                won[e] = 0 if len(losers) == 2 else 1 if losers[0] == 1 - f else -1
            if done[e]:
                begin(e)
            look(e)
        pipe.send(True)
    for b in blocks:
        b.close()


class VecSumo:
    """Many fights at once.

    brain: a class with see(readings) -> obs_size numbers for the network, and command(network
    output) -> motor command [motors, 5]. A new one is made for every robot and round, so it can
    remember things. names: the sensors it needs.
    obs[e, 0] is the learner and obs[e, 1] its opponent. Give network outputs for both, shape
    (fights, 2, act_size); in fights against a built-in opponent, actions[e, 1] is ignored.
    truth: exact values, for the critic only. opponents: name -> share of the fights; "self" means
    you control the opponent too. step() returns obs, truth, rewards (fights, 2), done (fights,),
    won (fights,): 1, 0 or -1 for the learner when done. Finished fights restart by themselves;
    obs then belongs to the new one.
    """

    def __init__(self, brain, names, obs_size, act_size=ROBOT.motors, fights=512, workers=8, opponents=None, seed=0,
                 reward=example_reward, seconds=20.0):
        from multiprocessing import shared_memory
        self.opponents = opponents or {"statue": 1.0}
        self.names, self.fights = list(self.opponents), fights
        shapes = [((fights, 2, obs_size), np.float32), ((fights, 2, kit.OBS_SIZE), np.float32),
                  ((fights, 2, act_size), np.float32), ((fights, 2), np.float32), ((fights,), np.bool_),
                  ((fights,), np.int8), ((fights,), np.int8)]
        self.blocks = [shared_memory.SharedMemory(create=True, size=int(np.prod(s)) * np.dtype(t).itemsize)
                       for s, t in shapes]
        arrays = [np.ndarray(s, t, b.buf) for b, (s, t) in zip(self.blocks, shapes)]
        self.obs, self.truth, self.actions, self.rewards, self.done, self.won, self.kind = arrays
        ctx, self.pipes, self.procs = mp.get_context("spawn"), [], []
        edges = np.linspace(0, fights, workers + 1).astype(int)
        for i in range(workers):
            here, there = ctx.Pipe()
            p = ctx.Process(target=_worker, daemon=True, args=(
                there, shapes, [b.name for b in self.blocks], int(edges[i]), int(edges[i + 1] - edges[i]), seed,
                self.opponents, reward, brain, names, seconds))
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
        return tuple(x.copy() for x in (self.obs, self.truth, self.rewards, self.done, self.won))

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
