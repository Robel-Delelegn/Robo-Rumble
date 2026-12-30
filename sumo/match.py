"""Playing, recording and verifying matches."""
import copy
import ctypes
import datetime
import io
import json
import os
import resource
import signal
import subprocess
import sys
import tempfile
import time
import zipfile
from pathlib import Path

import numpy as np

from . import ros, sensors, sim, standard
from .entry import labels, load_entry
from .robot import COMMAND, HOLD, ROBOT, clean_command

START_LIMIT = 60.0     # s from starting the program to its first /lowcmd
FIRST_LIMIT = 10.0     # s for the first /lowcmd of a round
STEP_LIMIT = 0.1       # s for every other /lowcmd
MAX_MISSES = 50        # misses in a row = out of the match
ROUND_BUDGET = 60.0    # s of answering time in one round, all steps together
LOG_MAX = 50 << 20     # bytes a program may print, and the largest file it may write
ROUNDS = len(sim.STARTS)   # one round from each starting position, all are played
SUDDEN_DEATH = 3       # extra rounds at most, only while the score is level
FORMAT = 3             # of the replay file


class Crash(Exception):
    """The program is out of the match; the message is for its owner."""


def _own_process():
    ctypes.CDLL(None).prctl(1, signal.SIGKILL)      # stop when the match runner stops, however that happens
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    resource.setrlimit(resource.RLIMIT_FSIZE, (LOG_MAX, LOG_MAX))


class Program:
    """One entry, running as an ordinary ROS 2 program in its own ROS domain."""

    def __init__(self, entry, domain, log_path, home):
        self.log_path = Path(log_path)
        self.link = ros.Link(domain)
        paths = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p and Path(p) != sim.ROOT]
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOG_DIR=str(home), PYTHONPATH=":".join(paths),
                   PYTHONDONTWRITEBYTECODE="1", PYTHONUNBUFFERED="1", CUDA_VISIBLE_DEVICES="")
        command = [sys.executable, str(entry.program)] if entry.program.suffix == ".py" else [str(entry.program)]
        try:
            with open(self.log_path, "wb") as log:
                self.proc = subprocess.Popen(command, cwd=entry.folder, env=env, stdin=subprocess.DEVNULL, stdout=log,
                                             stderr=subprocess.STDOUT, start_new_session=True, preexec_fn=_own_process)
        except OSError as e:
            self.proc = None
            self.problem = f"the program cannot be started: {e}"
        self.started = time.monotonic()
        self.misses, self.used, self.took = 0, 0.0, 0.0

    def check_alive(self):
        if self.proc is None:
            raise Crash(self.problem)
        if self.proc.poll() is not None:
            printed = self.log_path.read_bytes()[-3000:].decode(errors="replace").strip().splitlines()
            raise Crash("the program stopped" + (f": {printed[-1][:300]}" if printed else " without printing anything"))

    def connect(self):
        """Wait until the program has made its publisher and subscriptions."""
        link, steady, seen = self.link, 0, None
        while steady < 10:
            self.check_alive()
            if time.monotonic() - self.started > START_LIMIT:
                raise Crash(f"no publisher for {ros.COMMAND_TOPIC} (unitree_go/msg/LowCmd, default reliable QoS) "
                            f"after {START_LIMIT:.0f} s")
            now = (link.connected(), link.look())
            steady = steady + 1 if now == seen and now[0] else 0
            seen = now
            link._spin(0.02)
            time.sleep(0.02)

    def new_round(self, arena, side, seed, eyes):
        self.link.look()
        self.link.new_round()
        self.senses = sensors.Sensors(arena, self.link.names(), eyes)
        self.senses.reset(seed, side)
        self.arena, self.misses, self.used = arena, 0, 0.0

    def send(self):
        self.check_alive()
        self.link.send(self.senses.read(), self.arena.time)

    def answer(self, limit=None):
        """(command or None, missed). None: keep the last command."""
        first = self.arena.steps == 0
        message, self.took = self.link.answer(limit or (FIRST_LIMIT if first else STEP_LIMIT))
        command = ros.read_command(message) if message else None
        missed = (message is None and self.link.waiting) or (message is not None and command is None)
        if message is None:
            self.check_alive()
        if not first:
            self.used += self.took
        if self.used > ROUND_BUDGET:
            raise Crash(f"needed more than {ROUND_BUDGET:.0f} s of answering time in one round")
        self.misses = self.misses + 1 if missed else 0
        if self.misses >= MAX_MISSES:
            raise Crash(f"{MAX_MISSES} missing or invalid commands in a row")
        return command, missed

    def practice(self, arena, eyes):
        """One exchange before the match, so that everything is loaded and warmed up."""
        self.new_round(arena, 0, 0, eyes)
        self.send()
        _, missed = self.answer(max(1.0, START_LIMIT - (time.monotonic() - self.started)))
        if missed:
            raise Crash(f"no valid {ros.COMMAND_TOPIC} within {START_LIMIT:.0f} s of starting"
                        + ("" if self.link.listening else "; it does not listen to any topic"))

    def close(self):
        if self.proc is not None:
            for sig, wait in ((signal.SIGINT, 1.0), (signal.SIGKILL, 5.0)):
                try:
                    os.killpg(self.proc.pid, sig)       # the program and everything it started
                except ProcessLookupError:
                    pass
                try:
                    self.proc.wait(wait)
                except subprocess.TimeoutExpired:
                    pass
        self.link.close()


class Replay:
    """meta (names, seeds, results) plus every motor command, in one .sumo file (a ZIP)."""

    def __init__(self, meta, actions):
        self.meta, self.actions = meta, actions

    def save(self, path):
        """The file may be shown to the opponent, so it holds no error texts and no file hashes."""
        meta = copy.deepcopy(self.meta)
        for e in meta["entries"]:
            e.pop("sha256", None)
        for r in meta["rounds"]:
            r["private_errors"] = [e and "see the log beside the replay" for e in r["private_errors"]]
        with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
            z.writestr("match.json", json.dumps(meta, indent=1))
            for i, a in enumerate(self.actions):
                b = io.BytesIO()
                np.save(b, a.astype("<f4"), allow_pickle=False)
                z.writestr(f"round{i + 1}.npy", b.getvalue())

    @classmethod
    def load(cls, path):
        with zipfile.ZipFile(path) as z:
            meta = json.loads(z.read("match.json"))
            actions = [np.load(io.BytesIO(z.read(f"round{i + 1}.npy")), allow_pickle=False)
                       for i in range(len(meta["rounds"]))]
        for a in actions:
            if a.ndim != 4 or a.shape[1:] != (2, ROBOT.motors, len(COMMAND)) or len(a) > sim.MAX_STEPS:
                raise ValueError("replay has malformed commands")
        return cls(meta, actions)


def round_seed(match_seed, index):
    return int(np.random.SeedSequence([match_seed, index]).generate_state(1)[0])


def start_index(index):
    """Rounds 1 to 5 use the five starts in order; sudden death starts face to face."""
    return index if index < ROUNDS else 0


def replay_round(replay, index, after_substep=None):
    """Re-simulate a recorded round from its seed and motor commands; yields (arena, step)."""
    r = replay.meta["rounds"][index]
    arena = sim.Arena()
    arena.reset(r["seed"], r["start_index"])
    yield arena, 0
    for i, commands in enumerate(replay.actions[index]):
        if arena.result is not None:
            break
        arena.step(commands, after_substep)
        yield arena, i + 1


def _undecided(rounds):
    if len(rounds) < ROUNDS:
        return True
    a, b = _score(rounds)
    return a == b and len(rounds) < ROUNDS + SUDDEN_DEATH


def _score(rounds):
    return [sum(r["winner"] == k for r in rounds) for k in (0, 1)]


def _match_winner(rounds):
    a, b = _score(rounds)
    return None if a == b else int(b > a)


def play_match(sources, seed=0, log_dir=None, say=print, on_round=None, before=None):
    """Play all rounds, plus sudden death if level. sources: two entries, folders or ZIPs. Returns a Replay.

    before(): called when both programs are ready. on_round(replay so far, index): after every round."""
    ros.require()
    domains = ros.Domains()
    with tempfile.TemporaryDirectory(prefix="robo_rumble_") as tmp:
        tmp = Path(tmp)
        entries = [load_entry(s, tmp / f"entry{k}", standard.latest()[0]) for k, s in enumerate(sources)]
        shown = labels(*entries)
        log_dir = Path(log_dir or tmp)
        log_dir.mkdir(parents=True, exist_ok=True)
        programs, dead = [], [None, None]
        rounds, actions = [], []
        created = datetime.datetime.now().isoformat(timespec="seconds")

        def record():
            return Replay(dict(
                format=FORMAT, created=created, entries=[dict(x, sha256=e.sha256) for x, e in zip(shown, entries)],
                seed=seed, standard=standard.stamp(), environment=sim.environment(),
                rounds=list(rounds), score=_score(rounds), winner=_match_winner(rounds)), list(actions))
        try:
            for k in (0, 1):
                (tmp / f"home{k}").mkdir()
                programs.append(Program(entries[k], domains.pair[k], log_dir / f"log_{'AB'[k]}.txt", tmp / f"home{k}"))
            arena, eyes = sim.Arena(), None
            for k in (0, 1):
                try:
                    programs[k].connect()
                    if eyes is None and "/frontvideostream" in programs[k].link.listening:
                        eyes = sensors.Eyes()
                    arena.reset(0, 0)
                    programs[k].practice(arena, eyes)
                except Crash as e:
                    dead[k] = str(e)
            if before:
                before()
            while _undecided(rounds):
                r, a = _play_round(arena, programs, dead, len(rounds), seed, eyes, [x["color"] for x in shown])
                rounds.append(r)
                actions.append(a)
                who = "draw" if r["winner"] is None else f"{shown[r['winner']]['name']} wins"
                notes = "".join(f"; {shown[k]['name']} is out: {dead[k]}" for k in (0, 1) if dead[k])
                notes += "".join(f"; {shown[k]['name']}: {r['misses'][k]} missed steps" for k in (0, 1) if r["misses"][k])
                say(f"  round {len(rounds)} ({r['start'].lower()}): {who} - {r['reason']} after {r['steps'] * sim.CONTROL_DT:.1f} s{notes}")
                if on_round:
                    on_round(record(), len(rounds) - 1)
                if all(dead):
                    break
        finally:
            for program in programs:
                program.close()
            domains.close()
        return record()


def _play_round(arena, programs, dead, index, match_seed, eyes, colors):
    seed = round_seed(match_seed, index)
    sides = [0, 1] if index % 2 == 0 else [1, 0]     # sides[k] = side of entry k
    start = start_index(index)
    arena.reset(seed, start)
    if eyes:
        paint = [None, None]
        for k in (0, 1):
            paint[sides[k]] = [int(colors[k][i:i + 2], 16) / 255 for i in (1, 3, 5)]
        eyes.colors(paint)
    for k in (0, 1):
        if dead[k] is None:
            programs[k].new_round(arena, sides[k], seed, eyes)
    held = [HOLD.copy(), HOLD.copy()]       # by side
    log, misses, missed = [], [0, 0], [[], []]
    while arena.result is None and not any(dead):
        for call in ("send", "answer"):         # both think at the same time
            for k in (0, 1):
                if dead[k] is None:
                    try:
                        if call == "send":
                            programs[k].send()
                        else:
                            command, miss = programs[k].answer()
                            if command is not None:
                                held[sides[k]] = command
                            if miss:
                                misses[k] += 1
                                missed[k].append(arena.steps)
                    except Crash as e:
                        dead[k] = str(e)
        if any(dead):
            break
        log.append(np.array(held))
        arena.step(log[-1])
    if any(dead):
        losers = [k for k in (0, 1) if dead[k]]
        reason = "forfeit"
    else:
        losing_sides, reason = arena.result
        losers = [k for k in (0, 1) if sides[k] in losing_sides]
    winner = None if len(losers) == 2 else 1 - losers[0]
    result = dict(seed=seed, start_index=start, start=sim.STARTS[start][0], sudden_death=index >= ROUNDS, sides=sides,
                  winner=winner, reason=reason, forfeit=bool(any(dead)),
                  private_errors=list(dead),     # each for its owner only
                  from_centre=[round(arena.from_centre(sides[k]), 4) for k in (0, 1)],
                  answer_s=[round(p.used, 2) if hasattr(p, "arena") else 0.0 for p in programs],
                  steps=arena.steps, misses=misses, missed_steps=missed, final_state=arena.state_hash())
    return result, np.array(log, np.float32).reshape(-1, 2, ROBOT.motors, len(COMMAND))


def inspect(source, log_path=None):
    """Load an entry exactly as a match does and let it act for a moment against a robot that stands still.

    Returns (info, notes). Raises EntryError or Crash with a message for its owner."""
    ros.require()
    domains, notes, program = ros.Domains(), [], None
    with tempfile.TemporaryDirectory(prefix="robo_rumble_") as tmp:
        tmp = Path(tmp)
        entry = load_entry(source, tmp / "entry", standard.latest()[0])
        (tmp / "home").mkdir()
        try:
            program = Program(entry, domains.pair[0], log_path or tmp / "log.txt", tmp / "home")
            arena, times, missed, off = sim.Arena(), [], 0, 0
            program.connect()
            eyes = sensors.Eyes() if "/frontvideostream" in program.link.listening else None
            arena.reset(0, 0)
            program.practice(arena, eyes)
            ready = time.monotonic() - program.started
            for start in range(ROUNDS):
                arena.reset(start, start)
                program.new_round(arena, 0, start, eyes)
                while arena.result is None and arena.steps < 50:
                    program.send()
                    command, miss = program.answer()
                    if arena.steps:
                        times.append(program.took)
                    missed += miss
                    off += command is not None and not command[:, 2:].any()
                    arena.step([command, None])
            listening = program.link.listening
        finally:
            if program:
                program.close()
            domains.close()
    info = dict(entry.fields, size=entry.size, listening=list(listening), start_s=ready,
                ms_typical=1000 * float(np.median(times)), ms_worst=1000 * max(times))
    if missed:
        notes.append(f"{missed} of {len(times)} commands were missing, invalid or too late")
    if off:
        notes.append(f"{off} commands switched every motor off: set mode = 1 and kp, kd or tau for motors 0 to 11")
    if "/lowstate" not in listening:
        notes.append("it does not listen to /lowstate, so it only gets a new command in when another topic is new")
    if info["ms_typical"] / 1000 * sim.MAX_STEPS > ROUND_BUDGET:
        notes.append(f"too slow: it would use up the {ROUND_BUDGET:.0f} s of answering time in a long round")
    return info, notes


def verify(replay):
    """Compute a recorded match again from its motor commands. Returns (level, problems, notes):

    EXACT        every round ends in exactly the same state, to the last digit
    SAME RESULT  small differences in the numbers, as another processor may cause, but every
                 round has the same winner
    FAILED       the record contradicts itself or the rounds come out differently
    """
    meta, problems, notes, exact = replay.meta, [], [], True
    if meta.get("format") != FORMAT:
        return "FAILED", ["recorded by an older version; it cannot be checked any more"], []
    here, there = json.loads(json.dumps([sim.environment(), meta["environment"]]))
    changed = [k for k in here if k != "hash" and here[k] != there.get(k)]
    if changed:
        notes.append("recorded with a different " + ", ".join(changed))
    if (meta.get("standard") or {}).get("hash") != standard.stamp()["hash"]:
        notes.append("played under another version of the standard")
    for i, r in enumerate(meta["rounds"]):
        tag = f"round {i + 1}: "
        if (r["seed"], r["sides"], r["start_index"]) != (
                round_seed(meta["seed"], i), [0, 1] if i % 2 == 0 else [1, 0], start_index(i)):
            problems.append(tag + "seed, start or sides do not follow from the match seed")
        if len(replay.actions[i]) != r["steps"]:
            problems.append(tag + "the number of recorded commands is wrong")
        for arena, _ in replay_round(replay, i):
            pass
        if arena.steps != r["steps"] or arena.state_hash() != r["final_state"]:
            exact = False
            notes.append(tag + "the numbers differ from the recording")
        if r["forfeit"]:
            notes.append(tag + "decided because a program failed, which physics cannot confirm")
            if arena.result is not None:
                problems.append(tag + "recorded as a failed program, but the round was already decided")
        else:
            losers = [k for k in (0, 1) if arena.result and r["sides"][k] in arena.result[0]]
            winner = 1 - losers[0] if len(losers) == 1 else None
            if arena.result is None or winner != r["winner"] or (exact and arena.result[1] != r["reason"]):
                problems.append(tag + "comes out differently")
    if not exact and not changed:
        problems.append("same software and processor, but not the same numbers")
    if _undecided(meta["rounds"]) and not any(r["forfeit"] for r in meta["rounds"]):
        problems.append("match stopped before it was decided")
    if not meta["rounds"] or any(not _undecided(meta["rounds"][:n]) for n in range(len(meta["rounds"]))):
        problems.append("wrong number of rounds")
    if meta["score"] != _score(meta["rounds"]) or meta["winner"] != _match_winner(meta["rounds"]):
        problems.append("match score does not add up")
    return "FAILED" if problems else "EXACT" if exact else "SAME RESULT", problems, notes
