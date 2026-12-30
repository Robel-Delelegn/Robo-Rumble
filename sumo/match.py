"""Playing, recording and verifying matches."""
import copy
import datetime
import io
import json
import os
import re
import select
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import zipfile
from pathlib import Path

import numpy as np

from . import sandbox, sim, standard
from .entry import clean_name, load_entry
from .robot import OBS_SIZE, ROBOT, STAND

STANDARD_KEY = "robo_rumble_standard"     # name of the ONNX metadata entry

START_LIMIT = 30.0     # s for importing and creating the controller
RESET_LIMIT = 10.0     # s for reset()
STEP_LIMIT = 0.1       # s for one act()
MAX_MISSES = 50        # misses in a row = forfeit
ROUND_BUDGET = 30.0    # s for all act() calls of one round together
LOG_KEEP, LOG_MAX = 200_000, 20_000_000    # bytes printed
ROUNDS = len(sim.STARTS)   # one round from each starting position, all are played
SUDDEN_DEATH = 3       # extra rounds at most, only while the score is level
OPSET = (13, 23)       # ONNX operator set versions accepted
MAX_STATE = 4096       # numbers of memory a model may carry from step to step


CLEAN = re.compile(r"[^\x20-\x7e]+")


class Crash(Exception):
    """The controller is out of the match; the message is for its owner."""


class Remote:
    """A controller in its own process, isolated by sandbox.py unless isolated=False."""

    def __init__(self, entry, log_path, home, isolated=True):
        pipes = dict(stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
        if isolated:
            worker = "model_worker.py" if entry.kind == "model" else "worker.py"
            self.proc = sandbox.launch(entry.folder, sandbox.HERE / worker, **pipes)
        elif entry.kind == "model":
            raise sandbox.SandboxError("models only run isolated")
        else:
            env = {"PATH": "/usr/bin:/bin", "HOME": str(home), "LANG": "C.UTF-8",
                   "OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"}
            # -I: ignore PYTHONPATH. -u: keep everything printed, also when it is stopped.
            self.proc = subprocess.Popen(
                [sys.executable, "-I", "-u", "-B", str(sim.ROOT / "sumo/worker.py"),
                 str(sim.ROOT / "sumo/kit.py"), str(entry.folder)],
                cwd=entry.folder, env=env, start_new_session=True, **pipes)
        self.logger = threading.Thread(target=self._keep_log, args=(log_path,), daemon=True)
        self.logger.start()
        os.set_blocking(self.proc.stdout.fileno(), False)
        self.buf = b""
        self.waiting = True      # an answer is still owed
        self.misses = 0
        self.used = self.took = 0.0
        if entry.kind == "model":
            try:
                self._send(b"S", json.dumps(dict(obs_size=OBS_SIZE, motors=ROBOT.motors, max_state=MAX_STATE,
                                                 opset=OPSET, standard_key=STANDARD_KEY)).encode())
            except Crash:
                pass        # ready() reports it

    def _keep_log(self, path):
        """Save the first LOG_KEEP bytes of what it prints; stop listening after LOG_MAX."""
        seen = 0
        with open(path, "wb") as f:
            while seen < LOG_MAX:
                data = self.proc.stderr.read(65536)
                if not data:
                    return
                if seen < LOG_KEEP:
                    f.write(data[:LOG_KEEP - seen])
                    if seen + len(data) >= LOG_KEEP:
                        f.write(b"\n[log cut off here]\n")
                    f.flush()
                seen += len(data)
        self.proc.stderr.close()

    def _receive(self, deadline):
        """One answer, or None when the deadline passes."""
        fd = self.proc.stdout.fileno()
        while True:
            if len(self.buf) >= 5:
                kind, size = struct.unpack("<cI", self.buf[:5])
                if kind not in (b"K", b"A", b"E") or size > 8000:
                    raise Crash("sent garbage")
                if len(self.buf) >= 5 + size:
                    body, self.buf = self.buf[5:5 + size], self.buf[5 + size:]
                    self.waiting = False
                    if kind == b"E":
                        raise Crash(CLEAN.sub(" ", body.decode(errors="replace"))[:500])
                    return kind, body
            left = deadline - time.monotonic()
            if not select.select([fd], [], [], max(0.0, left))[0]:
                return None
            data = os.read(fd, 65536)
            if not data:
                raise Crash("controller stopped (see its log)")
            self.buf += data

    def _send(self, kind, body):
        try:
            self.proc.stdin.write(struct.pack("<cI", kind, len(body)) + body)
        except OSError:
            raise Crash("controller stopped (see its log)") from None
        self.waiting = True

    def ready(self):
        """Wait until it has loaded. Keeps what the worker says about a model in self.info."""
        got = self._receive(time.monotonic() + START_LIMIT)
        if got is None:
            raise Crash("took too long to start")
        try:
            info = json.loads(got[1] or b"{}")
            self.info = dict(standard=CLEAN.sub(" ", str(info["standard"]))[:40] if info.get("standard") else None,
                             opset=int(info.get("opset", 0)), numbers=int(info.get("numbers", 0)),
                             memory=int(info.get("memory", 0)))
        except (ValueError, TypeError, KeyError, AttributeError):
            raise Crash("sent garbage") from None

    def reset(self, info):
        # A late answer from the previous round may still be due.
        if self.waiting and self._receive(time.monotonic() + RESET_LIMIT) is None:
            raise Crash("stopped responding")
        self._send(b"R", json.dumps(info).encode())
        if self._receive(time.monotonic() + RESET_LIMIT) is None:
            raise Crash("reset() took too long")
        self.misses, self.used = 0, 0.0

    def ask(self, obs):
        """Send an observation, unless the controller is still busy with an older one."""
        self.deadline = time.monotonic() + STEP_LIMIT
        self.late, self.pending = self.waiting, obs
        if not self.waiting:
            self._send(b"O", struct.pack(f"<{len(obs)}d", *obs))

    def answer(self):
        """The action, or None for a miss."""
        got = self._receive(self.deadline)
        if got and self.late:
            # That was the answer to an old question: drop it and ask again.
            self._send(b"O", struct.pack(f"<{len(self.pending)}d", *self.pending))
            got = self._receive(self.deadline)
        action = None
        if got:
            if got[0] != b"A":
                raise Crash("sent garbage")
            if len(got[1]) == 8 * ROBOT.motors:
                action = sim.clean_action(struct.unpack(f"<{ROBOT.motors}d", got[1]))
        self.used += self.took
        if self.used > ROUND_BUDGET:
            raise Crash(f"used more than {ROUND_BUDGET:.0f} s of thinking time in one round")
        self.misses = 0 if action is not None else self.misses + 1
        if self.misses >= MAX_MISSES:
            raise Crash(f"{MAX_MISSES} missed or invalid actions in a row")
        return action

    def close(self):
        try:
            os.killpg(self.proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self.proc.wait()
        self.proc.stdin.close()
        self.proc.stdout.close()
        self.logger.join(5)


def wait_for_answers(remotes):
    """Wait for all of them together, noting how long each took, so that nobody is
    charged for the time the other one needed."""
    started = time.monotonic()
    open_ = {}
    for r in remotes:
        r.took = STEP_LIMIT
        open_[r.proc.stdout.fileno()] = r
    while open_:
        left = started + STEP_LIMIT - time.monotonic()
        ready = select.select(list(open_), [], [], max(0.0, left))[0]
        for fd in ready:
            r = open_.pop(fd)
            r.took = STEP_LIMIT if r.late else time.monotonic() - started
        if not ready and left <= 0:
            return


class Replay:
    """meta (names, hashes, seeds, results) plus every action, in one .sumo file (a ZIP)."""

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
                np.save(b, a.astype("<f8"), allow_pickle=False)
                z.writestr(f"round{i + 1}.npy", b.getvalue())

    @classmethod
    def load(cls, path):
        with zipfile.ZipFile(path) as z:
            meta = json.loads(z.read("match.json"))
            actions = [np.load(io.BytesIO(z.read(f"round{i + 1}.npy")), allow_pickle=False)
                       for i in range(len(meta["rounds"]))]
        for a in actions:
            if a.ndim != 3 or a.shape[1:] != (2, ROBOT.motors) or len(a) > sim.MAX_STEPS:
                raise ValueError("replay has malformed actions")
        return cls(meta, actions)


def round_seed(match_seed, index):
    return int(np.random.SeedSequence([match_seed, index]).generate_state(1)[0])


def start_index(index):
    """Rounds 1 to 5 use the five starts in order; sudden death starts face to face."""
    return index if index < ROUNDS else 0


def replay_round(replay, index, after_substep=None):
    """Re-simulate a recorded round from its seed and actions; yields (arena, step)."""
    r = replay.meta["rounds"][index]
    arena = sim.Arena()
    arena.reset(r["seed"], r["start_index"])
    yield arena, 0
    for i, targets in enumerate(replay.actions[index]):
        if arena.result is not None:
            break
        arena.step(targets, after_substep)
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


def play_match(sources, seed=0, log_dir=None, say=print, isolated=True, names=(None, None), on_round=None):
    """Play all rounds, plus sudden death if level. Returns a Replay. sources: two .onnx files or sparring folders.

    on_round(replay so far, index) is called after every round."""
    if isolated:
        sandbox.check()     # a broken sandbox must stop the match, not make someone forfeit
    with tempfile.TemporaryDirectory(prefix="sumo_") as tmp:
        tmp = Path(tmp)
        entries = [load_entry(s, tmp / f"entry{k}", names[k]) for k, s in enumerate(sources)]
        log_dir = Path(log_dir or tmp)
        log_dir.mkdir(parents=True, exist_ok=True)
        remotes, dead = [], [None, None]
        rounds, actions = [], []
        created = datetime.datetime.now().isoformat(timespec="seconds")

        def record():
            return Replay(dict(
                format=2, created=created,
                entries=[dict(name=e.name, sha256=e.sha256, kind=e.kind) for e in entries],
                seed=seed, isolated=isolated, standard=standard.stamp(), environment=sim.environment(),
                rounds=list(rounds), score=_score(rounds), winner=_match_winner(rounds)), list(actions))
        try:
            for k in (0, 1):
                (tmp / f"home{k}").mkdir()
                remotes.append(Remote(entries[k], log_dir / f"log_{'AB'[k]}.txt", tmp / f"home{k}", isolated))
            for k in (0, 1):
                try:
                    remotes[k].ready()
                except Crash as e:
                    dead[k] = str(e)
            arena = sim.Arena()
            while _undecided(rounds):
                r, a = _play_round(arena, remotes, dead, len(rounds), seed, rounds)
                rounds.append(r)
                actions.append(a)
                who = "draw" if r["winner"] is None else f"{entries[r['winner']].name} ({'AB'[r['winner']]}) wins"
                notes = "".join(f"; {entries[k].name} is out: {dead[k]}" for k in (0, 1) if dead[k])
                notes += "".join(f"; {entries[k].name}: {r['misses'][k]} missed steps" for k in (0, 1) if r["misses"][k])
                say(f"  round {len(rounds)} ({r['start'].lower()}): {who} - {r['reason']} after {r['steps'] * sim.CONTROL_DT:.1f} s{notes}")
                if on_round:
                    on_round(record(), len(rounds) - 1)
                if all(dead):
                    break
        finally:
            for remote in remotes:
                remote.close()
        return record()


def _play_round(arena, remotes, dead, index, match_seed, rounds):
    seed = round_seed(match_seed, index)
    sides = [0, 1] if index % 2 == 0 else [1, 0]     # sides[k] = side of entry k
    start = start_index(index)
    arena.reset(seed, start)
    score = _score(rounds)
    for k in (0, 1):
        if dead[k] is None:
            try:
                remotes[k].reset(dict(round=index + 1, score=[score[k], score[1 - k]]))
            except Crash as e:
                dead[k] = str(e)
    held = [STAND.copy(), STAND.copy()]       # by side
    log, misses, missed = [], [0, 0], [[], []]
    while arena.result is None and not any(dead):
        observations = [arena.observe(sides[k]) for k in (0, 1)]
        for call in ("ask", "answer"):
            if call == "answer":
                wait_for_answers([remotes[k] for k in (0, 1) if dead[k] is None])
            for k in (0, 1):
                if dead[k] is None:
                    try:
                        if call == "ask":
                            remotes[k].ask(observations[k])
                        else:
                            action = remotes[k].answer()
                            if action is None:
                                misses[k] += 1
                                missed[k].append(arena.steps)
                            else:
                                held[sides[k]] = action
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
    result = dict(seed=seed, start_index=start, start=sim.STARTS[start][0], sudden_death=index >= ROUNDS, sides=sides, winner=winner, reason=reason, forfeit=bool(any(dead)),
                  private_errors=list(dead),     # each for its owner only
                  steps=arena.steps, misses=misses, missed_steps=missed, final_state=arena.state_hash())
    return result, np.array(log).reshape(-1, 2, ROBOT.motors)


def inspect(source, name=None):
    """Load a fighter exactly as a match does and let it act for a moment, standing alone.

    Returns (info, notes). Raises EntryError or Crash with a message for its owner."""
    sandbox.check()
    notes = []
    with tempfile.TemporaryDirectory(prefix="sumo_") as tmp:
        tmp = Path(tmp)
        entry = load_entry(source, tmp / "entry", name)
        remote = Remote(entry, tmp / "log.txt", tmp)
        try:
            remote.ready()
            arena, times, missed = sim.Arena(), [], 0
            for start in range(ROUNDS):
                arena.reset(start, start)
                remote.reset(dict(round=start + 1, score=[0, 0]))
                held = STAND
                while arena.result is None and arena.steps < 50:
                    remote.ask(arena.observe(0))
                    wait_for_answers([remote])
                    action = remote.answer()
                    times.append(remote.took)
                    missed += action is None
                    held = held if action is None else action
                    arena.step([held, STAND])
        finally:
            remote.close()
    info = dict(remote.info, ms_typical=1000 * float(np.median(times)), ms_worst=1000 * max(times))
    here = standard.latest()[0]
    if entry.kind == "model" and info["standard"] != here:
        notes.append(f"made for standard {info['standard']!r}, but this is {here!r}: export it again" if info["standard"]
                     else f"the file does not say which standard it was made for (this is {here!r})")
    if missed:
        notes.append(f"{missed} of {len(times)} answers were invalid or too late")
    if info["ms_typical"] / 1000 * sim.MAX_STEPS > ROUND_BUDGET:
        notes.append("too slow: it would run out of thinking time in a long round")
    return info, notes


def verify(replay):
    """Compute a recorded match again from its actions. Returns (level, problems, notes):

    EXACT        every round ends in exactly the same state, to the last digit
    SAME RESULT  small differences in the numbers, as another processor may cause, but every
                 round has the same winner
    FAILED       the record contradicts itself or the rounds come out differently
    """
    meta, problems, notes, exact = replay.meta, [], [], True
    if meta.get("format") != 2:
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
            problems.append(tag + "the number of recorded actions is wrong")
        for arena, _ in replay_round(replay, i):
            pass
        if arena.steps != r["steps"] or arena.state_hash() != r["final_state"]:
            exact = False
            notes.append(tag + "the numbers differ from the recording")
        if r["forfeit"]:
            notes.append(tag + "decided because a model failed, which physics cannot confirm")
            if arena.result is not None:
                problems.append(tag + "recorded as a failed model, but the round was already decided")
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
