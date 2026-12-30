"""Teaches the example network to copy the hand-written robot examples/classic.

  .venv/bin/python train/imitate.py --name copy
  .venv/bin/python train/ppo.py --minutes 30 --name first --resume runs/copy/last.pt

In every pass the robots fight, more and more often steered by the network itself, while the
hand-written control notes what it would have done. The network then learns those answers.
"""
import argparse
import copy
import multiprocessing as mp
import os
import shutil
import sys
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")           # the workers already share the cores
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np
import torch
from torch import nn

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "train"), str(ROOT / "examples/classic")]
from policy import ENTRY, Actor, Brain, export, observe  # noqa: E402
from sumo import sim  # noqa: E402
from sumo.robot import clean_command  # noqa: E402
from sumo.sensors import Sensors  # noqa: E402


def think(weights, x):
    """The network in numpy, for one input."""
    mean, std, layers = weights
    x = np.clip((x - mean) / std, -8, 8)
    for i, (w, b) in enumerate(layers):
        x = w @ x + b
        if i < len(layers) - 1:
            x = np.where(x > 0, x, np.exp(np.minimum(x, 0)) - 1)
    return x


def play(job):
    """One round. Returns what both robots saw and what the teacher would have answered."""
    from fighter import Fighter
    seed, weights, share = job
    rng, arena = np.random.default_rng([seed, 7]), sim.Arena()
    arena.reset(seed, int(rng.integers(len(sim.STARTS))))
    names = [*observe.SENSORS]
    seen, wanted, robots = [], [], []
    for side in (0, 1):
        s = Sensors(arena, names)
        s.reset(seed, side)
        robots.append((s, Brain(), Fighter(), weights is not None and rng.random() < share))
    last = [None, None]
    while arena.result is None and arena.time < 20:
        commands = []
        for k, (s, brain, teacher, network) in enumerate(robots):
            r = s.read()
            points = None
            if r["lidar_stamp"][0] != last[k]:
                last[k], points = r["lidar_stamp"][0], r["lidar_points"][:, :3]
                points = points[points.any(1)]
            x = brain.see(r)
            angles, _, _ = teacher.step(arena.time, r["motor_q"], r["motor_dq"], r["imu_rpy"], r["imu_gyroscope"], points)
            y = np.clip((angles - observe.STAND) / observe.REACH, -4, 4)
            seen.append(x), wanted.append(y)
            commands.append(clean_command(brain.command(think(weights, x) if network else y)))
        arena.step(commands)
    return np.array(seen, np.float32), np.array(wanted, np.float32)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--name", default="copy")
    p.add_argument("--passes", type=int, default=8)
    p.add_argument("--rounds", type=int, default=320, help="rounds per pass")
    p.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 4) * 2 // 3))
    args = p.parse_args()
    dev = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    out = Path("runs") / args.name
    out.mkdir(parents=True, exist_ok=True)
    actor, X, Y, weights, start = Actor().to(dev), [], [], None, time.time()
    with mp.get_context("spawn").Pool(args.workers) as pool:
        for n in range(args.passes):
            jobs = [(n * args.rounds + i, weights, min(1.0, 0.4 + 0.15 * n)) for i in range(args.rounds)]
            for x, y in pool.imap_unordered(play, jobs, chunksize=2):
                X.append(torch.tensor(x)), Y.append(torch.tensor(y))
            x, y = torch.cat(X).to(dev), torch.cat(Y).to(dev)
            if n == 0:
                actor.mean.copy_(x.mean(0)), actor.std.copy_(x.std(0).clamp(min=0.05))
            opt = torch.optim.Adam(actor.net.parameters(), 1e-3)
            steps = 2500
            for i in range(steps):
                opt.param_groups[0]["lr"] = 1e-3 * (1 - i / steps) + 1e-5
                pick = torch.randint(len(x), (4096,), device=dev)
                loss = nn.functional.smooth_l1_loss(actor(x[pick]), y[pick], beta=0.2)
                opt.zero_grad(), loss.backward(), opt.step()
            net = [m for m in actor.net if isinstance(m, nn.Linear)]
            weights = (actor.mean.cpu().numpy(), actor.std.cpu().numpy(),
                       [(m.weight.detach().cpu().numpy(), m.bias.detach().cpu().numpy()) for m in net])
            with torch.no_grad():
                off = (actor(x[-50000:]) - y[-50000:]).abs().mean().item() * observe.REACH
            print(f"{(time.time() - start) / 60:4.1f} min  pass {n + 1}: {len(x) / 1e6:.2f}M examples, "
                  f"differs from the teacher by {off:.3f} rad", flush=True)
            torch.save(dict(actor=actor.state_dict(), count=1e6), out / "last.pt")
    shutil.copytree(ENTRY, out / "entry", dirs_exist_ok=True, ignore=shutil.ignore_patterns("__pycache__", "*.onnx"))
    print(f"wrote {out / 'entry'}; largest difference between PyTorch and ONNX: "
          f"{export(copy.deepcopy(actor), out / 'entry/model.onnx'):.1e}")


if __name__ == "__main__":
    main()
