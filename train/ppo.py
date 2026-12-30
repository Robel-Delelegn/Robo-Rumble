"""Example training with PPO and self-play. A starting point, not a finished recipe.

  .venv/bin/python train/ppo.py --minutes 30 --name first
  .venv/bin/python train/ppo.py --minutes 60 --name second --resume runs/first/last.pt

Writes runs/<name>/last.pt and runs/<name>/entry, a copy of examples/learned with your model in it.
The network only gets sensor readings; the critic, which is not part of the entry, gets exact values.
"""
import argparse
import copy
import os
import shutil
import sys
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from policy import ENTRY, Actor, Brain, export, observe  # noqa: E402
from sumo.env import VecSumo  # noqa: E402
from sumo.kit import OBS_SIZE as TRUTH  # noqa: E402

GAMMA, LAMBDA, CLIP, EPOCHS, BATCHES, STEPS = 0.99, 0.95, 0.2, 4, 8, 32


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--name", default="fighter")
    p.add_argument("--minutes", type=float, default=20)
    p.add_argument("--fights", type=int, default=768)
    p.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 4) * 2 // 3))
    p.add_argument("--resume", help="last.pt of an earlier run, or of train/imitate.py")
    p.add_argument("--entropy", type=float, default=0.001, help="how much trying new things is rewarded")
    p.add_argument("--opponents", default="statue=1,bulldozer=2,flanker=1,anchor=2,shovel=2,self=4",
                   help="share of fights per opponent")
    p.add_argument("--seed", type=int, default=0)
    args = p.parse_args()
    torch.manual_seed(args.seed)
    dev = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    out = Path("runs") / args.name
    out.mkdir(parents=True, exist_ok=True)
    opponents = {k: float(v) for k, v in (x.split("=") for x in args.opponents.split(","))}
    env = VecSumo(Brain, observe.SENSORS, observe.SIZE, 12, args.fights, args.workers, opponents, args.seed)
    me = env.names.index("self") if "self" in env.names else -1

    actor = Actor().to(dev)
    critic = nn.Sequential(nn.LayerNorm(TRUTH + observe.SIZE), nn.Linear(TRUTH + observe.SIZE, 256), nn.ELU(), nn.Linear(256, 256), nn.ELU(), nn.Linear(256, 1)).to(dev)
    log_std = nn.Parameter(torch.full((12,), -0.5, device=dev))
    params = [*actor.net.parameters(), *critic.parameters(), log_std]
    opt = torch.optim.Adam(params, lr=5e-4)
    count, learning_from, turn = 1e-4, 0, 0
    if args.resume:
        saved = torch.load(args.resume, map_location=dev, weights_only=True)
        actor.load_state_dict(saved["actor"])
        if "critic" in saved:
            critic.load_state_dict(saved["critic"]), log_std.data.copy_(saved["log_std"])
        else:                       # from imitate.py: small changes only, and first let the critic learn
            log_std.data.fill_(-1.6)
            learning_from = 40
        count = saved["count"]
    older = copy.deepcopy(actor)        # the self-play opponent: an earlier version of us
    lr, start, total, stats = 5e-4, time.time(), 0, {n: [0, 0, 0] for n in env.names}
    obs, truth = (torch.tensor(x.copy(), device=dev) for x in (env.obs, env.truth))

    def value_of(o, t):
        return critic(torch.cat([((o - actor.mean) / actor.std).clamp(-8, 8), t], -1))[:, 0]

    E, shown, saved_at, renewed = args.fights, 0.0, 0.0, 0.0

    def save():
        torch.save(dict(actor=actor.state_dict(), critic=critic.state_dict(), log_std=log_std.data, count=count),
                   out / "last.pt")

    while time.time() - start < args.minutes * 60:
        O, T, A, R, D, L, V = [], [], [], [], [], [], []
        with torch.no_grad():
            flat = obs[:, 0]
            # Running mean and spread of the observations; becomes part of the model.
            n = len(flat)
            delta, total_n = flat.mean(0) - actor.mean, count + n
            var = (actor.std ** 2 * count + flat.var(0) * n + delta ** 2 * count * n / total_n) / total_n
            actor.mean += delta * n / total_n
            actor.std.copy_(var.sqrt().clamp(min=0.05))
            count = min(total_n, 5e6)
            for _ in range(STEPS):
                mine = obs[:, 0]
                mean = actor(mine)
                raw = mean + log_std.exp() * torch.randn_like(mean)
                both = torch.stack([raw, older(obs[:, 1])], 1)
                O.append(mine), T.append(truth[:, 0]), A.append(raw), V.append(value_of(mine, truth[:, 0]))
                L.append(torch.distributions.Normal(mean, log_std.exp()).log_prob(raw).sum(-1))
                kind = env.kind.copy()
                new, exact, r, done, won = env.step(both.cpu().numpy())
                obs, truth = torch.tensor(new, device=dev), torch.tensor(exact, device=dev)
                R.append(torch.tensor(r[:, 0], device=dev)), D.append(torch.tensor(done, device=dev).float())
                for e in np.flatnonzero(done):
                    s = stats[env.names[kind[e]]]
                    s[0] += won[e] > 0
                    s[1] += won[e] < 0
                    s[2] += 1
            total += STEPS * E
            nxt, gae, adv = value_of(obs[:, 0], truth[:, 0]), 0, []
            for t in reversed(range(STEPS)):
                after = V[t + 1] if t + 1 < STEPS else nxt
                gae = R[t] + GAMMA * after * (1 - D[t]) - V[t] + GAMMA * LAMBDA * (1 - D[t]) * gae
                adv.insert(0, gae)
        O, T, A, L, V, adv = map(torch.cat, (O, T, A, L, V, adv))
        ret = adv + V
        adv = (adv - adv.mean()) / (adv.std() + 1e-8)
        for _ in range(EPOCHS):
            for i in torch.randperm(len(O), device=dev).chunk(BATCHES):
                dist = torch.distributions.Normal(actor(O[i]), log_std.exp())
                logp = dist.log_prob(A[i]).sum(-1)
                ratio = (logp - L[i]).exp()
                gain = torch.min(ratio * adv[i], ratio.clamp(1 - CLIP, 1 + CLIP) * adv[i]).mean()
                value = (value_of(O[i], T[i]) - ret[i]).square().mean()
                loss = 0.5 * value
                if turn >= learning_from:
                    loss = loss - gain - args.entropy * dist.entropy().sum(-1).mean()
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(params, 1.0)
                opt.step()
            with torch.no_grad():
                kl = (L[i] - logp).mean().item()
        turn += 1
        # Keep the updates at a sensible size.
        lr = lr if turn <= learning_from else max(1e-5, lr / 1.3) if kl > 0.02 else min(1e-3, lr * 1.1) if kl < 0.007 else lr
        opt.param_groups[0]["lr"] = lr
        with torch.no_grad():
            log_std.clamp_(-2.5, 0.0)
        now = time.time() - start
        if now - renewed > 60:
            older.load_state_dict(actor.state_dict())
            renewed = now
        if now - shown > 20:
            shown = now
            rates = "  ".join(f"{n} {s[0] / max(s[2], 1):.0%}" for n, s in stats.items())
            print(f"{now / 60:5.1f} min  {total / 1e6:6.1f}M steps  reward/step {torch.stack(R).mean():+.3f}  "
                  f"noise {log_std.exp().mean():.2f}  lr {lr:.0e}  won: {rates}", flush=True)
            stats = {n: [0, 0, 0] for n in env.names}
        if now - saved_at > 60:
            saved_at = now
            save()
    env.close()
    save()
    entry = out / "entry"
    shutil.copytree(ENTRY, entry, dirs_exist_ok=True, ignore=shutil.ignore_patterns("__pycache__", "*.onnx"))
    worst = export(copy.deepcopy(actor), entry / "model.onnx")
    print(f"wrote {entry}; largest difference between PyTorch and ONNX: {worst:.1e}")


if __name__ == "__main__":
    main()
