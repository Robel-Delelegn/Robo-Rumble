"""Command line: python -m sumo <command>. See README.md."""
import argparse
import datetime
import itertools
import os
import re
import sys
from pathlib import Path


def slug(text):
    return re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")[:24] or "entry"


def play(a, b, seed, out, view=None, say=print, isolated=True):
    from .match import play_match
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")[:-3]
    folder = Path(out) / f"{stamp}_{slug(Path(a).stem)}_vs_{slug(Path(b).stem)}"
    replay = play_match([a, b], seed, folder, view, say, isolated)
    replay.save(folder / "match.sumo")
    return replay, folder


def headline(replay):
    m = replay.meta
    names = [e["name"] for e in m["entries"]]
    end = "draw" if m["winner"] is None else f"{names[m['winner']]} wins"
    return f"{names[0]} {m['score'][0]} : {m['score'][1]} {names[1]}  ->  {end}"


def cmd_match(args):
    from .show import LiveView, export_video
    print(f"{args.a} (red) vs {args.b} (blue), seed {args.seed}")
    view = LiveView() if args.view else None
    try:
        replay, folder = play(args.a, args.b, args.seed, args.out, view, isolated=not args.no_sandbox)
    finally:
        if view:
            view.close()
    print(headline(replay))
    print(f"replay: {folder / 'match.sumo'}")
    if args.video:
        export_video(replay, folder / "match.mp4")
        print(f"video:  {folder / 'match.mp4'}")


def _job(job):
    replay, folder = play(*job, say=lambda *_: None)
    return job, replay.meta, headline(replay), str(folder)


def cmd_tournament(args):
    from concurrent.futures import ProcessPoolExecutor
    if len(args.entries) < 2:
        sys.exit("A tournament needs at least two entries.")
    out = Path(args.out) / ("tournament_" + datetime.datetime.now().strftime("%Y%m%d-%H%M%S"))
    jobs = []
    for n, (i, j) in enumerate(itertools.combinations(range(len(args.entries)), 2)):
        for k in range(args.matches):
            pair = (args.entries[i], args.entries[j])
            jobs.append((*(pair if k % 2 == 0 else pair[::-1]), args.seed + 1000 * n + k, out))
    table = {e: dict(points=0, won=0, drawn=0, lost=0, rounds=0) for e in args.entries}
    print(f"{len(jobs)} matches, {args.jobs} at a time")
    with ProcessPoolExecutor(args.jobs) as pool:
        for (a, b, seed, _), meta, line, folder in pool.map(_job, jobs):
            print(f"{line}   (seed {seed}, {Path(folder).name})")
            for k, e in enumerate((a, b)):
                row = table[e]
                row["rounds"] += meta["score"][k] - meta["score"][1 - k]
                key = "drawn" if meta["winner"] is None else "won" if meta["winner"] == k else "lost"
                row[key] += 1
                row["points"] += {"won": 3, "drawn": 1, "lost": 0}[key]
    lines = [f"{'entry':32}{'points':>7}{'won':>5}{'drawn':>6}{'lost':>5}{'rounds +/-':>11}"]
    for e, r in sorted(table.items(), key=lambda x: (-x[1]["points"], -x[1]["rounds"])):
        lines.append(f"{e[-31:]:32}{r['points']:7}{r['won']:5}{r['drawn']:6}{r['lost']:5}{r['rounds']:+11}")
    print("\n" + "\n".join(lines))
    (out / "standings.txt").write_text("\n".join(lines) + "\n")
    print(f"\nreplays and standings: {out}")


def cmd_verify(args):
    from .match import Replay, verify
    bad = 0
    for path in args.replays:
        try:
            problems, notes = verify(Replay.load(path))
        except Exception as e:
            problems, notes = [f"unreadable replay: {type(e).__name__}: {e}"], []
        for n in notes:
            print(f"  note: {n}")
        for p in problems:
            print(f"  PROBLEM: {p}")
        print(f"{'FAILED  ' if problems else 'VERIFIED'} {path}")
        bad += bool(problems)
    sys.exit(1 if bad else 0)


def cmd_video(args):
    from .match import Replay
    from .show import export_video
    out = args.out or str(Path(args.replay).with_suffix(".mp4"))
    export_video(Replay.load(args.replay), out)
    print(out)


def cmd_view(args):
    from .match import Replay
    from .show import view_replay
    view_replay(Replay.load(args.replay), args.speed)


def cmd_check(args):
    import tempfile
    from .entry import load_entry
    with tempfile.TemporaryDirectory() as tmp:
        e = load_entry(args.entry, Path(tmp) / "entry")
        print(f"{e.name} by {e.author} ({e.kind})")
    replay, folder = play(args.entry, str(Path(__file__).resolve().parent.parent / "entries/anchor"), 0, args.out)
    print(headline(replay))
    if any(r["forfeit"] and r["winner"] == 1 for r in replay.meta["rounds"]):
        print((folder / "log_A.txt").read_text(errors="replace")[-3000:])
        sys.exit("The entry crashed. Its output is above.")
    print("The entry loads and plays.")


def cmd_standard(args):
    from . import standard
    if args.action != "check":
        print("wrote", standard.draft() if args.action == "draft" else standard.declare())
    print(f"{standard.NAME} '{standard.require()['name']}' matches the code.")


def cmd_serve(args):
    from .web.server import serve
    serve(args)


def cmd_password(args):
    from .web.server import set_password
    set_password(args.name)


def main():
    p = argparse.ArgumentParser(prog="python -m sumo", description="Robot sumo")
    sub = p.add_subparsers(required=True)

    def add(name, fn, text, out=True):
        c = sub.add_parser(name, help=text, description=text)
        c.set_defaults(fn=fn)
        if out:
            c.add_argument("--out", default="matches", help="folder for replays")
        return c

    c = add("match", cmd_match, "play one match between two entries")
    c.add_argument("a"), c.add_argument("b")
    c.add_argument("--seed", type=int, default=0)
    c.add_argument("--view", action="store_true", help="watch live in a window")
    c.add_argument("--no-sandbox", action="store_true", help="run without isolation: only for code you trust")
    c.add_argument("--video", action="store_true", help="also write an MP4")
    c = add("tournament", cmd_tournament, "everyone plays everyone")
    c.add_argument("entries", nargs="+")
    c.add_argument("--matches", type=int, default=2, help="matches per pair")
    c.add_argument("--seed", type=int, default=0)
    c.add_argument("--jobs", type=int, default=max(1, min(6, (os.cpu_count() or 2) // 4)))
    c = add("verify", cmd_verify, "re-simulate replays and check the results", out=False)
    c.add_argument("replays", nargs="+")
    c = add("video", cmd_video, "turn a replay into an MP4", out=False)
    c.add_argument("replay"), c.add_argument("--out")
    c = add("view", cmd_view, "watch a replay in a window", out=False)
    c.add_argument("replay"), c.add_argument("--speed", type=float, default=1.0)
    c = add("check", cmd_check, "test that an entry loads and can play")
    c.add_argument("entry")
    c = add("standard", cmd_standard, "check the published standard, or declare a new version", out=False)
    c.add_argument("action", nargs="?", choices=["check", "draft", "declare"], default="check")
    c = add("serve", cmd_serve, "start the web platform", out=False)
    c.add_argument("--host"), c.add_argument("--port", type=int), c.add_argument("--data")
    c = add("password", cmd_password, "set a new password for someone who forgot theirs", out=False)
    c.add_argument("name")
    args = p.parse_args()
    # Must be set before mujoco is imported. EGL renders without a window.
    if getattr(args, "video", False) or args.fn is cmd_video:
        os.environ.setdefault("MUJOCO_GL", "egl")
    from .entry import EntryError
    from .sandbox import SandboxError
    from .standard import StandardError
    try:
        args.fn(args)
    except (SandboxError, StandardError) as e:
        sys.exit(f"Stopped: {e}")
    except EntryError as e:
        sys.exit(f"Entry rejected: {e}")


if __name__ == "__main__":
    main()
