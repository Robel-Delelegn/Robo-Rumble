"""Command line: ./play <command>. See README.md."""
import argparse
import datetime
import itertools
import os
import re
import secrets
import sys
from pathlib import Path


def slug(text):
    return re.sub(r"[^a-z0-9]+", "-", str(text).lower()).strip("-")[:24] or "fighter"


def new_folder(out, a, b):
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")[:-3]
    return Path(out) / f"{stamp}_{slug(a)}_vs_{slug(b)}"


def play(a, b, seed, out, say=print):
    from .match import play_match
    folder = new_folder(out, Path(a).stem, Path(b).stem)
    replay = play_match([a, b], seed, folder, say)
    replay.save(folder / "match.sumo")
    return replay, folder


def headline(replay):
    m = replay.meta
    names = [e["name"] for e in m["entries"]]
    end = "draw" if m["winner"] is None else f"{names[m['winner']]} wins"
    return f"{names[0]} {m['score'][0]} : {m['score'][1]} {names[1]}  ->  {end}"


def check(path, log=None):
    """Print the result of the official check. Returns True if the entry may compete."""
    from .entry import EntryError
    from .match import Crash, inspect
    try:
        info, notes = inspect(path, log)
    except (EntryError, Crash) as e:
        print(f"NOT OK  {e}" if isinstance(e, EntryError) else f"NOT OK  {path}: {e}")
        if log and Path(log).exists() and Path(log).stat().st_size:
            print(f"        what it printed: {log}")
        return False
    print(f"OK      {path}")
    team = f", team {info['team']}" if "team" in info else ""
    print(f"        {info['robot_name']} by {info['competitor']}{team}, {info['size'] / 2**20:.1f} MB")
    print(f"        listens to {', '.join(info['listening']) or 'nothing'}")
    print(f"        ready after {info['start_s']:.1f} s; answers in {info['ms_typical']:.1f} ms, "
          f"slowest {info['ms_worst']:.1f} ms (limit 100 ms)")
    for n in notes:
        print(f"        WARNING: {n}")
    return True


def cmd_check(args):
    Path("matches").mkdir(exist_ok=True)
    logs = [Path("matches") / f"check_{slug(Path(p).stem)}.txt" for p in args.entries]
    if not all([check(p, log) for p, log in zip(args.entries, logs)]):
        sys.exit(1)


def cmd_pack(args):
    from .entry import pack, read_yaml, YAML
    folder = Path(args.folder)
    if not (folder / YAML).is_file():
        sys.exit(f"{folder} has no {YAML}")
    name = slug(read_yaml((folder / YAML).read_bytes())["robot_name"])
    target, n = Path(args.out) / f"{name}.zip", 1
    while target.exists():
        n += 1
        target = Path(args.out) / f"{name}-{n}.zip"
    target.parent.mkdir(parents=True, exist_ok=True)
    pack(folder, target)
    if not check(target):
        target.unlink()
        sys.exit("No ZIP was written: fix the entry first.")
    print(f"wrote   {target}")


def cmd_fight(args):
    from . import standard
    from .window import Show
    print(f"{standard.NAME} {standard.require()['name']}")
    if not all([check(p) for p in (args.a, args.b)]):
        sys.exit("The fight did not start: fix the file marked NOT OK.")
    seed = secrets.randbelow(2**31) if args.seed is None else args.seed
    folder = new_folder(args.out, Path(args.a).stem, Path(args.b).stem)
    show = Show()
    replay = show.fight([args.a, args.b], seed, folder, window=not args.no_window)
    if replay is None:
        sys.exit("The window was closed before the fight started.")
    print(headline(replay))
    print(f"replay: {folder / 'match.sumo'}")
    if args.video:
        print("making the video ...")
        print(f"video:  {show.video(folder / 'match.mp4')}")
    show.close()


def cmd_match(args):
    replay, folder = play(args.a, args.b, args.seed, args.out)
    print(headline(replay))
    print(f"replay: {folder / 'match.sumo'}")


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
            level, problems, notes = verify(Replay.load(path))
        except Exception as e:
            level, problems, notes = "FAILED", [f"unreadable replay: {type(e).__name__}: {e}"], []
        print(f"{level:12} {path}")
        for text in [*(f"note: {n}" for n in notes), *(f"PROBLEM: {p}" for p in problems)]:
            print(f"             {text}")
        bad += level == "FAILED"
    sys.exit(1 if bad else 0)


def cmd_watch(args):
    from .match import Replay
    from .window import Show
    show = Show()
    show.replay(Replay.load(args.replay))
    show.close()


def cmd_video(args):
    from .match import Replay
    from .window import Show
    show = Show()
    show.replay(Replay.load(args.replay), window=False)
    print(show.video(args.out or Path(args.replay).with_suffix(".mp4")))
    show.close()


def cmd_standard(args):
    from . import standard
    if args.action != "check":
        print("wrote", standard.update() if args.action == "update" else standard.declare())
    print(f"{standard.NAME} {standard.require()['name']} matches the code.")


def main():
    p = argparse.ArgumentParser(prog="./play", description="Robo-Rumble: robot sumo with ROS 2")
    sub = p.add_subparsers(required=True, metavar="command")

    def add(name, fn, text, out=False):
        c = sub.add_parser(name, help=text, description=text)
        c.set_defaults(fn=fn)
        if out:
            c.add_argument("--out", default="matches", help="folder for results")
        return c

    c = add("fight", cmd_fight, "the competition: two entries, five rounds, in a window", True)
    c.add_argument("a", help="first entry, a folder or ZIP"), c.add_argument("b", help="second entry")
    c.add_argument("--seed", type=int, help="repeat the same small start variations (default: random)")
    c.add_argument("--video", action="store_true", help="also save an MP4")
    c.add_argument("--no-window", action="store_true", help="only compute the result")
    c = add("check", cmd_check, "test whether an entry may compete")
    c.add_argument("entries", nargs="+", help="folders or ZIPs")
    c = add("pack", cmd_pack, "make the ZIP you send in, and check it")
    c.add_argument("folder"), c.add_argument("--out", default=".")
    c = add("watch", cmd_watch, "watch a saved fight again")
    c.add_argument("replay")
    c = add("video", cmd_video, "turn a saved fight into an MP4")
    c.add_argument("replay"), c.add_argument("--out")
    c = add("verify", cmd_verify, "compute saved fights again and compare the results")
    c.add_argument("replays", nargs="+")
    c = add("match", cmd_match, "a quick match without a window", True)
    c.add_argument("a"), c.add_argument("b")
    c.add_argument("--seed", type=int, default=0)
    c = add("tournament", cmd_tournament, "everyone against everyone, without a window", True)
    c.add_argument("entries", nargs="+", help="folders or ZIPs")
    c.add_argument("--matches", type=int, default=2, help="matches per pair")
    c.add_argument("--seed", type=int, default=0)
    c.add_argument("--jobs", type=int, default=max(1, min(6, (os.cpu_count() or 2) // 4)))
    c = add("standard", cmd_standard, "check that the code still matches the published standard")
    c.add_argument("action", nargs="?", choices=["check", "update", "declare"], default="check")
    c = add("test", None, "run the tests; further words go to pytest")
    if sys.argv[1:2] == ["test"]:
        os.environ["PYTEST_DISABLE_PLUGIN_AUTOLOAD"] = "1"      # ROS 2 brings plugins that need more packages
        import pytest
        words = sys.argv[2:]
        if not any(Path(w.split("::")[0]).exists() for w in words):
            words.append(str(Path(__file__).resolve().parent.parent / "tests"))
        sys.exit(pytest.main(["-p", "xdist", *words]))
    args = p.parse_args()
    from .entry import EntryError
    from .ros import RosError
    from .standard import StandardError
    try:
        args.fn(args)
    except EntryError as e:
        sys.exit(f"Entry rejected: {e}")
    except (RosError, StandardError) as e:
        sys.exit(f"Stopped: {e}")
    except KeyboardInterrupt:
        sys.exit("\nStopped.")


if __name__ == "__main__":
    main()
