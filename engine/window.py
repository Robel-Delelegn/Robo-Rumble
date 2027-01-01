"""The match window: a page shown by a browser on this computer, fed by a tiny server that
listens on 127.0.0.1 only, on a random port and behind a random address. The same page draws
the frames for the MP4."""
import gzip
import http.server
import json
import mimetypes
import secrets
import shutil
import struct
import subprocess
import tempfile
import threading
import time
import webbrowser
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import numpy as np

from sumo import sim
from . import match, recording, sound, standard
from .entry import labels, load_entry
from sumo.robot import ROBOT

WEB = Path(__file__).resolve().parent / "web"
INTRO, FINAL = 5.0, 10.0
# Before each round: title card, then 3-2-1. The fight starts at LEAD.
CARD, BEAT = 1.6, 0.8
LEAD, TAIL = CARD + 3 * BEAT, 4.2
FPS = 30


def find_chrome():
    for name in ("google-chrome", "google-chrome-stable", "chromium", "chromium-browser", "microsoft-edge",
                 "brave-browser"):
        if shutil.which(name):
            return shutil.which(name)
    return None


class Closed(Exception):
    """The window was closed before Start."""


class Show:
    def __init__(self):
        self.key = secrets.token_urlsafe(16)
        self.rounds, self.sounds, self.ready = {}, {}, threading.Condition()
        self.info, self.error, self.scene = {}, None, None
        self.lines, self.connected = [], False      # the connection check, one line per robot
        self.started, self.seen, self.ffmpeg, self.next_frame = threading.Event(), 0.0, None, 0
        self.frames_done = threading.Event()
        show = self

        class Handler(http.server.BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *_):
                pass

            def do_GET(self):
                show.handle(self, "GET")

            def do_POST(self):
                show.handle(self, "POST")

        self.server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.browser = self.profile = None

    # --- what the page asks for

    def handle(self, h, method):
        def send(code, body=b"", kind="application/octet-stream", zipped=False):
            h.send_response(code)
            h.send_header("Content-Type", kind)
            h.send_header("Content-Length", str(len(body)))
            h.send_header("Cache-Control", "no-store")
            h.send_header("X-Content-Type-Options", "nosniff")
            h.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' blob: data:; "
                          "style-src 'self' 'unsafe-inline'; frame-ancestors 'none'")
            if zipped:
                h.send_header("Content-Encoding", "gzip")
            h.end_headers()
            h.wfile.write(body)
        try:
            url = urlparse(h.path)
            parts = url.path.split("/")
            size = min(int(h.headers.get("Content-Length") or 0), 20_000_000)
            body = h.rfile.read(size) if method == "POST" else b""
            if h.headers.get("Host") != f"127.0.0.1:{self.port}" or not secrets.compare_digest(parts[1], self.key):
                return send(404)
            self.seen = time.monotonic()
            what = "/".join(parts[2:])
            if method == "POST":
                if what == "start":
                    self.started.set()
                elif what == "frame":
                    self.frame(int(parse_qs(url.query)["i"][0]), body)
                elif what == "frames-done":
                    self.frames_done.set()
                return send(200)
            if what == "info":
                return send(200, json.dumps(self.info).encode(), "application/json")
            if what == "opening":
                return send(200, recording.opening(match.round_seed(self.info["seed"], 0)), zipped=True)
            if what == "status":
                return send(200, json.dumps(dict(lines=self.lines, ready=self.connected, error=self.error)).encode(),
                            "application/json")
            if what == "scene":
                if self.scene is None:
                    self.scene = recording.scene()
                return send(200, self.scene, zipped=True)
            if what.startswith("round/") or what.startswith("sound/"):
                store = self.rounds if what.startswith("round/") else self.sounds
                name = what.split("/")[1]
                with self.ready:
                    self.ready.wait_for(lambda: name in store or self.error, timeout=25)
                if name in store:
                    return send(200, store[name], "audio/wav" if store is self.sounds else "application/octet-stream",
                                zipped=store is self.rounds)
                return send(500, self.error.encode()) if self.error else send(503)
            path = (WEB / (what or "index.html")).resolve()
            if WEB in path.parents and path.is_file():
                kind = "text/javascript" if path.suffix == ".js" else mimetypes.guess_type(path)[0]
                return send(200, path.read_bytes(), kind or "application/octet-stream")
            send(404)
        except (BrokenPipeError, ConnectionResetError):
            pass

    # --- preparing the match for the page

    def describe(self, shown, meta_seed, mode):
        self.info = dict(names=[x["name"] for x in shown], people=[x["competitor"] + (f", {x['team']}" if x["team"] else "") for x in shown],
                         colors=[x["color"] for x in shown], text=[x["text_color"] for x in shown],
                         limit=sim.RULES["round_seconds"], mode=mode, standard=standard.latest()[0], robot=ROBOT.name,
                         seed=meta_seed, rounds=match.ROUNDS, intro=INTRO, final=FINAL, lead=LEAD, tail=TAIL,
                         card=CARD, beat=BEAT, fps=FPS)

    def add_round(self, replay, index, strict=True):
        """Record one finished round and its sound, and hand it to the page."""
        meta = replay.meta
        r = meta["rounds"][index]
        played = meta["rounds"][:index + 1]
        packed, ok = recording.record_round(replay, index)
        if strict and not ok:
            raise RuntimeError(f"round {index + 1} could not be reproduced from its recording")
        raw = gzip.decompress(packed)
        n = struct.unpack("<I", raw[:4])[0]
        head = json.loads(raw[4:4 + n])
        data = {a["name"]: np.frombuffer(raw, np.float32, int(np.prod(a["shape"])), 4 + n + a["offset"])
                .reshape(a["shape"]) for a in head["arrays"]}
        base = [0, data["poses"].shape[1] // 2]
        out = np.linalg.norm(data["poses"][:, base, :2], axis=2).max(1)
        beeps = [(CARD + BEAT * k, 620) for k in range(3)] + [(LEAD, 1240)]
        late = [LEAD + sim.RULES["round_seconds"] - k for k in range(10, 0, -1)]
        late = [(t, 880) for t in late if t < LEAD + r["steps"] * sim.CONTROL_DT]
        self.sounds[f"{index}.wav"] = sound.round_track(
            data["sounds"], head["channels"], r["steps"], sim.CONTROL_DT, LEAD, TAIL, beeps, late, r["winner"], sim.RULES["ring_radius"] - out,
            seed=index + 10)
        more = match._undecided(played)
        if meta["rounds"][index]["forfeit"] and all(meta["rounds"][index]["private_errors"]):
            more = False
        head.update(index=index, winner=r["winner"], reason=r["reason"], start=r["start"], from_centre=r["from_centre"], sudden=r["sudden_death"],
                    score=match._score(played), more=more, match_winner=None if more else match._match_winner(played),
                    seconds=r["steps"] * sim.CONTROL_DT)
        text = json.dumps(head).encode()
        text += b" " * (-len(text) % 4)
        if not more:
            self.sounds["final.wav"] = sound.final_track(FINAL, head["match_winner"] is None)
        with self.ready:
            self.rounds[str(index)] = gzip.compress(struct.pack("<I", len(text)) + text + raw[4 + n:], 1)
            self.ready.notify_all()

    # --- windows

    def url(self, extra=""):
        return f"http://127.0.0.1:{self.port}/{self.key}/{extra}"

    def open(self):
        chrome = find_chrome()
        self.seen = time.monotonic()
        if chrome:
            self.profile = tempfile.TemporaryDirectory(prefix="robo_rumble_", ignore_cleanup_errors=True)
            self.browser = subprocess.Popen(
                [chrome, f"--app={self.url()}", f"--user-data-dir={self.profile.name}", "--no-first-run",
                 "--no-default-browser-check", "--window-size=1600,900", "--disable-background-timer-throttling"],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        else:
            webbrowser.open(self.url())
        print("The match window is open. Close it when you are done.")

    def is_open(self):
        if self.browser:
            return self.browser.poll() is None
        return time.monotonic() - self.seen < 15        # the page calls in every 2 seconds

    def wait_closed(self):
        while self.is_open():
            time.sleep(0.2)

    def close(self):
        if self.browser and self.browser.poll() is None:
            self.browser.terminate()
            self.browser.wait(10)
        self.server.shutdown()
        self.server.server_close()
        if self.profile:
            self.profile.cleanup()

    # --- the three uses

    def fight(self, sources, seed, folder, window=True):
        """Open the window, connect both programs, wait for Start, play. Returns the replay, or None if the
        window was closed before."""
        with tempfile.TemporaryDirectory(prefix="robo_rumble_") as tmp:
            shown = labels(*(load_entry(s, Path(tmp) / str(k)) for k, s in enumerate(sources)))
        self.describe(shown, seed, "fight")
        self.sounds["intro.wav"] = sound.intro_track(INTRO)
        if window:
            self.open()

        def connected(k, line, ok):
            self.lines = [*self.lines, dict(text=line, ok=ok)]
            if window:
                print(line)

        def before():
            self.connected = True
            while window and not self.started.wait(0.2):
                if not self.is_open():
                    raise Closed

        try:
            replay = match.play_match(sources, seed, folder, say=(lambda *_: None) if window else print,
                                      on_round=self.add_round, before=before, connected=connected)
        except Closed:
            return None
        except Exception as e:
            with self.ready:
                self.error = "The match does not start." if isinstance(e, match.NotConnected) else f"The match had to stop: {e}"
                self.ready.notify_all()
            if window:
                print("The match does not start. Close the window, fix the entry and try again."
                      if isinstance(e, match.NotConnected) else self.error)
                self.wait_closed()
            raise
        replay.save(folder / "match.sumo")
        for k, e in enumerate(replay.meta["rounds"][-1]["private_errors"]):
            if e:
                print(f"{shown[k]['name']} is out: {e}")
        if window:
            self.wait_closed()
        return replay

    def replay(self, replay, window=True):
        if replay.meta.get("format") != match.FORMAT:
            raise SystemExit("This replay was recorded by an older version and cannot be shown.")
        self.describe(replay.meta["entries"], replay.meta["seed"], "replay")
        self.sounds["intro.wav"] = sound.intro_track(INTRO)
        if window:
            self.open()                 # the rounds follow while it is loading
        cut, problems = replay.meta["rounds"], []
        checking = threading.Thread(target=lambda: problems.append(match.verify(replay)))
        checking.start()
        for i in range(len(cut)):
            self.add_round(match.Replay(dict(replay.meta, rounds=cut[:i + 1]), replay.actions), i, strict=False)
        checking.join()
        level, bad, notes = problems[0] if problems else ("FAILED", ["it could not be computed again"], [])
        if level != "EXACT":
            print(f"{level}: " + "; ".join(bad + notes))
        if bad:
            with self.ready:
                self.error = "This recording is damaged or was changed: " + "; ".join(bad)
                self.ready.notify_all()
            if not window:
                raise SystemExit(self.error)
        if window:
            self.wait_closed()

    # --- MP4

    def frame(self, index, jpeg):
        with self.ready:
            self.ready.wait_for(lambda: self.next_frame == index, timeout=30)
            self.ffmpeg.stdin.write(jpeg)
            self.next_frame += 1
            self.ready.notify_all()

    def video(self, path):
        """Let an invisible browser draw every frame, then add the sound."""
        chrome, path = find_chrome(), Path(path)
        if not chrome:
            raise SystemExit("Making a video needs Google Chrome or Chromium.")
        if not shutil.which("ffmpeg"):
            raise SystemExit("Making a video needs ffmpeg (sudo apt install ffmpeg).")
        self.info["mode"] = "video"
        self.next_frame = 0
        self.frames_done.clear()
        with tempfile.TemporaryDirectory(prefix="robo_rumble_", ignore_cleanup_errors=True) as tmp:
            tmp = Path(tmp)
            order = ["intro.wav", *(f"{i}.wav" for i in range(len(self.rounds))), "final.wav"]
            # Every part lasts a whole number of frames, exactly as the page draws it.
            pcm = b""
            for name in order:
                data = self.sounds[name][44:]
                frames = round(len(data) / 4 / sound.RATE * FPS)
                want = frames * sound.RATE // FPS * 4
                pcm += data[:want].ljust(want, b"\0")
            (tmp / "sound.raw").write_bytes(pcm)
            self.ffmpeg = subprocess.Popen(
                ["ffmpeg", "-y", "-loglevel", "error", "-f", "mjpeg", "-framerate", str(FPS), "-i", "-",
                 "-f", "s16le", "-ar", str(sound.RATE), "-ac", "2", "-i", str(tmp / "sound.raw"),
                 "-c:v", "libx264", "-preset", "veryfast", "-crf", "21", "-pix_fmt", "yuv420p",
                 "-c:a", "aac", "-b:a", "160k", "-shortest", "-movflags", "+faststart", str(path)], stdin=subprocess.PIPE)
            browser = subprocess.Popen(
                [chrome, "--headless=new", f"--user-data-dir={tmp / 'profile'}", "--no-first-run", "--mute-audio",
                 "--window-size=1920,1080", "--hide-scrollbars", "--enable-gpu", "--use-angle=gl-egl",
                 "--ignore-gpu-blocklist", self.url()], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                last, moved = -1, time.monotonic()
                while not self.frames_done.wait(0.5):
                    if self.next_frame != last:
                        last, moved = self.next_frame, time.monotonic()
                    if browser.poll() is not None or self.ffmpeg.poll() is not None or time.monotonic() - moved > 60:
                        raise SystemExit("The video could not be drawn: the browser or ffmpeg stopped.")
            finally:
                try:
                    self.ffmpeg.stdin.close()
                except BrokenPipeError:
                    pass
                code = self.ffmpeg.wait()
                browser.terminate()
                browser.wait(10)
        if code:
            raise SystemExit("ffmpeg could not write the video.")
        return path
