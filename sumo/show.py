"""Watching: MP4 export and a live window. Both re-simulate a replay file."""
import math
import shutil
import subprocess
import time

import mujoco
import numpy as np

from . import sim


def draw_ring(scene, radius, start):
    """Red line at the current legal radius, appended to a scene's extra geoms."""
    n, i = 72, start
    z = sim.RULES["ring_height"] + 0.004
    size = np.array([math.pi * radius / n + 0.004, 0.018, 0.004])
    for k in range(n):
        if i >= scene.maxgeom or radius < 0.02:
            break
        a = 2 * math.pi * k / n
        c, s = math.cos(a), math.sin(a)
        # Box with its long side along the circle.
        mat = np.array([-s, -c, 0, c, -s, 0, 0, 0, 1.0])
        mujoco.mjv_initGeom(scene.geoms[i], mujoco.mjtGeom.mjGEOM_BOX, size,
                            np.array([radius * c, radius * s, z]), mat,
                            np.array([0.9, 0.1, 0.1, 1], np.float32))
        i += 1
    scene.ngeom = i


def pose(model, data, arena, swap):
    """Copy the robots over. Entry A is always the red robot, whichever side it is on."""
    half = model.nq // 2
    q = arena.data.qpos
    data.qpos[:] = np.concatenate([q[half:], q[:half]]) if swap else q
    mujoco.mj_forward(model, data)


def camera():
    cam = mujoco.MjvCamera()
    cam.lookat[:] = 0, 0, 0.25
    cam.distance, cam.azimuth, cam.elevation = 4.6, 90, -28
    return cam


def _round_states(replay, index):
    """(arena, step number) after every control step of one recorded round."""
    from .match import replay_round
    yield from replay_round(replay, index)


def _font(size):
    from PIL import ImageFont
    return ImageFont.load_default(size)


def _hud(img, replay, index, score, clock, radius, banner):
    from PIL import ImageDraw
    d = ImageDraw.Draw(img, "RGBA")
    w, h = img.size
    u = h / 720
    names = [e["name"][:22] for e in replay.meta["entries"]]
    big, small = _font(int(30 * u)), _font(int(19 * u))
    d.rectangle([0, 0, w, 58 * u], fill=(15, 17, 22, 215))
    for k, x, anchor in ((0, 24 * u, "lm"), (1, w - 24 * u, "rm")):
        color = tuple(int(255 * min(1, c * 1.15 + 0.1)) for c in sim.COLORS[k][:3])
        d.text((x, 29 * u), names[k], fill=color, font=big, anchor=anchor)
    d.text((w / 2, 29 * u), f"{score[0]}  :  {score[1]}", fill="white", font=big, anchor="mm")
    d.text((w / 2, 78 * u), f"{r_title(replay, index)}   {clock:4.1f} s   ring {radius:.2f} m",
           fill="white", font=small, anchor="mm", stroke_width=1, stroke_fill=(0, 0, 0))
    if banner:
        d.rectangle([0, h - 84 * u, w, h - 28 * u], fill=(15, 17, 22, 215))
        d.text((w / 2, h - 56 * u), banner, fill="white", font=big, anchor="mm")


def r_title(replay, index):
    r = replay.meta["rounds"][index]
    return "Sudden death" if r["sudden_death"] else f"Round {index + 1}, {r['start'].lower()}"


def _banner(replay, r):
    if r["winner"] is None:
        return f"Draw ({r['reason']})"
    return f"{replay.meta['entries'][r['winner']]['name']} wins the round ({r['reason']})"


def export_video(replay, path, width=1280, height=720, fps=25):
    from PIL import Image
    if not shutil.which("ffmpeg"):
        raise SystemExit("ffmpeg is needed for MP4 export and was not found.")
    every = round(1 / sim.CONTROL_DT / fps)
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{width}x{height}", "-r", str(fps), "-i", "-", "-an", "-c:v", "libx264",
           "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)]
    ff = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    model = sim.build_model(True)
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height, width)
    score = [0, 0]
    cam = camera()
    try:
        for index, r in enumerate(replay.meta["rounds"]):

            def frame(arena, banner=""):
                pose(model, data, arena, r["sides"][0] == 1)
                renderer.update_scene(data, cam)
                draw_ring(renderer.scene, sim.ring_radius(arena.time), renderer.scene.ngeom)
                img = Image.fromarray(renderer.render())
                _hud(img, replay, index, score, arena.time, sim.ring_radius(arena.time), banner)
                ff.stdin.write(img.tobytes())

            for arena, step in _round_states(replay, index):
                if step % every == 0:
                    frame(arena)
            if r["winner"] is not None:
                score[r["winner"]] += 1
            for _ in range(int(1.6 * fps)):
                frame(arena, _banner(replay, r))
    finally:
        ff.stdin.close()
        code = ff.wait()
        renderer.close()
    if code:
        raise SystemExit(f"ffmpeg failed with code {code}")


class LiveView:
    """A window that shows arenas at real-time speed. Close it to carry on without it."""

    def __init__(self, speed=1.0):
        self.speed, self.window, self.next = speed, None, 0.0

    def show(self, arena, swap, title):
        """Returns False once the window has been closed."""
        if self.window is None:
            from mujoco import viewer
            self.model = sim.build_model(True)
            self.data = mujoco.MjData(self.model)
            self.window = viewer.launch_passive(
                self.model, self.data, show_left_ui=False, show_right_ui=False)
            c = camera()
            self.window.cam.lookat[:] = c.lookat
            self.window.cam.distance = c.distance
            self.window.cam.azimuth, self.window.cam.elevation = c.azimuth, c.elevation
        if not self.window.is_running():
            return False
        with self.window.lock():
            pose(self.model, self.data, arena, swap)
            draw_ring(self.window.user_scn, sim.ring_radius(arena.time), 0)
        self.window.set_texts((mujoco.mjtFontScale.mjFONTSCALE_200, mujoco.mjtGridPos.mjGRID_TOP,
                               f"{title}   {arena.time:4.1f} s", ""))
        self.window.sync()
        # Keep real-time pace, without racing to catch up after a pause.
        now = time.monotonic()
        self.next = max(self.next + sim.CONTROL_DT / self.speed, now - 0.1)
        time.sleep(max(0.0, self.next - now))
        return True

    def close(self):
        if self.window is not None:
            self.window.close()
            time.sleep(0.5)     # let the window's own thread finish


def view_replay(replay, speed=1.0):
    names = [e["name"] for e in replay.meta["entries"]]
    view, score = LiveView(speed), [0, 0]
    try:
        for index, r in enumerate(replay.meta["rounds"]):
            for arena, _ in _round_states(replay, index):
                title = f"{names[0]} (red) {score[0]} : {score[1]} {names[1]} (blue)   round {index + 1}"
                if not view.show(arena, r["sides"][0] == 1, title):
                    return
            print(f"Round {index + 1}: {_banner(replay, r)}")
            if r["winner"] is not None:
                score[r["winner"]] += 1
            time.sleep(1.5)
    finally:
        view.close()
