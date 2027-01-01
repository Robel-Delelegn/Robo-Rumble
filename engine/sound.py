"""The sound of a match, made from scratch: no recordings, so nothing to license.

Footsteps, impacts and falls are triggered and scaled by the contact forces (N) from the
physics; motor sound follows the joint speeds; the crowd reacts to impacts and close calls.
"""
import io
import wave

import numpy as np

RATE = 44100


def _noise(rng, n, low, high, slope=0.0):
    """Noise between two frequencies (Hz); slope < 0 makes it darker."""
    f = np.fft.rfftfreq(n, 1 / RATE)
    shape = 1 / (1 + (low / np.maximum(f, 1)) ** 4) / (1 + (f / high) ** 4) * np.maximum(f, 20) ** slope
    x = np.fft.irfft(np.fft.rfft(rng.normal(size=n)) * shape, n)
    return x / (np.abs(x).max() + 1e-9)


def _t(seconds):
    return np.arange(int(seconds * RATE)) / RATE


class Track:
    def __init__(self, seconds, seed=0):
        self.n = int(seconds * RATE)
        self.dry, self.room = np.zeros((2, self.n)), np.zeros((2, self.n))
        self.rng = np.random.default_rng(seed)

    def add(self, sound, at, gain=1.0, pan=0.0, room=0.3):
        i = int(at * RATE)
        if i >= self.n or i < 0:
            return
        sound = sound[:self.n - i]
        for ch, side in ((0, -1), (1, 1)):
            part = sound * gain * np.sqrt(np.clip(0.5 + side * pan / 2, 0, 1)) * 1.41
            self.dry[ch, i:i + len(sound)] += part
            self.room[ch, i:i + len(sound)] += part * room

    def crowd(self, excitement):
        """A hall of people. excitement: one value per 1/50 s, about 0 to 1."""
        x = np.interp(np.arange(self.n) / RATE, np.arange(len(excitement)) / 50, excitement)
        for ch in (0, 1):
            low = _noise(self.rng, self.n, 180, 900, -0.5)
            high = _noise(self.rng, self.n, 700, 3000, -0.4)
            wobble = 1 + 0.5 * np.interp(np.arange(self.n), np.linspace(0, self.n, self.n // 9000 + 2),
                                         self.rng.normal(size=self.n // 9000 + 2))
            self.dry[ch] += (0.045 + 0.10 * x) * low * wobble + (0.004 + 0.11 * x ** 1.5) * high * wobble

    def wav(self):
        size = 1 << int(np.ceil(np.log2(self.n + RATE)))
        out = np.empty((2, self.n))
        for ch in (0, 1):
            tail = self.rng.normal(size=int(1.3 * RATE)) * np.exp(-_t(1.3) * 5.5) * 0.025
            wet = np.fft.irfft(np.fft.rfft(self.room[ch], size) * np.fft.rfft(tail, size), size)[:self.n]
            out[ch] = np.tanh(1.1 * (self.dry[ch] + wet))
        edge = min(self.n // 4, int(0.03 * RATE))
        out[:, :edge] *= np.linspace(0, 1, edge)
        out[:, -edge:] *= np.linspace(1, 0, edge)
        buf = io.BytesIO()
        with wave.open(buf, "wb") as w:
            w.setnchannels(2), w.setsampwidth(2), w.setframerate(RATE)
            w.writeframes((np.clip(out.T, -1, 1) * 32000).astype("<i2").tobytes())
        return buf.getvalue()


# --- single sounds

def step_sound(rng):
    t = _t(0.12)
    body = np.sin(2 * np.pi * (rng.uniform(75, 105) * t + 25 * np.exp(-t * 60) / 60)) * np.exp(-t * 42)
    return 0.8 * body + 0.35 * _noise(rng, len(t), 300, 2600, -0.3) * np.exp(-t * 90)


def clash_sound(rng):
    """Plastic shells and aluminium legs hitting each other."""
    t = _t(0.45)
    out = 0.9 * _noise(rng, len(t), 250, 5000, -0.3) * np.exp(-t * 70)
    for f, a, d in ((190, .9, 28), (430, .6, 24), (760, .45, 20), (1270, .3, 17), (2150, .2, 15), (3380, .12, 18)):
        out += a * np.sin(2 * np.pi * f * rng.uniform(.93, 1.07) * t + rng.uniform(0, 6)) * np.exp(-t * d)
    return out / 2


def fall_sound(rng):
    t = _t(0.6)
    return (np.sin(2 * np.pi * 52 * t) * np.exp(-t * 11) + 0.5 * _noise(rng, len(t), 80, 1400, -0.4) * np.exp(-t * 20))


def beep(freq, seconds=0.28):
    t = _t(seconds)
    env = np.minimum(1, t * 200) * np.minimum(1, (seconds - t) * 40)
    return (np.sin(2 * np.pi * freq * t) + 0.35 * np.sin(4 * np.pi * freq * t)) * env * 0.5


def horn(freqs, seconds):
    t = _t(seconds)
    env = np.minimum(1, t * 60) * np.minimum(1, (seconds - t) * 12)
    out = sum(np.sin(2 * np.pi * f * k * t + k) / k for f in freqs for k in range(1, 9))
    return out / len(freqs) * env * 0.4


def brass(freq, seconds):
    t = _t(seconds)
    env = np.minimum(1, t * 25) * np.exp(-t * 1.2) * np.minimum(1, (seconds - t) * 10)
    bright = 1 + 5 * np.exp(-t * 3)
    return sum(np.sin(2 * np.pi * freq * k * t * (1 + 0.0006 * k)) * np.exp(-k / bright) for k in range(1, 12)) * env * 0.4


# --- whole tracks

def intro_track(seconds):
    s = Track(seconds, 1)
    s.crowd(np.interp(np.arange(int(seconds * 50)), [0, 60, seconds * 50], [0.1, 0.6, 0.35]))
    s.add(horn((55, 82.4), 1.6), 0.3, 0.5, room=1)
    s.add(brass(110, 2.2), 1.2, 0.35, -0.2, 1), s.add(brass(164.8, 2.0), 1.4, 0.3, 0.2, 1)
    return s.wav()


def final_track(seconds, draw):
    s = Track(seconds, 2)
    x = np.arange(int(seconds * 50)) / 50
    s.crowd(np.clip(x * 2, 0, 1) * (0.35 if draw else 1.0) * np.interp(x, [0, seconds * .6, seconds], [1, .9, .3]))
    notes = ((0, 220), (.18, 220), (.36, 220)) if draw else (
        (0, 261.6), (.16, 261.6), (.32, 261.6), (.48, 349.2), (.95, 440), (1.2, 523.3), (1.2, 349.2), (1.2, 698.5))
    for at, f in notes:
        s.add(brass(f, 2.4 if at > 1 else .5), 0.2 + at, 0.3, room=1)
    return s.wav()


def round_track(sounds, names, steps, dt, lead, tail, beeps, late, winner, radius_left, seed):
    """sounds: [frames, channels] from recording.py; radius_left: distance to the edge (m) per
    frame; beeps: the countdown, ending with the start; late: ticks of the last seconds."""
    fight = steps * dt
    s = Track(lead + fight + tail, seed)
    rng, n = s.rng, len(sounds)
    column = {k: sounds[:, i] for i, k in enumerate(names)}
    steps_, clashes, falls = ([make(rng) for _ in range(8)] for make in (step_sound, clash_sound, fall_sound))
    pan = dict(a=-0.35, b=0.35)

    for name, force in column.items():
        if not name.startswith("foot"):
            continue
        for i in np.flatnonzero((force[1:] > 25) & (force[:-1] < 8)) + 1:
            peak = force[i:i + 3].max()
            s.add(steps_[rng.integers(8)], lead + i * dt, 0.5 * min(1, peak / 260) ** 1.2, pan[name[4]], 0.35)
    clash, last = column["clash"], -1.0
    for i in range(1, n):
        jump = clash[i] - clash[i - 1]
        if jump > 70 and i * dt - last > 0.07:
            last = i * dt
            s.add(clashes[rng.integers(8)], lead + last, 0.95 * min(1, clash[i] / 800) ** 0.9, rng.uniform(-.2, .2), 0.6)
    for k in "ab":
        body = column[f"body_{k}"]
        for i in np.flatnonzero((body[1:] > 120) & (body[:-1] < 30)) + 1:
            s.add(falls[rng.integers(8)], lead + i * dt, 0.8 * min(1, body[i:i + 3].max() / 900), pan[k], 0.6)
        # Gearbox whine: pitch and loudness follow the mean joint speed.
        at = np.arange(int(n * dt * RATE)) / RATE
        speed = np.interp(at, np.arange(n) * dt, np.convolve(column[f"motor_{k}"], np.ones(3) / 3, "same"))
        phase = 2 * np.pi * np.cumsum(240 + 95 * speed) / RATE
        whine = (np.sin(phase) + 0.5 * np.sin(2.01 * phase) + 0.3 * np.sin(5.03 * phase)) * np.clip(speed / 9, 0, 1)
        s.add(whine, lead, 0.035, pan[k], 0.2)

    for at, freq in beeps:
        s.add(beep(freq, 0.28 if freq < 900 else 0.7), at, 0.5, room=0.8)
    for at, freq in late:
        s.add(beep(freq, 0.12), at, 0.35, room=0.8)
    s.add(horn((147, 220, 294), 0.5), beeps[-1][0], 0.3, room=0.8)
    s.add(horn((98, 123.5, 147), 0.9), lead + fight + 0.05, 0.6, room=1)

    x = np.full(int(s.n / RATE * 50) + 1, 0.2)
    first = int(lead * 50)
    heat = np.clip(clash / 900, 0, 0.6) + np.clip((0.45 - radius_left) * 1.2, 0, 0.6)
    keep, level = np.exp(-dt / 0.9), 0.2
    for i in range(min(n, len(x) - first)):
        level = max(heat[i] + 0.15, 0.15 + (level - 0.15) * keep)
        x[first + i] = level
    over = int((lead + fight) * 50)
    t = np.arange(len(x) - over) / 50
    x[over:] = np.maximum(x[over:], (0.4 if winner is None else 1.0) * np.clip(t * 3, 0, 1) * np.exp(-np.maximum(t - 1.2, 0) * 0.8))
    x[:first] = np.interp(np.arange(first), [0, first], [0.2, 0.45])
    s.crowd(np.convolve(np.pad(x, 6, "edge"), np.ones(13) / 13, "valid"))
    return s.wav()
