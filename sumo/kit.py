"""Starter kit for controllers. Inside an entry: `import sumokit`.

Needs only numpy, so you can also copy this file into your entry and change it.
Leg order is FL, FR, RL, RR; each leg has hip (sideways), thigh, calf.
"""
import math
import numpy as np

DT = 0.02  # seconds between two calls of act()

# Everything a controller is told, in order. "Ring frame": origin at the ring
# centre, and YOU always start at negative x facing +x, on either side.
OBS_LAYOUT = [
    ("joint_pos", 12),        # rad
    ("joint_vel", 12),        # rad/s
    ("gyro", 3),              # IMU: angular velocity, body frame, rad/s
    ("accel", 3),             # IMU: accelerometer, body frame, m/s^2
    ("gravity", 3),           # direction of "down" in the body frame; (0,0,-1) when level
    ("lin_vel", 3),           # own velocity, body frame, m/s
    ("pos", 3),               # own body centre, ring frame, m (z is above the ring surface)
    ("yaw", 1),               # own heading, ring frame, rad
    ("ring_radius", 1),       # current legal radius, m
    ("opp_rel", 2),           # opponent position seen from you: (ahead, left), m
    ("opp_height", 1),        # opponent body centre above the ring surface, m
    ("opp_yaw", 1),           # opponent heading minus yours, rad (pi = facing you)
    ("opp_up", 1),            # 1 = opponent upright, 0 = on its side, -1 = on its back
    ("time", 1),              # seconds since the round started
]
OBS_SIZE = sum(n for _, n in OBS_LAYOUT)

STAND = np.array([0.0, 0.9, -1.8] * 4)
JOINT_LOW = np.array([-1.0472, -1.5708, -2.7227] * 2 + [-1.0472, -0.5236, -2.7227] * 2)
JOINT_HIGH = np.array([1.0472, 3.4907, -0.83776] * 2 + [1.0472, 4.5379, -0.83776] * 2)

HIP_X = np.array([0.1934, 0.1934, -0.1934, -0.1934])
SIDE = np.array([1.0, -1.0, 1.0, -1.0])
HIP_Y = 0.0465 * SIDE
ABD, THIGH, CALF = 0.0955, 0.213, 0.213


def unpack(vector):
    """Flat observation -> dict of arrays (single numbers become floats)."""
    out, i = {}, 0
    for name, n in OBS_LAYOUT:
        out[name] = float(vector[i]) if n == 1 else np.array(vector[i:i + n])
        i += n
    return out


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def clip(x, low, high):
    return max(low, min(high, x))


def leg_ik(x, y, z, side):
    """Joint angles that put a foot at (x, y, z) relative to its hip joint."""
    drop = math.sqrt(max(y * y + z * z - ABD ** 2, 0.08 ** 2))
    hip = math.atan2(z, y) - math.atan2(-drop, side * ABD)
    reach2 = x * x + drop * drop
    c = clip((reach2 - THIGH ** 2 - CALF ** 2) / (2 * THIGH * CALF), -0.98, 0.98)
    calf = -math.acos(c)
    thigh = math.atan2(-x, drop) - math.atan2(CALF * math.sin(calf), THIGH + CALF * math.cos(calf))
    return wrap(hip), thigh, calf


class Trot:
    """A trot: diagonal legs step together. Call step() once per act()."""

    def __init__(self, height=0.27, freq=2.5, swing=0.09, stance=0.55, width=0.02, level=0.6):
        self.height = height    # body height, m
        self.freq = freq        # step cycles per second
        self.swing = swing      # how high feet are lifted, m
        self.stance = stance    # share of the cycle a foot is on the ground
        self.width = width      # feet this much further out than the hips, m
        self.level = level      # how strongly to level the body
        self.phase = 0.0

    def step(self, obs, vx, vy=0.0, turn=0.0, pitch=0.0, shift=0.0, height=None):
        """vx/vy m/s, turn rad/s, pitch rad (+ = nose down), shift m (+ = lean body forward)."""
        height = self.height if height is None else height
        self.phase = (self.phase + self.freq * DT) % 1.0
        g, gyro = obs["gravity"], obs["gyro"]
        # Tilt now, minus the tilt we want, plus a little damping.
        nose_down = math.atan2(g[0], -g[2]) - pitch + 0.05 * gyro[1]
        right_down = math.atan2(-g[1], -g[2]) + 0.05 * gyro[0]
        vel = obs["lin_vel"]
        out = np.empty(12)
        for i in range(4):
            p = (self.phase + (0.0 if i in (0, 3) else 0.5)) % 1.0
            fx, fy = HIP_X[i], HIP_Y[i] + SIDE[i] * (ABD + self.width)
            # Speed of this foot over the ground if the body moves as commanded.
            sx, sy = vx - turn * fy, vy + turn * fx
            span = self.stance / self.freq
            lift = 0.0
            if p < self.stance:
                k = 0.5 - p / self.stance
            else:
                q = (p - self.stance) / (1 - self.stance)
                k = -0.5 + q * q * (3 - 2 * q)
                lift = self.swing * math.sin(math.pi * q)
            # Step further when moving faster than asked (catches shoves).
            catch = 0.0 if p < self.stance else 1.0
            x = k * sx * span + catch * 0.06 * clip(vel[0] - vx, -1, 1) - shift
            y = k * sy * span + catch * 0.10 * clip(vel[1] - vy, -1, 1)
            z = -height + lift
            # Extend the legs on the low side.
            z -= clip(self.level * nose_down, -0.35, 0.35) * fx
            z += clip(self.level * right_down, -0.35, 0.35) * fy
            # The wanted pitch itself: nose down = shorter front legs.
            z += pitch * fx
            out[3 * i:3 * i + 3] = leg_ik(x, SIDE[i] * (ABD + self.width) + y, z, SIDE[i])
        return np.clip(out, JOINT_LOW, JOINT_HIGH)


def get_up(obs):
    """Joint targets that try to roll a fallen robot back onto its feet."""
    left = 1.0 if obs["gravity"][1] > 0 else -1.0
    beat = math.sin(obs["time"] * 2 * math.pi * 1.2) > 0
    out = np.empty(12)
    for i in range(4):
        low_side = SIDE[i] * left > 0
        if beat:
            out[3 * i:3 * i + 3] = (SIDE[i] * (0.9 if low_side else -0.6), 0.6, -1.0 if low_side else -2.6)
        else:
            out[3 * i:3 * i + 3] = (0.0, 1.3, -2.6)
    return out


def is_down(obs):
    return obs["gravity"][2] > -0.5


def drive_to(obs, x, y, speed=0.8):
    """(vx, vy) in the body frame that walks towards ring point (x, y)."""
    dx, dy = x - obs["pos"][0], y - obs["pos"][1]
    dist = math.hypot(dx, dy)
    v = min(speed, 2.5 * dist)
    a = math.atan2(dy, dx) - obs["yaw"]
    return v * math.cos(a), clip(v * math.sin(a), -0.5, 0.5)


def opponent_in_ring(obs):
    """Opponent position in the ring frame."""
    c, s = math.cos(obs["yaw"]), math.sin(obs["yaw"])
    a, l = obs["opp_rel"]
    return obs["pos"][0] + c * a - s * l, obs["pos"][1] + s * a + c * l


def face(obs, x, y, gain=3.0, limit=1.5):
    """Turn rate that points the nose at ring point (x, y)."""
    want = math.atan2(y - obs["pos"][1], x - obs["pos"][0])
    return clip(gain * wrap(want - obs["yaw"]), -limit, limit)


def inside_line(obs, gain=1.0, limit=0.4):
    """Sideways speed towards the ring centre, so that pushing forward pushes outwards."""
    x, y, yaw = obs["pos"][0], obs["pos"][1], obs["yaw"]
    return clip(gain * (math.sin(yaw) * x - math.cos(yaw) * y), -limit, limit)
