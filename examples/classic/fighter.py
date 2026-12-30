"""Classical control for a Go2 sumo robot: where am I, where is the other one, walk there, push.

Only uses what the topics give: motors, IMU and raw lidar points. Plain numpy.
Frames: body = x ahead, y left, z up. Arena = origin in the ring's centre, turned so that the
walls are straight ahead, left, behind and right (which of the four is "ahead" does not matter).
Legs in the order of the motors: front right, front left, rear right, rear left.
"""
import math

import numpy as np

DT = 0.02                                   # s between two /lowstate messages
WALL, RING = 4.3, 1.5                       # m from the centre, from the published rules
LIDAR_POSITION, LIDAR_PITCH = np.array([0.28945, 0.0, -0.046825]), 2.8782
HIP_X = np.array([0.1934, 0.1934, -0.1934, -0.1934])
SIDE = np.array([-1.0, 1.0, -1.0, 1.0])
HIP_Y = 0.0465 * SIDE
ABD, THIGH, CALF = 0.0955, 0.213, 0.213     # m, lengths of the leg parts
LOW = np.array([-1.0472, -1.5708, -2.7227] * 2 + [-1.0472, -0.5236, -2.7227] * 2)
HIGH = np.array([1.0472, 3.4907, -0.83776] * 2 + [1.0472, 4.5379, -0.83776] * 2)


def clip(x, low, high):
    return max(low, min(high, x))


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def turn(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


class Eyes:
    """Finds the robot's place in the arena and the opponent from lidar points."""

    def __init__(self):
        c, s = math.cos(LIDAR_PITCH), math.sin(LIDAR_PITCH)
        self.mount = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        self.place = None                   # x, y, heading in the arena
        self.opponent, self.seen = None, -9.0

    def look(self, points, tilt, yaw, now):
        """tilt: roll and pitch. yaw: heading of the IMU, whose zero is unknown."""
        roll, pitch = tilt
        cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
        level = np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])
        body = points @ self.mount.T + LIDAR_POSITION
        own = (np.abs(body[:, 0]) < 0.45) & (np.abs(body[:, 1]) < 0.28)
        p = body[~own] @ level.T            # level frame: heading as the body, z up
        if len(p) < 50:
            return
        far = np.hypot(p[:, 0], p[:, 1])
        # The ring's surface is the flat level with the most points below us.
        under = p[(far < 1.0) & (p[:, 2] < -0.05) & (p[:, 2] > -0.5), 2]
        if len(under) < 20:
            return
        ring = np.median(under)
        walls = p[(far > 2.6) & (p[:, 2] > ring - 0.10) & (p[:, 2] < ring + 0.5), :2]
        self._locate(walls, yaw)
        if self.place is None:
            return
        x, y, heading = self.place
        world = p[:, :2] @ turn(heading).T + (x, y)
        other = world[(p[:, 2] > ring + 0.06) & (np.hypot(world[:, 0], world[:, 1]) < RING + 0.35) & (far < 3.0)]
        if len(other) >= 3:
            centre = np.median(other, axis=0)       # of the side we see; its middle is further away
            away = centre - (x, y)
            self.opponent = centre + away / max(np.linalg.norm(away), 0.1) * 0.12
            self.seen = now

    def _locate(self, walls, yaw):
        """Fit place and heading so that the wall points lie on a square of the known size."""
        if len(walls) < 25:
            return
        if self.place is None:
            tries = [(0.85 * math.cos(a), 0.85 * math.sin(a), h) for a in np.arange(8) * math.pi / 4 for h in np.arange(8) * math.pi / 16]
        else:
            tries = [(self.place[0], self.place[1], self.place[2] + wrap(yaw - self.yaw))]
        best = None
        for x, y, h in tries:
            for _ in range(6):
                r = turn(h)
                w = walls @ r.T
                at = w + (x, y)
                axis = np.abs(at).argmax(1)
                row = np.arange(len(at))
                sign = np.sign(at[row, axis])
                miss = sign * at[row, axis] - WALL
                grow = np.stack([np.where(axis == 0, sign, 0), np.where(axis == 1, sign, 0),
                                 np.where(axis == 0, -sign * w[:, 1], sign * w[:, 0])], 1)
                trust = 1 / (1 + (miss / 0.08) ** 2)       # ignore points that are not walls
                a = (grow * trust[:, None]).T @ grow + np.diag([0.5, 0.5, 0.5])
                dx, dy, dh = np.linalg.solve(a, -(grow * trust[:, None]).T @ miss)
                x, y, h = x + dx, y + dy, h + clip(dh, -0.3, 0.3)
            score = trust.mean() - (0.5 if math.hypot(x, y) > RING + 0.3 else 0)
            if best is None or score > best[0]:
                best = (score, x, y, h)
        if best[0] > 0.45:
            self.place, self.yaw = best[1:], yaw


def leg_angles(x, y, z, side):
    """Joint angles that put a foot at (x, y, z) relative to its hip."""
    drop = math.sqrt(max(y * y + z * z - ABD ** 2, 0.08 ** 2))
    hip = math.atan2(z, y) - math.atan2(-drop, side * ABD)
    bend = clip((x * x + drop * drop - THIGH ** 2 - CALF ** 2) / (2 * THIGH * CALF), -0.98, 0.98)
    calf = -math.acos(bend)
    thigh = math.atan2(-x, drop) - math.atan2(CALF * math.sin(calf), THIGH + CALF * math.cos(calf))
    return wrap(hip), thigh, calf


class Trot:
    """Diagonal legs step together."""

    def __init__(self, height=0.17, freq=2.2, swing=0.056, stance=0.555, width=0.05, level=0.8):
        self.height, self.freq, self.swing, self.stance, self.width, self.level = height, freq, swing, stance, width, level
        self.phase = 0.0

    def step(self, tilt, gyro, vx, vy, spin, pitch=0.0, shift=0.0):
        self.phase = (self.phase + self.freq * DT) % 1.0
        nose_down = tilt[1] - pitch + 0.03 * gyro[1]
        right_down = tilt[0] + 0.03 * gyro[0]
        out = np.empty(12)
        for i in range(4):
            p = (self.phase + (0.0 if i in (0, 3) else 0.5)) % 1.0
            fx, fy = HIP_X[i], HIP_Y[i] + SIDE[i] * (ABD + self.width)
            sx, sy, span, lift = vx - spin * fy, vy + spin * fx, self.stance / self.freq, 0.0
            if p < self.stance:
                k = 0.5 - p / self.stance
            else:
                q = (p - self.stance) / (1 - self.stance)
                k = -0.5 + q * q * (3 - 2 * q)
                lift = self.swing * math.sin(math.pi * q)
            z = -self.height + lift - clip(self.level * nose_down, -0.35, 0.35) * fx
            z += clip(self.level * right_down, -0.35, 0.35) * fy + pitch * fx
            out[3 * i:3 * i + 3] = leg_angles(k * sx * span - shift, SIDE[i] * (ABD + self.width) + k * sy * span, z, SIDE[i])
        return np.clip(out, LOW, HIGH)


class Fighter:
    """One round. step() returns 12 joint angles and the stiffness and damping to use."""

    def __init__(self):
        self.eyes, self.gait = Eyes(), Trot()
        self.tilt, self.yaw, self.gyro = None, 0.0, np.zeros(3)

    def step(self, now, q, dq, rpy, gyro, points):
        # The IMU is noisy: follow the gyroscope and correct slowly.
        self.gyro += 0.4 * (gyro - self.gyro)
        if self.tilt is None:
            self.tilt, self.yaw = np.array(rpy[:2]), rpy[2]
        self.tilt = self.tilt + gyro[:2] * DT
        self.tilt += 0.08 * np.array([wrap(rpy[0] - self.tilt[0]), wrap(rpy[1] - self.tilt[1])])
        self.yaw += gyro[2] * DT
        self.yaw += 0.08 * wrap(rpy[2] - self.yaw)
        if max(abs(self.tilt[0]), abs(self.tilt[1])) > 1.0:
            return self.get_up(now), 100.0, 3.0
        if points is not None:
            self.eyes.look(points, self.tilt, self.yaw, now)
        return self.fight(now), 150.0, 1.5

    def fight(self, now):
        eyes, go = self.eyes, self.gait.step
        if eyes.place is None:
            return go(self.tilt, self.gyro, 0.0, 0.0, 0.0)
        x, y = eyes.place[:2]
        heading = eyes.place[2] + wrap(self.yaw - eyes.yaw)
        blind = now - eyes.seen
        if blind > 1.5 or eyes.opponent is None:
            # Not seen: go to the centre and look around. The lidar sees little behind the robot.
            r = math.hypot(x, y)
            a = math.atan2(-y, -x) - heading
            speed = min(0.6, 1.5 * r) if r > 0.25 else 0.0
            return go(self.tilt, self.gyro, speed * math.cos(a), clip(speed * math.sin(a), -0.4, 0.4), 1.6)
        ox, oy = eyes.opponent
        dx, dy = ox - x, oy - y
        apart, bearing = math.hypot(dx, dy), wrap(math.atan2(dy, dx) - heading)
        spin = clip(3.0 * bearing, -1.6, 1.6)
        near = apart < 0.85
        # Slide sideways until the push points outwards, away from the centre.
        slide = clip(1.4 * (math.sin(heading) * x - math.cos(heading) * y), -0.4, 0.4) if near else 0.0
        ahead = 1.0 if abs(bearing) < 0.6 else 0.1
        if not near and math.hypot(x, y) > 1.15:
            ahead = min(ahead, 0.3)
        return go(self.tilt, self.gyro, ahead, slide, spin, pitch=-0.05 if near else 0.03, shift=0.04)

    def get_up(self, now):
        """Swing the legs to roll back onto the feet."""
        left = 1.0 if self.tilt[0] < 0 else -1.0
        out = np.empty(12)
        for i in range(4):
            low = SIDE[i] * left > 0
            out[3 * i:3 * i + 3] = ((SIDE[i] * (0.9 if low else -0.6), 0.6, -1.0 if low else -2.6)
                                    if math.sin(now * 2 * math.pi * 1.2) > 0 else (0.0, 1.3, -2.6))
        return out
