"""Turns a replay into what the browser shows: robot shapes, movement, and contact forces.

Every round is simulated again from its recorded actions, so the forces that drive the
sounds are the real ones from the physics, and the final state is checked at the same time.
"""
import gzip
import json
import struct

import mujoco
import numpy as np

from sumo import sim
from sumo.robot import ROBOT

AFTER = 1.6     # s shown after the decision (the loser falling off); not part of the result


def _robot_bodies(m, side):
    base = m.body(f"r{side}_{ROBOT.base}").id
    return np.array([b for b in range(m.nbody) if m.body_rootid[b] == base])


def pack(header, *arrays):
    """uint32 header length, JSON header, then little-endian arrays, 4-byte aligned."""
    parts, info, offset = [], [], 0
    for name, a in arrays:
        raw = a.astype(a.dtype.newbyteorder("<")).tobytes()
        info.append(dict(name=name, type=str(a.dtype), shape=a.shape, offset=offset))
        raw += b"\0" * (-len(raw) % 4)
        parts.append(raw)
        offset += len(raw)
    head = json.dumps(dict(header, arrays=info)).encode()
    head += b" " * (-len(head) % 4)
    return gzip.compress(struct.pack("<I", len(head)) + head + b"".join(parts), 5)


def scene():
    """The visible shapes of one robot plus the ring size. The same file for every match."""
    m = sim.build_model(True)
    bodies = list(_robot_bodies(m, 0))
    arrays, parts = [], []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] not in bodies or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        i = m.geom_dataid[g]
        va, na, fa, fn = m.mesh_vertadr[i], m.mesh_normaladr[i], m.mesh_faceadr[i], m.mesh_facenum[i]
        corner = np.stack([m.mesh_face[fa:fa + fn], m.mesh_facenormal[fa:fa + fn]], -1).reshape(-1, 2)
        unique, index = np.unique(corner, axis=0, return_inverse=True)
        mat = m.geom_matid[g]
        name = m.material(mat).name[3:] if mat >= 0 else ""
        rgba = (m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]).tolist()
        k = len(parts)
        arrays += [(f"p{k}", m.mesh_vert[va + unique[:, 0]].astype(np.float32)),
                   (f"n{k}", m.mesh_normal[na + unique[:, 1]].astype(np.float32)),
                   (f"i{k}", index.reshape(-1).astype(np.uint32))]
        parts.append(dict(body=bodies.index(m.geom_bodyid[g]), pos=m.geom_pos[g].tolist(),
                          quat=m.geom_quat[g].tolist(), rgba=rgba, team=name in ROBOT.tint_materials))
    r = sim.RULES
    return pack(dict(robot=ROBOT.name, parts=parts, bodies=len(bodies), feet=len(ROBOT.feet),
                     ring_radius=r["ring_radius"], ring_height=r["ring_height"],
                     wall_distance=r["wall_distance"], wall_height=r["wall_height"]), *arrays)


class Forces:
    """Peak contact forces (N) within each control step, by entry (A, B) rather than by side."""

    def __init__(self, arena, sides):
        m = arena.model
        self.owner = np.full(m.ngeom, -1)
        self.foot = np.full(m.ngeom, -1)
        for k in (0, 1):
            self.owner[np.isin(m.geom_bodyid, _robot_bodies(m, sides[k]))] = k
            for i, f in enumerate(ROBOT.feet):
                self.foot[m.geom(f"r{sides[k]}_{f}").id] = i
        self.n = len(ROBOT.feet)
        self.reset()

    def reset(self):
        self.clash, self.feet, self.body = 0.0, np.zeros((2, self.n)), np.zeros(2)

    def __call__(self, arena):
        m, d = arena.model, arena.data
        clash, feet, body, f = 0.0, np.zeros((2, self.n)), np.zeros(2), np.zeros(6)
        for i in range(d.ncon):
            g1, g2 = d.contact.geom[i]
            a, b = self.owner[g1], self.owner[g2]
            mujoco.mj_contactForce(m, d, i, f)
            if a >= 0 and b >= 0:
                if a != b:
                    clash += f[0]
                continue
            g, k = (g1, a) if a >= 0 else (g2, b)
            if self.foot[g] >= 0:
                feet[k, self.foot[g]] += f[0]
            else:
                body[k] += f[0]
        self.clash = max(self.clash, clash)
        np.maximum(self.feet, feet, out=self.feet)
        np.maximum(self.body, body, out=self.body)


def opening(seed):
    """The robots waiting in their first starting position, shown before Start."""
    arena = sim.Arena()
    arena.reset(seed)
    d, order = arena.data, np.concatenate([_robot_bodies(arena.model, s) for s in (0, 1)])
    return pack(dict(dt=sim.CONTROL_DT, frames=1),
                ("poses", np.concatenate([d.xpos[order], d.xquat[order]], 1)[None].astype(np.float32)))


def record_round(replay, index):
    """(packed bytes, ok): the round for the browser, and whether it matched the record."""
    from .match import replay_round
    r = replay.meta["rounds"][index]
    sides, poses, sounds, forces, order = r["sides"], [], [], None, None

    def note(arena):
        d = arena.data
        poses.append(np.concatenate([d.xpos[order], d.xquat[order]], 1))
        speed = [np.abs(d.qvel[arena.jv[s]]).mean() for s in sides]
        sounds.append([forces.clash, *forces.feet.ravel(), *forces.body, *speed])
        forces.reset()

    arena = None
    for arena, step in replay_round(replay, index, lambda a: forces(a)):
        if forces is None:
            forces = Forces(arena, sides)
            order = np.concatenate([_robot_bodies(arena.model, s) for s in sides])
        note(arena)
    ok = arena.steps == r["steps"] and arena.state_hash() == r["final_state"]
    if not r["forfeit"]:
        for _ in range(round(AFTER / sim.CONTROL_DT)):
            arena.advance(forces)
            note(arena)
    header = dict(dt=sim.CONTROL_DT, steps=r["steps"], frames=len(poses),
                  channels=["clash", *(f"foot{k}_{i}" for k in "ab" for i in range(len(ROBOT.feet))),
                          "body_a", "body_b", "motor_a", "motor_b"])
    return pack(header, ("poses", np.array(poses, np.float32)), ("sounds", np.array(sounds, np.float32))), ok
