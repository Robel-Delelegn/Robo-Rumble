"""Writes small ONNX entries for trying out the platform. They are NOT trained fighters.

  statue.zip   stands still, whatever happens
  walker.zip   a fixed walking rhythm that steers towards the opponent; uses the optional memory

Usage: .venv/bin/python tools/make_test_models.py [output folder]
"""
import json
import sys
import zipfile
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sumo import kit  # noqa: E402
from sumo.robot import OBS_LAYOUT, OBS_SIZE, STAND  # noqa: E402
from sumo.standard import latest  # noqa: E402

FLOAT = TensorProto.FLOAT


def model(nodes, constants, state=0):
    inputs = [helper.make_tensor_value_info("obs", FLOAT, [1, OBS_SIZE])]
    outputs = [helper.make_tensor_value_info("action", FLOAT, [1, len(STAND)])]
    if state:
        inputs.append(helper.make_tensor_value_info("state_in", FLOAT, [1, state]))
        outputs.append(helper.make_tensor_value_info("state_out", FLOAT, [1, state]))
    weights = [numpy_helper.from_array(np.asarray(v, np.int64 if k.startswith("idx") else np.float32), k)
               for k, v in constants.items()]
    m = helper.make_model(helper.make_graph(nodes, "entry", inputs, outputs, weights),
                          opset_imports=[helper.make_opsetid("", 18)], ir_version=9)
    onnx.checker.check_model(m)
    return m


def statue(pose=STAND):
    return model([helper.make_node("MatMul", ["obs", "zero"], ["none"]),
                  helper.make_node("Add", ["none", "pose"], ["action"])],
                 dict(zero=np.zeros((OBS_SIZE, len(STAND))), pose=[pose]))


def walker(speed=0.9, height=0.22, freq=2.5, harmonics=6):
    """Walking as a sum of sines of a clock; the clock is kept in the memory."""
    level = kit.unpack(np.zeros(OBS_SIZE))
    level["gravity"] = np.array([0.0, 0, -1])
    level["lin_vel"] = np.array([speed, 0, 0])
    steps = np.arange(400)
    phase = 2 * np.pi * freq * kit.DT * (steps + 1)
    basis = np.concatenate([[np.ones_like(phase)], *[[np.sin(k * phase), np.cos(k * phase)]
                                                     for k in range(1, harmonics + 1)]]).T

    def fit(turn):
        gait = kit.Trot(height=height, freq=freq)
        joints = [gait.step(level, speed, 0.0, turn, pitch=0.05, shift=0.03) for _ in steps]
        return np.linalg.lstsq(basis, np.array(joints), rcond=None)[0]
    straight = fit(0.0)
    turning = (fit(1.0) - fit(-1.0)) / 2
    at, first = 0, {}
    for name, n, _ in OBS_LAYOUT:
        first[name], at = at, at + n
    ks = np.arange(1, harmonics + 1)
    # columns: sin 1..H, cos 1..H (the fit has them interleaved, after the constant)
    pick = [1 + 2 * (k - 1) for k in ks] + [2 + 2 * (k - 1) for k in ks]
    n = helper.make_node
    nodes = [
        n("Add", ["state_in", "tick"], ["state_out"]),
        n("Mul", ["state_out", "waves"], ["angles"]),
        n("Sin", ["angles"], ["s"]), n("Cos", ["angles"], ["c"]), n("Concat", ["s", "c"], ["w"], axis=1),
        n("MatMul", ["w", "straight"], ["go0"]), n("Add", ["go0", "straight0"], ["go"]),
        n("MatMul", ["w", "turning"], ["turn0"]), n("Add", ["turn0", "turning0"], ["turn1"]),
        n("Gather", ["obs", "idx_ahead"], ["ahead"], axis=1), n("Gather", ["obs", "idx_left"], ["left"], axis=1),
        # turn = clip(4 * left / (|ahead| + |left|)), and full turn when the opponent is behind
        n("Abs", ["ahead"], ["aa"]), n("Abs", ["left"], ["al"]), n("Add", ["aa", "al"], ["size0"]),
        n("Add", ["size0", "tiny"], ["size"]), n("Neg", ["ahead"], ["back0"]), n("Relu", ["back0"], ["back"]),
        n("Sign", ["left"], ["sign"]), n("Mul", ["back", "sign"], ["behind"]), n("Add", ["left", "behind"], ["l2"]),
        n("Div", ["l2", "size"], ["ratio"]), n("Mul", ["ratio", "gain"], ["t0"]), n("Clip", ["t0", "lo", "hi"], ["t"]),
        n("Mul", ["turn1", "t"], ["steer"]), n("Add", ["go", "steer"], ["action"])]
    return model(nodes, dict(
        tick=[[2 * np.pi * freq * kit.DT]], waves=[ks], straight=straight[pick], straight0=straight[:1],
        turning=turning[pick], turning0=turning[:1], idx_ahead=[first["opp_rel"]], idx_left=[first["opp_rel"] + 1],
        tiny=[[1e-3]], gain=[[4.0]], lo=np.float32(-1.5), hi=np.float32(1.5)), state=1)


def write(path, m, robot, competitor="Test", standard=None, **extra):
    """An entry ZIP. m: a model, or raw bytes."""
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("manifest.json", json.dumps(dict(
            competitor=competitor, robot=robot, standard=standard or latest()[0])))
        z.writestr("model.onnx", m if isinstance(m, bytes) else m.SerializeToString())
        for name, data in extra.items():
            z.writestr(name.replace("__", "."), data)
    return path


if __name__ == "__main__":
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "data/test_models")
    out.mkdir(parents=True, exist_ok=True)
    print(write(out / "statue.zip", statue(), "Statue"))
    print(write(out / "walker.zip", walker(), "Walker"))
