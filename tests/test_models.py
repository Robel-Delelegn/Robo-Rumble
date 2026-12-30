"""Model entries: what is accepted, what is refused with a clear message, and what is contained."""
import json
import sys
import zipfile

import numpy as np
import onnx
import pytest
from onnx import TensorProto, helper, numpy_helper

from sumo import match, sandbox, sim
from sumo.entry import EntryError, load_entry
from sumo.robot import OBS_SIZE, STAND

sys.path.insert(0, str(sim.ROOT / "tools"))
import make_test_models as make  # noqa: E402

N, F = len(STAND), TensorProto.FLOAT


def start(tmp_path, m, steps=3):
    """Load a model entry as the platform does and ask it a few times. Returns the actions."""
    entry = load_entry(make.write(tmp_path / "e.zip", m, "T"), tmp_path / "out", models_only=True)
    r = match.Remote(entry, tmp_path / "log", tmp_path)
    try:
        r.ready()
        out = []
        for _ in range(2):
            r.reset({})
            for _ in range(steps):
                r.ask([0.1] * OBS_SIZE)
                match.wait_for_answers([r])
                out.append(r.answer())
        return out
    finally:
        r.close()


def refused(tmp_path, m, word):
    with pytest.raises(match.Crash, match=word):
        start(tmp_path, m, steps=match.MAX_MISSES + 1)


def graph(nodes, constants=(), inputs=None, outputs=None, domains=("",), **extra):
    v = helper.make_tensor_value_info
    g = helper.make_graph(nodes, "g", inputs or [v("obs", F, [1, OBS_SIZE])], outputs or [v("action", F, [1, N])],
                          [numpy_helper.from_array(np.asarray(a), k) for k, a in dict(constants).items()], **extra)
    return helper.make_model(g, opset_imports=[helper.make_opsetid(d, 18 if d == "" else 1) for d in domains], ir_version=9)


ZERO = dict(z=np.zeros((OBS_SIZE, N), np.float32))
SIMPLE = [helper.make_node("MatMul", ["obs", "z"], ["action"])]


def test_statue_answers_with_its_pose(tmp_path):
    assert all(np.allclose(a, STAND, atol=1e-6) for a in start(tmp_path, make.statue()))


def test_memory_carries_over_and_is_reset_every_round(tmp_path):
    a = start(tmp_path, make.walker())
    assert not np.allclose(a[0], a[1])
    assert all(np.array_equal(x, y) for x, y in zip(a[:3], a[3:]))


def test_answers_are_clipped_to_the_joint_range(tmp_path):
    from sumo.robot import JOINT_HIGH
    assert np.allclose(start(tmp_path, make.statue(STAND * 0 + 99))[0], JOINT_HIGH)


def test_model_match_is_recorded_and_verified(tmp_path):
    a = make.write(tmp_path / "a.zip", make.walker(), "Walker")
    b = make.write(tmp_path / "b.zip", make.statue(), "Statue")
    replay = match.play_match([a, b], 1, tmp_path / "logs", say=lambda *_: None, models_only=True)
    assert len(replay.meta["rounds"]) >= 5 and match.verify(replay) == ([], [])


# --- refused with a message

v = helper.make_tensor_value_info
BAD = {
    "garbage": (b"this is not a model" * 50, "not a readable ONNX"),
    "empty": (b"", "not a readable ONNX|cannot load"),
    "cut off": (make.walker().SerializeToString()[:2000], "not a readable ONNX|cannot load"),
    "wrong input name": (graph([helper.make_node("MatMul", ["x", "z"], ["action"])], ZERO, [v("x", F, [1, OBS_SIZE])]), "input called 'obs'"),
    "wrong output size": (graph([helper.make_node("Identity", ["obs"], ["action"])], (), None, [v("action", F, [1, OBS_SIZE])]), "'action' must have the fixed shape"),
    "wrong input size": (graph([helper.make_node("MatMul", ["obs", "z"], ["action"])], dict(z=np.zeros((9, N), np.float32)), [v("obs", F, [1, 9])]), "'obs' must have the fixed shape"),
    "flexible batch": (graph(SIMPLE, ZERO, [v("obs", F, ["batch", OBS_SIZE])], [v("action", F, ["batch", N])]), "fixed shape"),
    "float64": (graph(SIMPLE, dict(z=np.zeros((OBS_SIZE, N))), [v("obs", TensorProto.DOUBLE, [1, OBS_SIZE])], [v("action", TensorProto.DOUBLE, [1, N])]), "must be float32"),
    "extra output": (graph(SIMPLE + [helper.make_node("Identity", ["obs"], ["more"])], ZERO, None, [v("action", F, [1, N]), v("more", F, [1, OBS_SIZE])]), "unexpected input or output"),
    "memory without output": (graph(SIMPLE, ZERO, [v("obs", F, [1, OBS_SIZE]), v("state_in", F, [1, 4])]), "state_out"),
    "huge memory": (graph(SIMPLE + [helper.make_node("Identity", ["state_in"], ["state_out"])], ZERO, [v("obs", F, [1, OBS_SIZE]), v("state_in", F, [1, 10**6])], [v("action", F, [1, N]), v("state_out", F, [1, 10**6])]), "S from 1 to"),
    "custom operator": (graph([helper.make_node("Evil", ["obs"], ["action"], domain="com.evil")], (), domains=("", "com.evil")), "only standard ONNX operators"),
    "microsoft operator": (graph([helper.make_node("Gelu", ["obs"], ["x"], domain="com.microsoft")] + SIMPLE, ZERO, domains=("", "com.microsoft")), "only standard ONNX operators"),
    "not a number": (graph([helper.make_node("MatMul", ["obs", "z"], ["a"]), helper.make_node("Div", ["a", "a"], ["action"])], ZERO), "missed or invalid"),
}


@pytest.mark.parametrize("name", BAD)
def test_bad_model_gets_a_clear_message(tmp_path, name):
    refused(tmp_path, *BAD[name])


def test_weights_in_another_file_are_refused(tmp_path):
    m = graph(SIMPLE, ZERO)
    t = m.graph.initializer[0]
    t.ClearField("raw_data")
    t.data_location = TensorProto.EXTERNAL
    e = t.external_data.add()
    e.key, e.value = "location", "/etc/passwd"
    refused(tmp_path, m, "separate file")


# --- contained

def test_model_that_needs_too_much_memory(tmp_path):
    n = helper.make_node
    m = graph([n("ConstantOfShape", ["shape"], ["big"], value=numpy_helper.from_array(np.array([1], np.float32))),
               n("Cumsum" if False else "CumSum", ["big", "axis"], ["sum"]), n("ReduceMax", ["sum"], ["one"], keepdims=0),
               n("MatMul", ["obs", "z"], ["a"]), n("Add", ["a", "one"], ["action"])],
              dict(ZERO, shape=np.array([3_000_000_000], np.int64), axis=np.array(0, np.int64)))
    refused(tmp_path, m, "stopped|failed while running|cannot load")


def test_model_with_an_endless_loop(tmp_path, monkeypatch):
    monkeypatch.setattr(match, "START_LIMIT", 4.0)
    n = helper.make_node
    body = helper.make_graph([n("Identity", ["cond"], ["cond_out"]), n("Sin", ["x"], ["x_out"])], "body",
                             [v("i", TensorProto.INT64, []), v("cond", TensorProto.BOOL, []), v("x", F, [1, N])],
                             [v("cond_out", TensorProto.BOOL, []), v("x_out", F, [1, N])])
    m = graph([n("MatMul", ["obs", "z"], ["a"]), n("Loop", ["", "true", "a"], ["action"], body=body)],
              dict(ZERO, true=np.array(True)))
    refused(tmp_path, m, "too long to start")


def test_slow_model_runs_out_of_thinking_time(tmp_path, monkeypatch):
    monkeypatch.setattr(match, "ROUND_BUDGET", 0.5)
    n = helper.make_node
    big = np.ones((1500, 1500), np.float32) * 1e-4
    nodes = [n("MatMul", ["big", "big"], ["b0"])] + [n("MatMul", [f"b{i}", "big"], [f"b{i + 1}"]) for i in range(2)]
    # depends on obs, so it cannot be computed in advance
    m = graph([n("ReduceSum", ["obs"], ["s"], keepdims=0), n("Mul", ["big0", "s"], ["big"]), *nodes,
               n("ReduceMax", ["b2"], ["one"], keepdims=0), n("MatMul", ["obs", "z"], ["a"]), n("Add", ["a", "one"], ["action"])],
              dict(ZERO, big0=big))
    refused(tmp_path, m, "thinking time|in a row")


# --- the ZIP around it

def zipped(path, **files):
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for name, data in files.items():
            z.writestr(name.replace("__", "."), data)
    return path


OK = json.dumps(dict(competitor="a", robot="b", standard=make.latest()[0]))


@pytest.mark.parametrize("files, word", [
    (dict(manifest__json=OK), "model.onnx is missing"),
    (dict(model__onnx=b"x"), "manifest.json is missing"),
    (dict(manifest__json=OK, model__onnx=b"x", controller__py="print()"), "only manifest.json and model.onnx"),
    (dict(manifest__json="{", model__onnx=b"x"), "not valid JSON"),
    (dict(manifest__json='{"robot": "b"}', model__onnx=b"x"), "'competitor'"),
    (dict(manifest__json='{"competitor": "a", "robot": "b", "standard": "v99"}', model__onnx=b"x"), "v99"),
])
def test_bad_zips(tmp_path, files, word):
    with pytest.raises(EntryError, match=word):
        load_entry(zipped(tmp_path / "z.zip", **files), tmp_path / "o", models_only=True)


def test_oversized_model(tmp_path, monkeypatch):
    monkeypatch.setattr("sumo.entry.MAX_MODEL", 1000)
    with pytest.raises(EntryError, match="larger than"):
        load_entry(zipped(tmp_path / "z.zip", manifest__json=OK, model__onnx=b"0" * 1001), tmp_path / "o", models_only=True)


def test_python_entries_cannot_be_submitted(tmp_path):
    with pytest.raises(EntryError):
        load_entry(sim.ROOT / "entries/shovel", tmp_path / "o", models_only=True)


def test_models_never_run_outside_the_sandbox(tmp_path):
    a = make.write(tmp_path / "a.zip", make.statue(), "S")
    with pytest.raises(sandbox.SandboxError):
        match.play_match([a, a], isolated=False, log_dir=tmp_path)
