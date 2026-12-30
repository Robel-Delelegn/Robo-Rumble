"""Runs one submitted model.onnx inside the sandbox. Started by match.py, not by hand.

The platform sends the observation, this program runs the model and sends back its output.
There is no competitor code here, but a model file is still untrusted input.
"""
import json
import math
import os
import struct
import sys

import box      # sandbox.py starts this program through box.py

LIMIT = 500


class Bad(Exception):
    """The model does not follow the standard; the message is shown to its owner."""


def check_graph(onnx, model, opset):
    """Standard ONNX operators only, everything inside the one file."""
    standard = ("", "ai.onnx")
    for o in model.opset_import:
        if o.domain not in standard:
            raise Bad(f"only standard ONNX operators are allowed, not the set {o.domain[:60]!r}")
        if not opset[0] <= o.version <= opset[1]:
            raise Bad(f"the model uses ONNX opset {o.version}; allowed: {opset[0]} to {opset[1]}")
    if model.functions:
        raise Bad("custom functions are not allowed in the model")

    def tensor(t):
        if t.data_location == onnx.TensorProto.EXTERNAL or t.external_data:
            raise Bad("the weights are in a separate file. Export the model as one single file")

    def graph(g):
        for t in g.initializer:
            tensor(t)
        for t in g.sparse_initializer:
            tensor(t.values), tensor(t.indices)
        for node in g.node:
            if node.domain not in standard:
                raise Bad(f"operator {node.op_type[:60]!r} is not a standard ONNX operator")
            for a in node.attribute:
                tensor(a.t)
                for t in a.tensors:
                    tensor(t)
                if a.HasField("g"):
                    graph(a.g)
                for sub in a.graphs:
                    graph(sub)
    graph(model.graph)


def describe(items):
    return ", ".join(f"{i.name[:40]} {i.type} {i.shape}" for i in items[:6]) or "nothing"


def warm_up():
    """Load everything ONNX Runtime opens by itself, by running a tiny model of our own."""
    import numpy as np
    import onnx
    import onnxruntime as ort
    from onnx import helper
    ort.set_default_logger_severity(3)
    value = [helper.make_tensor_value_info(n, onnx.TensorProto.FLOAT, [1, 2]) for n in "xy"]
    graph = helper.make_graph([helper.make_node("Tanh", ["x"], ["y"])], "warm_up", value[:1], value[1:])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 18)], ir_version=9)
    session = ort.InferenceSession(model.SerializeToString(), providers=["CPUExecutionProvider"])
    session.run(None, {"x": np.zeros((1, 2), np.float32)})


def open_model(data, obs_size, motors, max_state, opset, standard_key):
    import numpy as np
    import onnx
    import onnxruntime as ort
    try:
        model = onnx.load_model_from_string(data)
        check_graph(onnx, model, opset)
    except Bad:
        raise
    except Exception as e:
        raise Bad(f"this is not a readable ONNX file ({type(e).__name__})") from None
    info = dict(standard=next((p.value for p in model.metadata_props if p.key == standard_key), None),
                opset=max(o.version for o in model.opset_import),
                numbers=sum(math.prod(t.dims) for t in model.graph.initializer))
    del model
    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    try:
        session = ort.InferenceSession(data, options, providers=["CPUExecutionProvider"])
    except Exception as e:
        raise Bad(f"ONNX Runtime {ort.__version__} cannot load the model: {e}") from None
    inputs = {i.name: i for i in session.get_inputs()}
    outputs = {o.name: o for o in session.get_outputs()}

    def expect(found, name, shape, what):
        t = found.get(name)
        if t is None:
            raise Bad(f"the model needs an {what} called {name!r}; it has: {describe(list(found.values()))}")
        if t.type != "tensor(float)":
            raise Bad(f"{what} {name!r} must be float32, but is {t.type}")
        if list(t.shape) != shape:
            raise Bad(f"{what} {name!r} must have the fixed shape {shape}, but has {t.shape}")
    expect(inputs, "obs", [1, obs_size], "input")
    expect(outputs, "action", [1, motors], "output")
    state = None
    if "state_in" in inputs or "state_out" in outputs:
        shape = list(inputs["state_in"].shape) if "state_in" in inputs else [1, "?"]
        size = shape[1] if len(shape) == 2 and shape[0] == 1 else None
        if not isinstance(size, int) or not 1 <= size <= max_state:
            raise Bad(f"input 'state_in' must have a fixed shape [1, S] with S from 1 to {max_state}")
        expect(inputs, "state_in", [1, size], "input")
        expect(outputs, "state_out", [1, size], "output")
        state = np.zeros((1, size), np.float32)
    known = {"obs", "action", "state_in", "state_out"}
    extra = [n for n in [*inputs, *outputs] if n not in known]
    if extra:
        raise Bad(f"unexpected input or output {extra[0][:60]!r}; allowed: obs, action, state_in, state_out")
    names = ["action"] + (["state_out"] if state is not None else [])

    def run(obs, memory):
        feed = {"obs": np.asarray(obs, np.float32).reshape(1, obs_size)}
        if memory is not None:
            feed["state_in"] = memory
        out = session.run(names, feed)
        if out[0].shape != (1, motors) or (memory is not None and out[1].shape != memory.shape):
            raise Bad("the model's output shape changes while running")
        return out[0][0], out[1] if memory is not None else None
    info["memory"] = 0 if state is None else state.shape[1]
    return run, state, info


def main(_, folder, packages):
    inp = os.fdopen(os.dup(0), "rb")
    out = os.fdopen(os.dup(1), "wb", buffering=0)
    os.dup2(2, 1)
    sys.path.append(packages)

    def answer(kind, payload=b""):
        out.write(struct.pack("<cI", kind, len(payload)) + payload)

    def read(n):
        data = inp.read(n)
        if len(data) < n:
            os._exit(0)     # the match is over
        return data

    try:
        kind, size = struct.unpack("<cI", read(5))
        setup = json.loads(read(size))
        with open(os.path.join(folder, "model.onnx"), "rb") as f:
            data = f.read()
        warm_up()
        box.close_files()       # from here on not even this program can open a file
        run, zero, info = open_model(data, **setup)
        run([0.0] * setup["obs_size"], zero)      # the first call is slow; do it now
        memory = zero
        answer(b"K", json.dumps(info).encode()[:4000])
        while True:
            kind, size = struct.unpack("<cI", read(5))
            body = read(size)
            if kind == b"R":
                memory = zero       # memory starts at zero every round
                answer(b"K")
            else:
                action, memory = run(struct.unpack(f"<{size // 8}d", body), memory)
                answer(b"A", struct.pack(f"<{len(action)}d", *map(float, action)))
    except BaseException as e:
        text = str(e) if isinstance(e, Bad) else f"the model failed while running: {type(e).__name__}: {e}"
        print(text, file=sys.stderr, flush=True)
        answer(b"E", text[:LIMIT].encode(errors="replace"))
        os._exit(1)


if __name__ == "__main__":
    main(*sys.argv[1:4])
