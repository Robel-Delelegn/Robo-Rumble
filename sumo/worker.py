"""Runs one controller in its own process. Started by match.py, not by hand.

stdin: messages for the controller; the original stdout: its answers.
print() in a controller goes to stderr, which the match writes to a log file.
"""
import importlib.util
import json
import os
import struct
import sys
import traceback


def main(kit_path, folder, packages=None):
    if packages:
        sys.path.append(packages)
    inp = os.fdopen(os.dup(0), "rb")
    out = os.fdopen(os.dup(1), "wb", buffering=0)
    null = os.open(os.devnull, os.O_RDONLY)
    os.dup2(null, 0)
    os.dup2(2, 1)

    def load(name, path):
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
        return module

    def answer(kind, payload=b""):
        out.write(struct.pack("<cI", kind, len(payload)) + payload)

    def read(n):
        data = inp.read(n)
        if len(data) < n:
            os._exit(0)  # the match is over
        return data

    try:
        kit = load("sumokit", kit_path)
        sys.path.insert(0, folder)
        controller = load("controller", os.path.join(folder, "controller.py")).Controller()
        answer(b"K")
        while True:
            kind, size = struct.unpack("<cI", read(5))
            body = read(size)
            if kind == b"R":
                controller.reset(json.loads(body))
                answer(b"K")
            else:
                obs = kit.unpack(struct.unpack(f"<{size // 8}d", body))
                action = [float(x) for x in controller.act(obs)]
                answer(b"A", struct.pack(f"<{len(action)}d", *action))
    except BaseException:
        traceback.print_exc()
        sys.stderr.flush()
        os._exit(1)


if __name__ == "__main__":
    main(*sys.argv[1:4])
