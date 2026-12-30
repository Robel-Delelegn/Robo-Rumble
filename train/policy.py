"""The example network and its ONNX export. Any network works, as long as it keeps the
standard's inputs and outputs: obs [1, 61] in, action [1, 12] (joint angles in rad) out."""
import sys
from pathlib import Path

import numpy as np
import torch
from torch import nn

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sumo.match import STANDARD_KEY  # noqa: E402
from sumo.robot import JOINT_HIGH, JOINT_LOW, OBS_SIZE, ROBOT, STAND  # noqa: E402
from sumo.standard import latest  # noqa: E402

ACTION_SCALE = 0.5      # rad: how far a network output of 1 moves a joint from the standing pose


class Actor(nn.Module):
    """obs -> joint angles. The scaling of inputs and outputs is part of the model."""

    def __init__(self, hidden=(256, 256, 128)):
        super().__init__()
        self.register_buffer("mean", torch.zeros(OBS_SIZE))
        self.register_buffer("std", torch.ones(OBS_SIZE))
        self.register_buffer("stand", torch.tensor(STAND, dtype=torch.float32))
        self.register_buffer("low", torch.tensor(JOINT_LOW, dtype=torch.float32))
        self.register_buffer("high", torch.tensor(JOINT_HIGH, dtype=torch.float32))
        layers, size = [], OBS_SIZE
        for h in hidden:
            layers += [nn.Linear(size, h), nn.ELU()]
            size = h
        self.net = nn.Sequential(*layers, nn.Linear(size, ROBOT.motors))
        with torch.no_grad():
            self.net[-1].weight *= 0.01
            self.net[-1].bias *= 0

    def scaled(self, obs):
        return ((obs - self.mean) / self.std).clamp(-8, 8)

    def raw(self, obs):
        return self.net(self.scaled(obs))

    def to_angles(self, raw):
        return torch.minimum(torch.maximum(self.stand + ACTION_SCALE * raw, self.low), self.high)

    def forward(self, obs):
        return self.to_angles(self.raw(obs))


def export(actor, path):
    """Write one self-contained .onnx file that names the standard. Returns the largest
    difference (rad) between PyTorch and ONNX Runtime on 1000 random observations."""
    import onnx
    import onnxruntime
    actor = actor.eval().cpu()
    torch.onnx.export(actor, (torch.zeros(1, OBS_SIZE),), str(path), input_names=["obs"], output_names=["action"],
                      opset_version=18, dynamo=False)
    model = onnx.load(str(path))
    onnx.helper.set_model_props(model, {STANDARD_KEY: latest()[0]})
    onnx.save(model, str(path))
    session = onnxruntime.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    rng, worst = np.random.default_rng(0), 0.0
    for _ in range(1000):
        obs = (actor.mean + actor.std * torch.tensor(rng.normal(size=(1, OBS_SIZE)), dtype=torch.float32))
        with torch.no_grad():
            a = actor(obs).numpy()
        worst = max(worst, float(np.abs(a - session.run(None, {"obs": obs.numpy()})[0]).max()))
    return worst
