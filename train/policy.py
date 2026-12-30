"""The network of the example entry examples/learned, and its ONNX export."""
import importlib.util
from pathlib import Path

import numpy as np
import torch
from torch import nn

ENTRY = Path(__file__).resolve().parent.parent / "examples/learned"
# The entry's own file, so that training and the match prepare the readings in the same way.
_spec = importlib.util.spec_from_file_location("observe", ENTRY / "observe.py")
observe = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(observe)


class Brain:
    """What VecSumo needs: readings -> numbers for the network -> motor command."""

    def __init__(self):
        self.observer, self.stamp = observe.Observer(), None

    def see(self, r):
        points = None
        if r["lidar_stamp"][0] != self.stamp:       # only when there is a new cloud
            self.stamp, points = r["lidar_stamp"][0], r["lidar_points"][:, :3]
            points = points[points.any(1)]
        return self.observer(float(r["tick"][0]) / 1000, r["motor_q"], r["motor_dq"], r["imu_rpy"], r["imu_gyroscope"], points)

    def command(self, output):
        c = np.zeros((12, 5), np.float32)           # q, dq, tau, kp, kd
        c[:, 0], c[:, 3], c[:, 4] = self.observer.angles(output), observe.KP, observe.KD
        return c


class Actor(nn.Module):
    """Numbers from observe.py -> 12 joint movements. The scaling of the inputs is part of the model."""

    def __init__(self, hidden=(256, 256, 128)):
        super().__init__()
        self.register_buffer("mean", torch.zeros(observe.SIZE))
        self.register_buffer("std", torch.ones(observe.SIZE))
        layers, size = [], observe.SIZE
        for h in hidden:
            layers += [nn.Linear(size, h), nn.ELU()]
            size = h
        self.net = nn.Sequential(*layers, nn.Linear(size, 12))
        with torch.no_grad():
            self.net[-1].weight *= 0.01
            self.net[-1].bias *= 0

    def forward(self, obs):
        return self.net(((obs - self.mean) / self.std).clamp(-8, 8))


def export(actor, path):
    """Write one .onnx file. Returns the largest difference between PyTorch and ONNX Runtime
    on 1000 random inputs."""
    import onnxruntime
    actor = actor.eval().cpu()
    torch.onnx.export(actor, (torch.zeros(1, observe.SIZE),), str(path), input_names=["obs"], output_names=["output"],
                      opset_version=18, dynamo=False)
    session = onnxruntime.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    rng, worst = np.random.default_rng(0), 0.0
    for _ in range(1000):
        obs = (actor.mean + actor.std * torch.tensor(rng.normal(size=(1, observe.SIZE)), dtype=torch.float32))
        with torch.no_grad():
            a = actor(obs).numpy()
        worst = max(worst, float(np.abs(a - session.run(None, {"obs": obs.numpy()})[0]).max()))
    return worst
