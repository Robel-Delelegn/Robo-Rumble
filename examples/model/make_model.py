"""Writes model.onnx: one layer that answers with the standing pose, whatever it reads. Replace it with your own model."""
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

weights = numpy_helper.from_array(np.zeros((24, 12), np.float32), "weights")
stand = numpy_helper.from_array(np.array([0.0, 0.9, -1.8] * 4, np.float32), "stand")
graph = helper.make_graph(
    [helper.make_node("Gemm", ["readings", "weights", "stand"], ["angles"])], "stand",
    [helper.make_tensor_value_info("readings", TensorProto.FLOAT, [1, 24])],
    [helper.make_tensor_value_info("angles", TensorProto.FLOAT, [1, 12])], [weights, stand])
model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 18)], ir_version=9)
onnx.checker.check_model(model)
onnx.save(model, Path(__file__).parent / "model.onnx")
