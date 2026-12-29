#!/usr/bin/env python3
"""将同一目录下的 classifier.pt、diffusion.pt 和 waist_gru.pt 导出为动态批量的 ONNX 模型。"""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import onnx
import onnxruntime as ort
import torch

from arm_model import load_models
from arm_sampling import RUN_DIR, STEPS, read_meta


@torch.no_grad()
def export_model(model, path, inputs, outputs, run_id):
    names = list(inputs)
    torch.onnx.export(
        model, tuple(inputs.values()), str(path), opset_version=17, dynamo=False,
        input_names=names, output_names=outputs,
        dynamic_axes={name: {0: "batch"} for name in names + outputs},
    )
    graph = onnx.load(str(path))
    onnx.helper.set_model_props(graph, {"run_id": run_id})
    onnx.checker.check_model(graph)
    onnx.save(graph, str(path))
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    session = ort.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])
    for n in (1, 8, 24):
        batch = {name: value[:n] for name, value in inputs.items()}
        expected = model(*batch.values())
        if isinstance(expected, torch.Tensor):
            expected = (expected,)
        actual = session.run(outputs, {name: v.numpy() for name, v in batch.items()})
        for name, pred, ref in zip(outputs, actual, expected):
            ref = ref.numpy()
            np.testing.assert_allclose(pred, ref, rtol=1e-4, atol=1e-5)
            print(f"{path.name} {name} batch={n} 最大绝对误差 {np.max(np.abs(pred - ref)):.3g}")


def export(folder):
    run_id = read_meta(folder)["run_id"]
    clf, net, waist = load_models(folder)
    xyz = torch.randn(24, 3)
    inputs = {"noisy": torch.randn(24, 14), "xyz": xyz, "t": torch.linspace(STEPS, 1, 24).long()}
    xyz_q = torch.cat((xyz, torch.rand(24, 14) * 2 - 1), dim=1)
    # 三个模型均通过结构和数值检查后再写入目标目录。
    with TemporaryDirectory(dir=folder) as tmp:
        stage = Path(tmp)
        export_model(clf, stage / "classifier.onnx", {"xyz": xyz}, ["logits"], run_id)
        export_model(net, stage / "diffusion.onnx", inputs, ["noise"], run_id)
        export_model(waist, stage / "waist_gru.onnx", {"xyz_q": xyz_q}, ["code_probs"], run_id)
        for name in ("classifier.onnx", "diffusion.onnx", "waist_gru.onnx"):
            (stage / name).replace(folder / name)
    print(f"导出完成 {folder}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoints", type=Path, default=RUN_DIR / "checkpoints")
    args = parser.parse_args()
    torch.manual_seed(42)
    torch.set_num_threads(1)
    export(args.checkpoints)
