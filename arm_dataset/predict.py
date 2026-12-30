#!/usr/bin/env python3
"""由 moveit_base_link 下的箱中心 XYZ（米）先生成 14 维预备构型，再为每组构型预测六位联动编码。

python predict.py --backend onnx --xyz 0.752692408 -0.036157519 0.829565727 --top-k 3 --all

python3 predict.py --backend onnx --xyz 0.752692408 -0.036157519 0.829565727 --count 1

success=false 表示越界或分类未通过，null 表示超出采样覆盖范围。
success=true 仅表示已生成候选，尚未经过 IK、碰撞或路径验证。



一、所需文件
保持以下目录结构：
arm_dataset/
├── predict.py
├── arm_sampling.py
└── runs/
    └── xyz_joint_gru/
        └── checkpoints/
            ├── classifier.onnx
            ├── diffusion.onnx
            ├── waist_gru.onnx
            ├── normalization.json
            └── coverage.npy
文件	作用
predict.py	推理入口
arm_sampling.py	DDIM去噪、归一化、候选排序
classifier.onnx	可行性分类
diffusion.onnx	生成14维关节构型
waist_gru.onnx	预测6位腰部联动编码
normalization.json	归一化参数、关节限位、分类阈值
coverage.npy	判断输入是否超出采样范围

pip install numpy==2.2.2 scipy==1.15.3 onnxruntime==1.22.1
"""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.special import expit

from arm_sampling import (CODES, RUN_DIR, cosine_schedule, ddim, denormalize, rank,
                          read_meta, timesteps, top_codes, waist_features)


class TorchBackend:
    def __init__(self, folder, device):
        import torch
        from arm_model import load_models

        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.clf, self.net, self.waist = load_models(folder, self.device)

    def classify(self, xyz):
        import torch

        with torch.no_grad():
            return self.clf(torch.as_tensor(xyz, device=self.device)).sigmoid().item()

    def codes(self, features):
        import torch

        with torch.no_grad():
            return self.waist(torch.as_tensor(features, device=self.device)).cpu().numpy()

    def sample(self, condition, bounds, steps, count, noise):
        import torch
        from arm_model import sample

        x = torch.as_tensor(condition, device=self.device)
        return sample(self.net, x, bounds, steps, count, noise)


class OnnxBackend:
    def __init__(self, folder, device, run_id):
        import onnxruntime as ort

        if device not in (None, "cpu"):
            raise ValueError("ONNX 后端仅支持 CPU")
        self.device = "cpu"
        self.alpha = cosine_schedule()
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        paths = [folder / name for name in ("classifier.onnx", "diffusion.onnx", "waist_gru.onnx")]
        for path in paths:
            if not path.is_file():
                raise FileNotFoundError(f"缺少 {path}，请运行 python export_onnx.py --checkpoints {folder}")
        self.clf, self.net, self.waist = [
            ort.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])
            for path in paths
        ]
        for net in (self.clf, self.net, self.waist):
            if net.get_modelmeta().custom_metadata_map.get("run_id") != run_id:
                raise ValueError("ONNX 与归一化参数来自不同训练批次，请重新导出 ONNX")

    def classify(self, xyz):
        logits, = self.clf.run(["logits"], {"xyz": xyz})
        return expit(logits).item()

    def codes(self, features):
        return self.waist.run(["code_probs"], {"xyz_q": features})[0]

    def sample(self, condition, bounds, steps, count, noise):
        times = timesteps(steps, count)
        cond = np.repeat(condition, count, axis=0)

        def denoise(noisy, t):
            inputs = {"noisy": noisy, "xyz": cond, "t": np.full(len(cond), t, dtype=np.int64)}
            return self.net.run(["noise"], inputs)[0]

        q = ddim(noise, denoise, times, self.alpha, np)
        return denormalize(q, bounds).reshape(len(condition), count, 14)


class Predictor:
    def __init__(self, folder=RUN_DIR / "checkpoints", device=None, backend="pt", seed=None):
        folder = Path(folder)
        self.meta = read_meta(folder)
        self.xyz = np.load(folder / "coverage.npy", allow_pickle=False)
        self.radius = self.distance(self.xyz).max()
        self.rng = np.random.default_rng(seed)
        if backend == "pt":
            self.backend = TorchBackend(folder, device)
        elif backend == "onnx":
            self.backend = OnnxBackend(folder, device, self.meta["run_id"])
        else:
            raise ValueError("backend 应为 pt 或 onnx")
        self.device = self.backend.device

    def distance(self, xyz):
        return np.linalg.norm((xyz - self.meta["origin"]) / [1, 1, 3], axis=-1)

    def predict(self, xyz, count=8, steps=20, threshold=None, return_all=False, top_k=1,
                *, check_coverage=True, sort_by_median=True):
        """默认按距中位数的距离排序。外部使用 FK 评分时可保留原始生成顺序。"""
        xyz = np.asarray(xyz, dtype=float)
        if xyz.shape != (3,) or not np.isfinite(xyz).all():
            raise ValueError("XYZ 必须为三个有限数值")
        meta = self.meta
        limit = meta["threshold"] if threshold is None else threshold
        if not 0 <= limit <= 1 or not 1 <= top_k <= len(CODES):
            raise ValueError("threshold 必须在 [0, 1] 范围内，top_k 必须为 1～64")
        timesteps(steps, count)
        half_x = np.abs(Rotation.from_quat(meta["xyzw"]).as_matrix()[0]) @ [0.311, 0.592, 0.395] / 2
        if xyz[0] - half_x < meta["min_x"]:
            return dict(success=False, reason="box_min_x")
        if check_coverage:
            nearest = np.linalg.norm(self.xyz - xyz, axis=1).min()
            if self.distance(xyz) > self.radius + 1e-9 or nearest > meta["step_m"] + 1e-9:
                return dict(success=None, reason="outside_coverage")
        x = ((xyz - meta["mean"]) / meta["std"]).astype(np.float32)[None]
        prob = self.backend.classify(x)
        if not np.isfinite(prob):
            raise ValueError("分类器输出包含非有限数值")
        if prob < limit:
            return dict(success=False, probability=prob, reason="classifier")

        # 一次扩散生成所有候选，每个构型与其编码一一对应。
        noise = self.rng.standard_normal((count, 14), dtype=np.float32)
        samples = self.backend.sample(x, meta["bounds"], steps, count, noise)
        joints = rank(samples, meta["bounds"])[0] if sort_by_median else samples[0]
        features = waist_features(np.repeat(x, count, axis=0), joints, meta["bounds"])
        probabilities = self.backend.codes(features)
        if probabilities.shape != (count, len(CODES)) or not np.isfinite(probabilities).all():
            raise ValueError("腰部编码概率形状或数值无效")
        orders = top_codes(probabilities, top_k)
        candidates = []
        for q, probs, order in zip(joints, probabilities, orders):
            item = dict(joints=q.tolist(), waist_code=f"{order[0]:06b}",
                        waist_probability=float(probs[order[0]]),
                        waist_bit_probabilities=(probs @ CODES).tolist())
            if top_k > 1:
                item["waist_candidates"] = [
                    dict(waist_code=f"{code:06b}", waist_probability=float(probs[code]))
                    for code in order
                ]
            candidates.append(item)
        result = dict(success=True, probability=prob, **candidates[0])
        if return_all:
            result["candidates"] = candidates
        return result


def format_output(value, indent=0):
    """每个字段单独一行，关节值和概率等数值数组保持紧凑。"""
    if isinstance(value, dict) and value:
        left, right = "{", "}"
        rows = (f"{json.dumps(key)}: {format_output(item, indent + 2)}" for key, item in value.items())
    elif isinstance(value, list) and value and isinstance(value[0], dict):
        left, right = "[", "]"
        rows = (format_output(item, indent + 2) for item in value)
    else:
        return json.dumps(value, allow_nan=False)
    pad = "\n" + " " * indent
    return left + pad + "  " + ("," + pad + "  ").join(rows) + pad + right


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--xyz", nargs=3, required=True, type=float)
    parser.add_argument("--checkpoints", type=Path, default=RUN_DIR / "checkpoints")
    parser.add_argument("--backend", choices=["pt", "onnx"], default="pt")
    parser.add_argument("--device", choices=["cpu", "cuda"], help="PT 默认优先 CUDA，ONNX 使用 CPU")
    parser.add_argument("--top-k", type=int, default=1, help="每个构型保留概率最高的 K 个联动编码，默认 1")
    parser.add_argument("--count", type=int, default=8, help="扩散生成的构型总数，默认 8")
    parser.add_argument("--steps", type=int, default=20)
    parser.add_argument("--threshold", type=float)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--all", action="store_true", help="输出所有构型及各自的联动编码")
    args = parser.parse_args()
    if args.backend == "pt":
        import torch

        torch.set_num_threads(min(4, torch.get_num_threads()))
    elif args.device == "cuda":
        parser.error("ONNX 后端使用 CPU，请指定 --device cpu 或省略 --device")
    try:
        predictor = Predictor(args.checkpoints, device=args.device, backend=args.backend, seed=args.seed)
        if predictor.device == "cuda":
            torch.cuda.synchronize()
        start = perf_counter()
        output = predictor.predict(args.xyz, count=args.count, steps=args.steps, threshold=args.threshold,
                                   return_all=args.all, top_k=args.top_k)
        if predictor.device == "cuda":
            torch.cuda.synchronize()
        output["inference_ms"] = round((perf_counter() - start) * 1000, 3)
        print(format_output(output))
    except (FileNotFoundError, ValueError) as exc:
        parser.error(str(exc))
