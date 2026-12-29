"""PyTorch 与 ONNX Runtime 共用的联动编码、DDIM 采样和关节后处理。"""
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
RUN_DIR = ROOT / "runs" / "xyz_joint_gru"
ARCH = "xyz_ddpm3_joint_gru17_v1"
STAGES = 6
# 首位对应规划阶段 1。行号与二进制串的整数值一致，包含 000000。
CODES = np.array([[int(b) for b in f"{i:06b}"] for i in range(2**STAGES)], dtype=np.float32)
STEPS = 1000


def read_meta(folder):
    path = folder / "normalization.json"
    if not path.is_file():
        raise FileNotFoundError(f"找不到 {path}，请先运行 train.py 或指定 --checkpoints")
    meta = json.loads(path.read_text(encoding="utf-8"))
    if meta.get("architecture") != ARCH:
        raise ValueError("请使用 XYZ 扩散模型和 17 维构型 GRU 配套的检查点")
    return meta


def top_codes(probabilities, k):
    """按完整序列联合概率排序，概率相同时保持编码顺序。"""
    if not 1 <= k <= len(CODES):
        raise ValueError("top_k 必须为 1～64")
    return np.argsort(-probabilities, axis=-1, kind="stable")[..., :k]


def cosine_schedule():
    t = np.linspace(0, 1, STEPS + 1)
    a = np.cos((t + 0.008) / 1.008 * np.pi / 2) ** 2
    return np.maximum(a / a[0], 1e-6).astype(np.float32)


def timesteps(steps, count):
    if not 1 <= steps <= STEPS or count < 1:
        raise ValueError(f"steps 应在 1～{STEPS} 之间，count 必须为正数")
    return np.linspace(STEPS, 0, steps + 1).round().astype(int)


def ddim(q, denoise, times, alpha, xp):
    """eta=0。xp 为 torch 或 numpy，计算始终在对应后端进行。"""
    for t, prev in zip(times, times[1:]):
        a, ap = alpha[t], alpha[prev]
        noise = denoise(q, int(t))
        clean = xp.clip((q - xp.sqrt(1 - a) * noise) / xp.sqrt(a), -1, 1)
        q = xp.sqrt(ap) * clean + xp.sqrt(1 - ap) * noise
    return q


def waist_features(xyz, joints, bounds):
    """每行对应同一位置和构型。xyz 已标准化，joints 的单位为米和弧度。"""
    lo, hi = np.asarray(bounds).T
    normalized = np.clip(2 * (joints - lo) / (hi - lo) - 1, -1, 1)
    return np.concatenate((xyz, normalized), axis=-1).astype(np.float32)


def denormalize(raw, bounds):
    if not np.isfinite(raw).all():
        raise ValueError("模型输出包含非有限数值")
    lo, hi = np.asarray(bounds).T
    return np.clip(lo + (raw.astype(np.float64, copy=False) + 1) * 0.5 * (hi - lo), lo, hi)


def rank(candidates, bounds):
    """按与候选中位数的归一化距离排序，只返回实际生成的构型。"""
    lo, hi = np.asarray(bounds).T
    center = np.median(candidates, axis=1, keepdims=True)
    distance = np.linalg.norm((candidates - center) / (hi - lo), axis=-1)
    order = np.argsort(distance, axis=1, kind="stable")
    return np.take_along_axis(candidates, order[..., None], axis=1)
