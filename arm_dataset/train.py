#!/usr/bin/env python3
"""训练独立的可行性 MLP、XYZ 条件 DDPM 和 XYZ＋关节构型自回归 GRU。"""
import argparse
import copy
import json
import sys
from pathlib import Path
from uuid import uuid4

import numpy as np
import torch
from torch.nn import functional as F

from arm_model import BOUNDS, JOINTS, Classifier, Denoiser, WaistGRU, load_base, sample, schedule
from arm_sampling import ARCH, CODES, ROOT, RUN_DIR, STAGES, STEPS, rank, top_codes, waist_features


def load_data(path, bounds):
    raw = path.read_text(encoding="utf-8")
    try:
        data = json.loads(raw)
    except json.JSONDecodeError as exc:
        # 采集器一行一条；只允许末条被截断或缺少数组、对象结束符。
        if exc.lineno < len(raw.rstrip().splitlines()) or '"samples":[' not in raw or raw.rstrip().endswith("}"):
            raise
        prefix, rows = raw.split('"samples":[', 1)
        lines = rows.strip().splitlines()
        if not lines:
            raise ValueError("samples 没有完整记录") from exc
        try:
            json.loads(lines[-1].rstrip(","))
        except json.JSONDecodeError:
            lines.pop()
        data = json.loads(prefix + '"samples":[' + '\n'.join(lines).rstrip(",") + "]}")
        print(f"尾部不完整，只读加载 {len(data['samples'])} 条完整样本", file=sys.stderr)
    if data["joints"] != JOINTS or data["frame"] != "moveit_base_link" or data["units"] != "m,rad":
        raise ValueError("数据关节顺序、坐标系或单位不匹配")
    rows = data.pop("samples")
    if not rows or any(not isinstance(r, list) or len(r) not in (2, 3, 4) for r in rows):
        raise ValueError("samples 为空或存在不完整记录")
    xyz = np.asarray([r[0] for r in rows], float)
    ok = np.array([r[1] is not False for r in rows])
    # 无解行的第三个字段可能是耗时，不能将它当作编码。000000 是有效的正样本标签。
    bits = np.zeros((len(rows), STAGES), dtype=np.float32)
    for i in np.flatnonzero(ok):
        code = rows[i][2] if len(rows[i]) >= 3 else None
        if not isinstance(code, str) or len(code) != STAGES or set(code) - {"0", "1"}:
            raise ValueError(f"samples[{i}] 的腰部编码应为六位 0/1 字符串，实际为 {code!r}")
        bits[i] = list(code)
    q = np.array([r[1] if valid else [0.] * 14 for valid, r in zip(ok, rows)])
    if xyz.shape != (len(rows), 3) or q.shape != (len(rows), 14) or not np.isfinite(xyz).all() or not np.isfinite(q).all():
        raise ValueError("位置或关节数据无效")
    lo, hi = bounds.T
    if ((q[ok] < lo - 1e-5) | (q[ok] > hi + 1e-5)).any():
        raise ValueError("样本超过 关节限位，请核对机器人版本")
    data["timeouts"] = sum(r[1] is False and len(r) >= 3 and r[-1] >= 100 for r in rows)
    return data, xyz, ok, q.clip(lo, hi), bits


def split(xyz, origin, seed):
    # 相同位置和同一个 3 cm 格块不会跨集合。仅用训练数据拟合统计量。
    blocks = np.rint((xyz - origin) * 100).astype(int) // 3
    keys, ids = np.unique(blocks, axis=0, return_inverse=True)
    order = np.random.default_rng(seed).permutation(len(keys))
    parts = np.split(order, [int(len(keys) * .8), int(len(keys) * .9)])
    return [np.flatnonzero(np.isin(ids.ravel(), part)) for part in parts]


def reuse_base(folder, data, xyz, mean, std, seed, device):
    """核对首版三维条件模型的坐标系、归一化和空间划分，避免用错旧权重。"""
    meta = json.loads((folder / "normalization.json").read_text(encoding="utf-8"))
    if meta.get("architecture") not in (None, ARCH):
        raise ValueError("需要首版 XYZ 模型或当前架构的检查点，不能使用 9 维条件扩散模型")
    if meta["seed"] != seed or any(meta[k] != data[k] for k in ("joints", "units", "frame", "origin", "xyzw")):
        raise ValueError("旧模型的数据定义或划分种子不匹配")
    if (not np.array_equal(np.load(folder / "coverage.npy", allow_pickle=False), xyz)
            or not np.allclose(meta["mean"], mean) or not np.allclose(meta["std"], std)
            or not np.allclose(meta["bounds"], BOUNDS)):
        raise ValueError("旧模型的采集位置或归一化参数不匹配")
    return load_base(folder, device)


def joint_noise_std(lift_mm, angle_deg, device):
    # 物理单位的高斯标准差转换为 [-1, 1] 中对应的各关节标准差。
    physical = np.array([lift_mm / 1000] + [np.deg2rad(angle_deg)] * 13)
    return torch.as_tensor(2 * physical / (BOUNDS[:, 1] - BOUNDS[:, 0]),
                           dtype=torch.float32, device=device)


def waist_loss(model, features, bits, noise_std=None):
    if noise_std is not None:
        joints = features[:, 3:]
        jittered = (joints + torch.randn_like(joints) * noise_std).clamp(-1, 1)
        features = torch.cat((features[:, :3], jittered), dim=1)
    return F.binary_cross_entropy_with_logits(model(features, bits), bits)


def fit(model, x, y, train, val, epochs, batch, *, task, noise_std=None):
    device = x.device
    diffusion = task == "diffusion"
    optimizer = torch.optim.AdamW(model.parameters(), lr=2e-4 if diffusion else 1e-3)
    ema = copy.deepcopy(model).requires_grad_(False) if diffusion else model
    alpha = schedule(device) if diffusion else None
    train = torch.as_tensor(train, device=device)
    val = torch.as_tensor(val, device=device)

    def loss(net, idx, generator=None, augment=False):
        if task == "classifier":
            return F.binary_cross_entropy_with_logits(net(x[idx]).flatten(), y[idx])
        if task == "waist_gru":
            return waist_loss(net, x[idx], y[idx], noise_std if augment else None)
        if not diffusion:
            raise ValueError(f"未知任务 {task}")
        t = torch.randint(1, STEPS + 1, (len(idx),), device=device, generator=generator)
        noise = torch.randn(len(idx), 14, device=device, generator=generator)
        a = alpha[t, None]
        noisy = a.sqrt() * y[idx] + (1 - a).sqrt() * noise
        return F.mse_loss(net(noisy, x[idx], t), noise)

    history, best, best_loss = [], None, float("inf")
    for epoch in range(1, epochs + 1):
        model.train()
        total = torch.zeros((), device=device)
        for idx in train[torch.randperm(len(train), device=device)].split(batch):
            optimizer.zero_grad(set_to_none=True)
            # 前半程用干净的实测构型，后半程只对训练集中的 14 轴做小扰动。
            value = loss(model, idx, augment=task == "waist_gru" and epoch > (epochs + 1) // 2)
            value.backward()
            optimizer.step()
            total += value.detach() * len(idx)
            if diffusion:
                with torch.no_grad():
                    torch._foreach_lerp_(list(ema.parameters()), list(model.parameters()), .001)
        ema.eval()
        with torch.no_grad():
            # 固定验证噪声，便于跨 epoch 比较。
            score = loss(ema, val, torch.Generator(device=device).manual_seed(42)).item()
        history.append([total.item() / len(train), score])
        if score < best_loss:
            best, best_loss = copy.deepcopy(ema.state_dict()), score
        if epoch == 1 or epoch % 10 == 0 or epoch == epochs:
            print(f"{task} {epoch}/{epochs} train={history[-1][0]:.5f} val={score:.5f}", flush=True)
    if best is None:
        raise RuntimeError("训练未得到有效验证损失")
    model.load_state_dict(best)
    return model.eval(), history


def classification(y, p, threshold):
    pred = p >= threshold
    cm = np.bincount(2 * y.astype(int) + pred.astype(int), minlength=4).reshape(2, 2)
    tn, fp, fn, tp = map(int, cm.ravel())
    return dict(accuracy=(tn + tp) / len(y), precision=tp / max(1, tp + fp),
                recall=tp / max(1, tp + fn), f1=2 * tp / max(1, 2 * tp + fp + fn),
                confusion_matrix=cm.tolist())


def waist_metrics(truth, probabilities):
    order = top_codes(probabilities, 5)
    # 逐位指标取概率最高的完整编码，不能用真实前缀替代预测前缀。
    predictions = CODES[order]
    correct = (predictions == truth[:, None, :]).all(axis=-1)
    stages = [classification(truth[:, i], predictions[:, 0, i], 0.5) for i in range(STAGES)]
    scores = {f"top{k}_accuracy": float(correct[:, :k].any(axis=1).mean()) for k in (1, 3, 5)}
    return dict(scores, stages=stages, bit_accuracy=float((predictions[:, 0] == truth).mean()))


def joint_metrics(prediction, truth):
    delta = np.abs(prediction - truth)
    angles = np.degrees(delta[:, 1:])
    return dict(lift_mae_mm=float(1000 * delta[:, 0].mean()),
                joint_mae_deg=angles.mean(0).tolist(), mean_angle_mae_deg=float(angles.mean()))


def plots(folder, histories, cm, waist):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    titles = {"classifier": "Feasibility BCE", "diffusion": "Diffusion MSE", "waist_gru": "Waist GRU BCE"}
    fig, axes = plt.subplots(1, len(histories), figsize=(4.5 * len(histories), 4), squeeze=False)
    for ax, (key, values) in zip(axes[0], histories.items()):
        name = titles[key]
        ax.plot(np.arange(1, len(values)+1), values)
        ax.legend(["Train", "Validation"])
        ax.set(title=name, xlabel="Epoch", ylabel="Loss")
    fig.tight_layout()
    fig.savefig(folder / "loss.png", dpi=140)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(4, 4))
    ax.imshow(cm, cmap="Blues")
    for i, row in enumerate(cm):
        for j, n in enumerate(row):
            ax.text(j, i, str(n), ha="center", va="center", color="white" if n > np.max(cm)/2 else "black")
    ax.set(xticks=[0, 1], yticks=[0, 1], xlabel="Prediction", ylabel="Label", title="Test confusion matrix")
    fig.tight_layout()
    fig.savefig(folder / "confusion_matrix.png", dpi=140)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(7, 4))
    names = [f"S{i+1}" for i in range(STAGES)] + ["Top-1", "Top-3", "Top-5"]
    scores = [s["accuracy"] for s in waist["stages"]] + [waist[f"top{k}_accuracy"] for k in (1, 3, 5)]
    bars = ax.bar(names, scores, color=["steelblue"] * STAGES + ["seagreen"] * 3)
    ax.bar_label(bars, fmt="%.3f", fontsize=8)
    ax.set(ylim=(0, 1.1), ylabel="Accuracy", title="Waist codes on generated joints (test)")
    fig.tight_layout()
    fig.savefig(folder / "waist_accuracy.png", dpi=140)
    plt.close(fig)


@torch.no_grad()
def evaluate_waist(model, features, truth, batch):
    probabilities = torch.cat([model(part) for part in features.split(batch)]).cpu().numpy()
    return waist_metrics(truth, probabilities)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=ROOT / "pick2.json")
    parser.add_argument("--output", type=Path, default=RUN_DIR)
    parser.add_argument("--reuse-base", type=Path, metavar="CHECKPOINT_DIR",
                        help="从指定目录复用首版可行性和 XYZ 扩散模型，只训练 waist_gru")
    parser.add_argument("--cls-epochs", type=int, default=200)
    parser.add_argument("--epochs", type=int, default=500, help="DDPM 训练轮数")
    parser.add_argument("--waist-epochs", type=int, default=200)
    parser.add_argument("--lift-noise-mm", type=float, default=2.0, help="GRU 后半程升降扰动标准差")
    parser.add_argument("--angle-noise-deg", type=float, default=1.0, help="GRU 后半程旋转关节扰动标准差")
    parser.add_argument("--batch-size", type=int, default=128)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = parser.parse_args()
    if min(args.cls_epochs, args.epochs, args.waist_epochs, args.batch_size) < 1:
        parser.error("训练轮数和批大小必须为正数")
    if any(not np.isfinite(n) or n < 0 for n in (args.lift_noise_mm, args.angle_noise_deg)):
        parser.error("关节扰动标准差应为非负有限数值")
    ckpt, result = args.output / "checkpoints", args.output / "results"
    if args.reuse_base and ckpt.resolve() == args.reuse_base.resolve():
        parser.error("输出目录不能覆盖复用的原始模型")
    torch.manual_seed(args.seed)
    torch.set_num_threads(min(4, torch.get_num_threads()))
    data, xyz, ok, q, codes = load_data(args.data, BOUNDS)
    train, val, test = split(xyz, data["origin"], args.seed)
    if any(len(np.unique(ok[part])) < 2 for part in (train, val, test)):
        parser.error("空间分组后每个集合都需要同时包含成功和失败样本")
    pos_train, pos_val, idx = (part[ok[part]] for part in (train, val, test))
    mean, std = xyz[train].mean(0), xyz[train].std(0).clip(min=1e-6)
    print(f"device={args.device} samples={len(xyz)} positive={ok.sum()} timeout={data['timeouts']} "
          f"train/val/test={len(train)}/{len(val)}/{len(test)}", flush=True)

    standardized = ((xyz - mean) / std).astype(np.float32)
    x = torch.as_tensor(standardized, device=args.device)
    y = torch.as_tensor(ok, dtype=torch.float32, device=args.device)
    bits = torch.as_tensor(codes, device=args.device)
    features = torch.as_tensor(waist_features(standardized, q, BOUNDS), device=args.device)
    histories = {}
    if args.reuse_base:
        clf, net = reuse_base(args.reuse_base, data, xyz, mean, std, args.seed, args.device)
        print(f"复用 {args.reuse_base} 下的 classifier.pt 和 diffusion.pt", flush=True)
    else:
        clf, histories["classifier"] = fit(Classifier().to(args.device), x, y, train, val,
                                           args.cls_epochs, args.batch_size, task="classifier")
        net, histories["diffusion"] = fit(Denoiser().to(args.device), x, features[:, 3:],
                                          pos_train, pos_val, args.epochs, args.batch_size, task="diffusion")

    with torch.no_grad():
        probs = clf(x).sigmoid().flatten().cpu().numpy()
    thresholds = np.arange(.05, .96, .01)
    threshold = max(thresholds, key=lambda t: classification(ok[val], probs[val], t)["f1"])
    # GRU 的监督标签只配对同一条采集记录的关节值，绝不把它赋给随机生成的构型。
    torch.manual_seed(args.seed)
    waist, histories["waist_gru"] = fit(
        WaistGRU().to(args.device), features, bits, pos_train, pos_val,
        args.waist_epochs, args.batch_size, task="waist_gru",
        noise_std=joint_noise_std(args.lift_noise_mm, args.angle_noise_deg, args.device))

    meta = dict(data, architecture=ARCH, run_id=uuid4().hex, mean=mean.tolist(), std=std.tolist(),
                bounds=BOUNDS.tolist(), threshold=round(float(threshold), 2), seed=args.seed)
    for folder in (ckpt, result):
        folder.mkdir(parents=True, exist_ok=True)
    for name, model in (("classifier", clf), ("diffusion", net), ("waist_gru", waist)):
        torch.save(model.state_dict(), ckpt / f"{name}.pt")
    (ckpt / "normalization.json").write_text(json.dumps(meta, allow_nan=False))
    np.save(ckpt / "coverage.npy", xyz)

    # 与默认部署流程相同，按候选中位数选构型。采集标签只在计算指标时使用。
    noise = np.random.default_rng(args.seed).standard_normal((len(idx) * 8, 14), dtype=np.float32)
    candidates = sample(net, x[idx], BOUNDS, count=8, noise=noise)
    pred = rank(candidates, BOUNDS)[:, 0]
    generated = torch.as_tensor(waist_features(standardized[idx], pred, BOUNDS), device=args.device)
    actual_stats = evaluate_waist(waist, features[idx], codes[idx], args.batch_size)
    generated_stats = evaluate_waist(waist, generated, codes[idx], args.batch_size)
    metrics = dict(samples=len(ok), positives=int(ok.sum()), timeouts=data["timeouts"],
                   split_sizes=list(map(len, (train, val, test))), threshold=meta["threshold"],
                   classification=classification(ok[test], probs[test], meta["threshold"]),
                   positive_test_count=len(idx), waist=generated_stats, waist_real_joints=actual_stats,
                   best_epochs={k: int(np.argmin(np.asarray(h)[:, 1])) + 1 for k, h in histories.items()},
                   reuse_base=str(args.reuse_base) if args.reuse_base else None,
                   lift_noise_mm=args.lift_noise_mm, angle_noise_deg=args.angle_noise_deg,
                   **joint_metrics(pred, q[idx]))
    text = json.dumps(metrics, indent=2, allow_nan=False)
    (result / "metrics.json").write_text(text + "\n")
    (result / "history.json").write_text(json.dumps(histories, allow_nan=False))
    print(text)
    plots(result, histories, metrics["classification"]["confusion_matrix"], generated_stats)


if __name__ == "__main__":
    main()
