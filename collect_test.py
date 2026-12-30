#!/usr/bin/env python3
"""比较所选抱箱规划方式，只规划，不执行机器人动作。

python3 collect_test.py --nums 10 --methods table model
python3 collect_test.py --nums 10 --seed 42
python3 collect_test.py --nums 10 --outside
python3 collect_test.py --nums 2 --output /tmp/compare.jsonl

--outside 只采原椭球外的壳层，X、Y 各向两侧扩 5 cm，Z 向两侧扩 25 cm。
所有采样模式均跳过模型的训练范围检查，保留箱体最小 X 限制和分类阈值。
pick2.json → 在已采集的椭球半径及 XYZ 极值内连续均匀采样，姿态不变
  ├─ table：欧氏距离最近的一条记录 → 14 轴初值 + 联动编码（遇 false 直接失败）
  ├─ model：ONNX 分类 → 默认生成 8 组构型及各自的最高概率编码 → 按四项加权成本选一组
  │  双臂预备位 FK 位置误差 50%、姿态误差 25%、(1 - 编码置信度) 15%、当前关节距离 10%。
  │  每项在有效候选间归一化到 [0, 1]，总成本最低者只规划一次。
  └─ fixed：首轮用菜单 6 固定初值，后续轮次由 Python 在 URDF 限位内均匀重采样。
     每轮先纯双臂再躯干联动，保留直线回溯；完整规划成功即停，最多 10 轮。
     这是预备位的整轮重试，不会重新开启 KDL 内部扰动。
前两种按目标箱位校正一次预备位 IK，再逐段按编码执行规划，0 纯臂、1 躯干联动。
任一环节失败即结束本方法。三种方法均须通过完整路径、碰撞、同步及预备位检查。
每个点轮换方法顺序；计时包含查表/推理和完整规划，不含初始化、采样和清理。


初步测试 model：ONNX在outside和范围内的成功率都大于另外两个
"""
import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from time import monotonic

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from scipy.spatial import cKDTree

import box as b
from collect_arm import Collector, JOINTS, OUTPUT, SAMPLE_TIMEOUT_SEC, SampleTimeout

# predict.py 以独立脚本方式导入同目录的 arm_sampling。
sys.path.insert(0, str(OUTPUT.parent))
from predict import Predictor

METHODS = ("table", "model", "fixed")
OUTSIDE_MARGIN_M = np.array([0.05, 0.05, 0.25])
MODEL_WEIGHTS = dict(fk_position=0.50, fk_orientation=0.25, code_confidence=0.15, joint_distance=0.10)


def choose_model_candidate(candidates, bounds, current, pregrasp, forward_poses):
    """用实际预备位目标给每组构型打分，每次 FK 同时求左右 TCP。"""
    links = [link for _, link, _, _ in b.ARMS]
    targets = [pregrasp[frame] for _, _, frame, _ in b.ARMS]
    start = np.array([current[name] for name in JOINTS])
    lo, hi = np.asarray(bounds, dtype=float).T
    valid, costs = [], []
    for index, candidate in enumerate(candidates, 1):
        q = np.asarray(candidate["joints"], dtype=float)
        confidence = candidate["waist_probability"]
        if q.shape != start.shape or not np.isfinite(q).all() or not 0 <= confidence <= 1:
            continue
        state = {**current, **dict(zip(JOINTS, q.tolist()))}
        poses = forward_poses(state, links)
        if poses is None:
            continue
        position, orientation = [], []
        for link, target in zip(links, targets):
            actual = poses[link]
            position.append(np.linalg.norm(b.position_xyz(actual) - b.position_xyz(target)))
            orientation.append((b.pose_rotation(target).inv() * b.pose_rotation(actual)).magnitude())
        distance = np.linalg.norm((q - start) / (hi - lo))
        metrics = (np.mean(position), np.mean(orientation), 1 - confidence, distance)
        if np.isfinite(metrics).all():
            valid.append((index, candidate))
            costs.append(metrics)
    if not valid:
        return None

    # 误差和距离越小越好，编码联合概率越高越好。同值指标不影响排名。
    costs = np.asarray(costs)
    span = np.ptp(costs, axis=0)
    normalized = np.divide(costs - costs.min(axis=0), span, out=np.zeros_like(costs), where=span > 1e-12)
    scores = normalized @ np.array(list(MODEL_WEIGHTS.values()))
    best = int(np.argmin(scores))
    index, candidate = valid[best]
    details = dict(candidate_index=index, candidate_count=len(candidates), valid_count=len(valid),
                   score=float(scores[best]), fk_position_mm=float(costs[best, 0] * 1000),
                   fk_orientation_deg=float(np.degrees(costs[best, 1])),
                   waist_probability=candidate["waist_probability"], joint_distance=float(costs[best, 3]))
    return candidate, details


def joint_limits():
    """读取 G01 位置限位，不使用 box.py 的自定义采样区间。"""
    import ik_test as ik

    joints = ik.parse_urdf_joints(ik.expand_xacro(ik.URDF_XACRO))
    limits = {j.name: (j.lower, j.upper) for j in joints.values() if j.name in JOINTS}
    for name in JOINTS:
        lo, hi = limits.get(name, (None, None))
        if lo is None or hi is None or not np.isfinite([lo, hi]).all() or lo >= hi:
            raise ValueError(f"{name} 缺少有效 URDF 位置限位")
    return limits


class Table:
    def __init__(self, path):
        raw = path.read_text(encoding="utf-8").rstrip()
        # 兼容采集被中断后仅缺末尾 ]} 的文件；不更改原始数据。
        if raw.endswith(","):
            raw = raw[:-1] + "]}"
        data = json.loads(raw)
        if (data["frame"] != b.SCENE_FRAME or data["joints"] != list(JOINTS)
                or data["units"] != "m,rad"):
            raise ValueError("采集文件的坐标系、关节顺序或单位不匹配")
        self.rows = data["samples"]
        self.origin = np.asarray(data["origin"])
        self.rotation = b.Rotation.from_quat(data["xyzw"])
        self.start = dict(zip(sorted(b.ARM_JOINTS + b.BODY_JOINTS), data["start"], strict=True))
        xyz = np.asarray([row[0] for row in self.rows], dtype=float)
        self.tree = cKDTree(xyz)
        self.low, self.high = xyz.min(0), xyz.max(0)
        self.radius = self.distance(xyz).max()

    def distance(self, xyz):
        return np.linalg.norm((xyz - self.origin) / [1, 1, 3], axis=-1)

    def points(self, rng, count, *, outside=False):
        low, high = self.low, self.high
        if outside:
            # 椭球半轴和实际采集的 XYZ 极值分别扩展，排除原椭球内部。
            low, high = low - OUTSIDE_MARGIN_M, high + OUTSIDE_MARGIN_M
            outer_axes = self.radius * np.array([1, 1, 3]) + OUTSIDE_MARGIN_M
        for _ in range(count):
            while True:
                xyz = rng.uniform(low, high)
                inside = self.distance(xyz) <= self.radius
                if inside == outside:
                    continue
                if outside and np.linalg.norm((xyz - self.origin) / outer_axes) > 1:
                    continue
                yield xyz
                break

    def lookup(self, xyz):
        distance, i = self.tree.query(xyz)
        row = self.rows[i]
        info = dict(nearest_xyz=row[0], distance_mm=round(distance * 1000, 3))
        if row[1] is False:
            return dict(info, success=False, reason="nearest_false")
        return dict(info, success=True, joints=row[1], waist_code=row[2])


class PlanningClient:
    """只在单次模式限制 OMPL 请求内部的规划尝试次数。"""
    def __init__(self, client):
        self.client = client
        self.single = False

    def wait_for_server(self, timeout_sec):
        return self.client.wait_for_server(timeout_sec=timeout_sec)

    def send_goal_async(self, goal):
        if self.single:
            goal.request.num_planning_attempts = 1
        return self.client.send_goal_async(goal)


class Comparison(Collector):
    def __init__(self, methods=METHODS):
        super().__init__()
        self.plan_client = PlanningClient(self.plan_client)
        if "fixed" in methods:
            self.limits = joint_limits()

    def pregrasp_candidates(self, current, pregrasp):
        if self.method != "fixed":
            # 直接复用规划器生成的预备位，保留左右臂各自的手眼标定偏差。
            choice = self.prediction
            if self.method == "model":
                started = monotonic()
                selected = choose_model_candidate(choice["candidates"], self.bounds, current,
                                                  pregrasp, self.forward_poses)
                self.selection["selection_ms"] = round(self.selection["selection_ms"] + (monotonic() - started) * 1000, 3)
                if selected is None:
                    self.failure = "no_valid_fk_candidate"
                    return
                choice, details = selected
                self.selection.update(details)
            q = choice["joints"]
            self.code = choice["waist_code"]
            if len(q) != len(JOINTS) or not np.isfinite(q).all() or not set(self.code) <= {"0", "1"}:
                raise ValueError("初值或联动编码无效")
            self.selection["code"] = self.code
            self.failure = "pregrasp_ik"
            yield from self.fixed_pregrasp_candidates(current, pregrasp, dict(zip(JOINTS, q)), body_only=True)
            return

        (lg, ll, lf, _), (rg, rl, rf, _) = b.ARMS
        arm_seed = {**current, **b.FIXED_ARM_SEED}
        for attempt in range(1, b.FIXED_PICK_IK_ROUNDS + 1):
            self.rounds = attempt
            for group, lead, names in (("dual_arm", lg, b.ARM_JOINTS),
                                       ("dual_arm_body", "left_body", JOINTS)):
                # plan_box_pick 验证直线前会移除箱体。候选失败后恢复，再做新一轮碰撞检测。
                if not self.scene_boxes:
                    self.apply_scene(*self.pick_obstacles)
                seed = arm_seed.copy()
                if group == "dual_arm_body":
                    seed.update(b.PREGRASP_TORSO_SEED)
                if attempt > 1:
                    # 每次只重采当前 IK 组；纯臂保持现场躯干，联动时右臂沿用左臂求出的躯干。
                    for name in names[:-6]:
                        seed[name] = self.retry_rng.uniform(*self.limits[name])
                left = self._solve_ik(lead, ll, pregrasp[lf], seed, plan_frame=b.SCENE_FRAME)
                if left is None or not all(k in left for k in names[:-6]):
                    continue
                target = {k: left[k] for k in names[:-6]}
                right_seed = {**arm_seed, **target} if group == "dual_arm_body" else arm_seed.copy()
                if attempt > 1:
                    for name in names[-6:]:
                        right_seed[name] = self.retry_rng.uniform(*self.limits[name])
                right = self._solve_ik(rg, rl, pregrasp[rf], right_seed, plan_frame=b.SCENE_FRAME)
                if right is None or not all(k in right for k in names[-6:]):
                    continue
                target.update({k: right[k] for k in names[-6:]})
                yield group, names, target, f"{group} 第 {attempt} 轮"

    def plan_box_lines(self, start, pregrasp, grasp, moves, cache):
        if self.method != "fixed":
            # 原流程在 OMPL 末点偏差过大时会再次规划直线，单次模式直接判失败。
            if self.line_started:
                self.failure = "endpoint_mismatch"
                return None
            self.line_started = True
            if len(self.code) != 1 + len(moves):
                self.failure = "code_length"
                return None
        lines = super().plan_box_lines(start, pregrasp, grasp, moves, cache)
        if lines is not None:
            self.failure = "preparation_or_endpoint"
        return lines

    def next_mode(self):
        self.failure = f"stage_{self.stage + 1}"
        bit = self.code[self.stage]
        self.stage += 1
        return bit == "1"

    def cartesian_candidates(self, start, starts, targets, synchronized=False, cache=None,
                             *, speed_scale=b.ARM_SPEED_SCALE):
        if self.method == "fixed":
            yield from super().cartesian_candidates(start, starts, targets, synchronized, cache,
                                                    speed_scale=speed_scale)
            return
        if self.next_mode():
            path = self.plan_shared_body_line(start, starts, targets, *b.ARMS, speed_scale=speed_scale)
        else:
            path = self.plan_cartesian(start, targets, cache, speed_scale=speed_scale)
        if path is not None and self.validate_path(path, start, (starts, targets), synchronized):
            yield path

    def retreat_candidates(self, start, retreat):
        if self.method == "fixed":
            yield from super().retreat_candidates(start, retreat)
            return
        result = self.plan_rigid_retreat(start, retreat, b.ARMS, self.next_mode())
        if result is None:
            return
        path, progress = result
        v, a = b.retreat_peaks(path)
        if (np.all(v <= b.ARM_SPEED_SCALE + 1e-8) and np.all(a <= b.ARM_SPEED_SCALE + 1e-8)
                and self.validate_path(path, start, retreat=retreat, progress=progress)):
            yield path

    def trial(self, method, current, pose, arms, delta, table, model):
        self.method = method
        self.plan_client.single = method != "fixed"
        self.failure = "no_complete_plan"
        self.rounds = 0
        self.stage = 0
        self.line_started = False
        info = {"success": False}
        start = monotonic()
        self.deadline = start + SAMPLE_TIMEOUT_SEC
        try:
            if b.box_min_x(pose) < b.BOX_MIN_X_LIMIT_M:
                return dict(info, reason="box_min_x")
            if method != "fixed":
                xyz = b.position_xyz(pose)
                prediction = (table.lookup(xyz) if method == "table" else
                              model.predict(xyz, return_all=True, top_k=1, sort_by_median=False,
                                            check_coverage=False))
                info["selection_ms"] = round((monotonic() - start) * 1000, 3)
                for key in ("nearest_xyz", "distance_mm", "probability"):
                    if key in prediction:
                        info[key] = prediction[key]
                if not prediction["success"]:
                    return dict(info, reason=prediction["reason"])
                self.selection = info
                self.prediction = prediction
                if method == "model":
                    self.bounds = model.meta["bounds"]
            result = self._plan_sample(current, pose, arms, delta)
            if monotonic() >= self.deadline:
                raise SampleTimeout
            if result[0] is False:
                return dict(info, reason=self.failure)
            if method != "fixed" and result[1] != self.code:
                raise RuntimeError("实际轨迹联动模式与指定编码不符")
            return dict(info, success=True, code=result[1], joints=result[0])
        except SampleTimeout:
            return dict(info, reason="timeout")
        finally:
            self.deadline = None


def summary(records, methods=METHODS):
    stats = {}
    for method in methods:
        trials = [row[method] for row in records]
        passed = [r["seconds"] for r in trials if r["success"]]
        elapsed = [r["seconds"] for r in trials]
        stats[method] = dict(total=len(trials), success=len(passed),
                             success_rate=round(len(passed) / len(trials), 5),
                             mean_s=round(float(np.mean(elapsed)), 4),
                             median_s=round(float(np.median(elapsed)), 4),
                             success_mean_s=round(float(np.mean(passed)), 4) if passed else None)
    return stats


def compare(node, args, table, model, stream):
    methods = args.methods
    node.check_services()
    current = node.read_joints()
    if current is None:
        raise RuntimeError("未获取完整机器人状态")
    # 用采集时的标定状态恢复两臂抓取偏差，实际规划始终从本轮统一的 current 出发。
    center, arms = node.origin(table.start)
    if (np.linalg.norm(b.position_xyz(center) - table.origin) > 1e-4 or
            (b.pose_rotation(center).inv() * table.rotation).magnitude() > 1e-4):
        raise ValueError("当前标定与 pick2.json 的起始位姿不一致")
    original = node.original_box()
    records = []
    rng = np.random.default_rng(args.seed)

    def save(row):
        print(json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")),
              file=stream, flush=True)

    metadata = dict(seed=args.seed, nums=args.nums, methods=methods, current=current,
                    xyzw=table.rotation.as_quat().tolist(), timeout_s=SAMPLE_TIMEOUT_SEC)
    if "model" in methods:
        metadata["run_id"] = model.meta["run_id"]
        metadata["model_weights"] = MODEL_WEIGHTS
    if "fixed" in methods:
        metadata.update(fixed_max_rounds=b.FIXED_PICK_IK_ROUNDS, fixed_retry="uniform_urdf")
    if args.outside:
        metadata.update(outside=True, outside_margin_m=OUTSIDE_MARGIN_M.tolist())
    save(metadata)
    try:
        for i, xyz in enumerate(table.points(rng, args.nums, outside=args.outside)):
            pose = b.make_pose(xyz, table.rotation)
            delta = xyz - table.origin
            # 箱位、模型和重试各自独立；上一点提前成功不会改变下一点的初值。
            if "fixed" in methods:
                node.retry_rng = np.random.default_rng([args.seed, i, 1])
            offset = i % len(methods)
            order = methods[offset:] + methods[:offset]
            row = dict(index=i + 1, xyz=xyz.tolist())
            print(f"[{i+1}/{args.nums}] XYZ={xyz.round(6).tolist()}", flush=True)
            for method in order:
                start = monotonic()
                result = node.trial(method, current, pose, arms, delta, table, model)
                result["seconds"] = round(monotonic() - start, 6)
                if method == "fixed":
                    result["rounds"] = node.rounds
                row[method] = result
                detail = f" rounds={node.rounds}" if method == "fixed" else ""
                if "candidate_index" in result:
                    detail = (f" candidate={result['candidate_index']}/{result['candidate_count']}"
                              f" score={result['score']:.4f}")
                print(f"  {method:5} success={result['success']} time={result['seconds']:.4f}s "
                      f"{result.get('reason', '')} {result.get('code', '')}{detail}", flush=True)
                if node.scene_boxes:
                    node.apply_scene(b.CollisionObject(id=b.BOX_ID, operation=b.CollisionObject.REMOVE))
            save(row)
            records.append(row)
    finally:
        if original is not None:
            node.apply_scene(original)
        elif node.scene_boxes:
            node.apply_scene(b.CollisionObject(id=b.BOX_ID, operation=b.CollisionObject.REMOVE))
        if records:
            stats = summary(records, methods)
            report = dict(summary=stats)
            if "model" in methods and "table" in methods:
                report["model_success_table_failure"] = sum(
                    row["model"]["success"] and not row["table"]["success"] for row in records
                )
            save(report)
            print("方法     成功/总数   成功率    平均(s)   中位(s)   成功平均(s)")
            for method, item in stats.items():
                avg = item["success_mean_s"]
                print(f"{method:6} {item['success']:4}/{item['total']:<4} {item['success_rate']:7.2%} "
                      f"{item['mean_s']:9.4f} {item['median_s']:9.4f} {avg if avg is not None else '-'}")
            if "model_success_table_failure" in report:
                print(f"模型成功、查表失败的箱位数 {report['model_success_table_failure']}/{len(records)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--methods", nargs="+", choices=METHODS, default=METHODS,
                        help="选择对比方法，默认全部。仅查表和 ONNX 用 --methods table model")
    parser.add_argument("--nums", "--count", type=int, default=10, help="所选方法共用的随机箱位数量")
    parser.add_argument("--outside", action="store_true",
                        help="仅在原椭球外采样，X、Y 各外扩 5 cm，Z 外扩 25 cm")
    parser.add_argument("--seed", type=int, default=42, help="箱位、扩散模型和基线重试的随机种子")
    parser.add_argument("--output", type=Path, help="新 JSONL 文件，默认按时间命名")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if len(set(args.methods)) != len(args.methods):
        parser.error("--methods 中的方法不能重复")
    if args.nums < 1 or args.seed < 0:
        parser.error("样本数量须大于零，随机种子须非负")
    output = args.output or OUTPUT.with_name(datetime.now().strftime("compare_%Y%m%d_%H%M%S.jsonl"))
    table = Table(OUTPUT)
    model = None
    if "model" in args.methods:
        model = Predictor(backend="onnx", seed=args.seed)
        if (model.meta["joints"] != list(JOINTS) or
                not np.allclose(model.meta["origin"], table.origin) or
                not np.allclose(model.meta["xyzw"], table.rotation.as_quat())):
            raise ValueError("模型关节顺序或箱体基准位姿与查表数据不一致")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Comparison(args.methods)
    try:
        output.parent.mkdir(parents=True, exist_ok=True)
        print(f"结果文件 {output}", flush=True)
        with output.open("x", encoding="utf-8") as stream:
            compare(node, args, table, model, stream)
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, ValueError, OSError) as exc:
        print(exc, file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
