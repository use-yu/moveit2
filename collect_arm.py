#!/usr/bin/env python3
"""G01 单箱离线数据采集。加载 ROS 2 和工作空间环境后运行 python3 collect_arm.py。
请先启动 MoveIt 仿真，在同一 ROS 域运行。采集只规划，沿用仿真场景中的其他障碍物。Ctrl+C 后原命令续采。
--preview 预览网格，--status 查看进度，--rounds 1 只跑第一轮，--limit 1 只完成一个新位置。
dataset.json 的 samples 只含已完成的位置。xyz 单位米，solutions 每行依次为升降(m)、
腰部(rad)、左臂和右臂各六轴(rad)。空列表表示本次未找到可行构型或箱底低于地面。
resume 仅用于续采，训练时忽略。
"""
import argparse
from contextlib import contextmanager
import fcntl
import hashlib
import itertools
import json
import logging
import os
from pathlib import Path
from time import monotonic

import numpy as np
import yaml
import box as b
from moveit_msgs.msg import MoveItErrorCodes as Codes
from rclpy.signals import SignalHandlerOptions

ROOT = Path(__file__).resolve().parent
SIM_MARKER_ID = 1
SIM_MARKER_XYZ_M = (0.06834, 0.030735, 0.72)
SIM_MARKER_ROTVEC_RAD = (0.656389, 0.670438, -1.472261)
X_RANGE_M, Y_RANGE_M, Z_RANGE_M = 0.60, 0.30, 0.80
RANGES = np.array([X_RANGE_M, Y_RANGE_M, Z_RANGE_M])
RELEASE_Z_M = 0.725
COLLECTION_BOX_ID = "collect_arm_sample_box"
MAX_SOLUTIONS = 5
JOINTS = b.SHARED_PATH_JOINTS
STAGES = ("预备", "接近", "抬升", "后退", "下降", "再下降", "张开")
LOG = logging.getLogger("collect_arm")
# 只有正常返回的几何、规划失败计为负样本。通信、超时、配置错误保留断点。
PLAN_RESULTS = {
    Codes.SUCCESS, Codes.PLANNING_FAILED, Codes.INVALID_MOTION_PLAN, Codes.NO_IK_SOLUTION,
    Codes.START_STATE_IN_COLLISION, Codes.START_STATE_VIOLATES_PATH_CONSTRAINTS,
    Codes.GOAL_IN_COLLISION, Codes.GOAL_VIOLATES_PATH_CONSTRAINTS, Codes.GOAL_CONSTRAINTS_VIOLATED,
}
CONFIG = ROOT / "g01_moveit_config/config"
INITIAL = CONFIG / "initial_positions.yaml"


def grid(round_id):
    """每轴从 5 点开始二分加密，前两轮全范围，以后每轮缩小 5%，最低保留 80%。"""
    half = 2 ** round_id
    radius = half * max(80, 100 - 5 * max(0, round_id - 2)) // 100
    return half, radius


def round_count(r):
    _, radius = grid(r)
    count = (2 * radius + 1) ** 3
    if r > 1:
        old = min(grid(r - 1)[1], radius // 2)
        count -= (2 * old + 1) ** 3
    return count


def offsets(r):
    half, radius = grid(r)
    # 整数网格标识避免浮点误差。偶数三元组已在上轮或更早轮次覆盖。
    axis = sorted(range(-radius, radius + 1), key=abs)
    for i, j, k in itertools.product(axis, repeat=3):
        if r > 1 and not ((i | j | k) & 1):
            continue
        yield f"{r}/{i}/{j}/{k}", RANGES * (np.array([i, j, k]) / half)


def configuration():
    files = [Path(b.__file__), b.CALIBRATION_FILE, INITIAL, CONFIG / "G01.srdf",
             CONFIG / "kinematics.yaml", CONFIG / "ompl_planning.yaml", b.JOINT_LIMITS_FILE,
             CONFIG / "G01.urdf.xacro", *sorted((ROOT / "moveit_resources/g01_description/urdf").glob("*.urdf"))]
    return dict(version=1, frame=b.SCENE_FRAME, ranges=RANGES.tolist(), release_z=RELEASE_Z_M,
                grid="5,9,17,...; full/full/95%/90%/85%/80%", initial=yaml.safe_load(
                    INITIAL.read_text())["initial_positions"], marker_id=SIM_MARKER_ID,
                marker_xyz=SIM_MARKER_XYZ_M, marker_rotvec=SIM_MARKER_ROTVEC_RAD,
                joints=JOINTS, stages=STAGES, max_solutions=MAX_SOLUTIONS,
                speed=b.ARM_SPEED_SCALE, seed=b.UNLOAD_PLACE_IK_RANDOM_SEED,
                attempts=[b.UNLOAD_PLACE_ARM_IK_ATTEMPTS, b.UNLOAD_PLACE_BODY_IK_ATTEMPTS,
                          b.UNLOAD_PLACE_RIGHT_IK_ATTEMPTS_PER_BODY],
                sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in files})


def signature(config, origin):
    # 保留配置校验，避免换标定文件或初始关节后误续采。
    raw = json.dumps([config, np.round(origin["center"], 7).tolist(),
                      np.round(origin["xyzw"], 7).tolist()], sort_keys=True, allow_nan=False)
    return hashlib.sha256(raw.encode()).hexdigest()


def summary(data):
    samples = data["samples"]
    LOG.info("已完成 %d 个位置，有解 %d 个，成功构型 %d 组", len(samples),
             sum(bool(s["solutions"]) for s in samples), sum(len(s["solutions"]) for s in samples))
    if data["resume"]:
        job = data["resume"]
        LOG.info("未完成位置 %s，剩余 %d 个候选，已找到 %d 组", job["xyz"],
                 len(job["pending"]), len(job["solutions"]))


def encode(obj):
    return json.dumps(obj, ensure_ascii=False, allow_nan=False)


class Dataset:
    """整份文件原子替换。已完成位置只编码一次，每次更新仅重新编码当前断点。"""
    def __init__(self, path, config, origin, node=None):
        self.path = path
        self.signature = signature(config, origin)
        self.samples = []
        self.resume = None
        if path.exists():
            data = json.loads(path.read_text())
            if data["signature"] != self.signature:
                if node is None or not previous_strategy(data, config, origin):
                    raise ValueError("采集配置或采样中心变化，请用 --output 指定新目录")
                recheck_previous(path, data, node, origin)
                self.signature = signature(config, origin)
            self.samples = data["samples"]
            self.resume = data["resume"]
        self.lines = [self.format_sample(sample) for sample in self.samples]
        if path.exists() and data["signature"] != self.signature:
            self.save()

    @staticmethod
    def format_sample(sample):
        rows = ",\n      ".join(map(encode, sample["solutions"]))
        values = "[\n      " + rows + "\n    ]" if rows else "[]"
        return '    {"xyz": ' + encode(sample["xyz"]) + ', "solutions": ' + values + '}'

    def finish(self, xyz, solutions):
        sample = dict(xyz=xyz, solutions=solutions)
        self.lines.append(self.format_sample(sample))
        self.samples.append(sample)
        self.resume = None
        self.save()

    def save(self):
        tmp = self.path.with_suffix(".tmp.json")
        with tmp.open("w", encoding="utf-8") as f:
            f.write('{\n  "samples": [\n')
            f.write(",\n".join(self.lines))
            f.write('\n  ],\n  "resume": ' + encode(self.resume))
            f.write(',\n  "signature": ' + encode(self.signature) + '\n}\n')
            f.flush()
            os.fsync(f.fileno())
        tmp.replace(self.path)


class Collector(b.BoxNode):
    """只初始化规划客户端，不调用 BoxNode 中的控制器、执行动作或发布器初始化。"""
    def __init__(self):
        b.Node.__init__(self, "offline_box_collector")
        self.scene_used = False
        self.calls = 0
        self.next_report = float("inf")
        self.scene_client = self.create_client(b.ApplyPlanningScene, "apply_planning_scene")
        self.ik_client = self.create_client(b.GetPositionIK, "compute_ik")
        self.plan_client = b.ActionClient(self, b.MoveGroup, "move_action")
        self.cartesian_client = self.create_client(b.GetCartesianPath, "compute_cartesian_path")
        self.validity_client = self.create_client(b.GetStateValidity, "check_state_validity")
        self.fk_client = self.create_client(b.GetPositionFK, "compute_fk")
        self.planning_clients = [self.scene_client, self.ik_client, self.fk_client,
                        self.cartesian_client, self.validity_client]

    def wait_result(self, future, label, timeout):
        result = super().wait_result(future, label, timeout)
        if result is None or getattr(result, "accepted", True) is False:
            raise RuntimeError(f"{label}超时、异常或被拒绝")
        code = getattr(getattr(result, "result", result), "error_code", None)
        if code is not None and code.val not in PLAN_RESULTS:
            raise RuntimeError(f"{label}返回 {b._moveit_error_name(code.val)}")
        return result

    def call_service(self, client, request, timeout=b.TIMEOUT_SEC):
        result = super().call_service(client, request, timeout)
        if result is None:
            raise RuntimeError(f"{client.srv_name} 不可用")
        return result

    def forward_poses(self, state, links):
        result = super().forward_poses(state, links)
        if result is None:
            raise RuntimeError("MoveIt FK 返回无效数据")
        return result

    def apply_scene(self, *objects):
        # 父类在直线验证时按 BOX_ID 移除箱子，映射到采集专用 ID，保护已有仿真箱体。
        for obj in objects:
            if obj.id == b.BOX_ID:
                obj.id = COLLECTION_BOX_ID
        self.scene_used = True
        scene = b.PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = list(objects)
        if not self.call_service(self.scene_client, b.ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError("更新采集场景失败")
        return True

    def origin(self, initial):
        self.initial = {k: float(v) for k, v in initial.items()}
        # 只将 YAML 关节值用于规划请求。box_poses 的 FK 直接请求 moveit_base_link 位姿。
        marker = b.make_pose(SIM_MARKER_XYZ_M, b.Rotation.from_rotvec(SIM_MARKER_ROTVEC_RAD))
        result = self.box_poses({SIM_MARKER_ID: marker}, self.initial)
        if result is None:
            raise RuntimeError("无法计算采样中心")
        poses, arms, _ = result
        tag, box = poses[b.SCENE_FRAME]
        return dict(center=b.position_xyz(box).tolist(), xyzw=b.pose_rotation(box).as_quat().tolist(),
                    tag=b.pose_matrix(tag).tolist(), arms={f: b.pose_matrix(p).tolist() for f,p in arms.items()})

    def set_position(self, origin, delta):
        def translated(matrix):
            m = np.asarray(matrix)
            return b.make_pose(m[:3, 3] + delta, b.Rotation.from_matrix(m[:3, :3]))
        box = b.make_pose(origin["center"] + delta, b.Rotation.from_quat(origin["xyzw"]))
        # 两臂分别保留各自的手眼标定偏差，场景箱体沿用右臂标定。
        self.grasp_boxes = {f: translated(m) for f, m in origin["arms"].items()}
        self.frame_poses = {self.tag_frame: translated(origin["tag"])}
        self.pregrasp = {}
        for _, _, frame, side in b.ARMS:
            arm_box = self.grasp_boxes[frame]
            rotation = b.pose_rotation(arm_box)
            grasp = b.shifted_pose(arm_box, rotation.apply(b.GRASP_OFFSETS[frame]))
            self.frame_poses[frame] = grasp
            self.pregrasp[frame] = b.shifted_pose(grasp, rotation.apply([0., side*b.PREGRASP_OUTSIDE_M, 0.]))
        self.box_collision = b.box_collision_object(COLLECTION_BOX_ID, box)
        self.apply_scene(self.box_collision)
        self.moves = self.box_transfer_moves(RELEASE_Z_M)
        self.cache = {}

    def check_services(self):
        if not all(c.service_is_ready() for c in self.planning_clients) or not self.plan_client.server_is_ready():
            raise RuntimeError("MoveIt 服务中断")

    def _solve_ik(self, *args, **kwargs):
        if self.calls % 100 == 0 and monotonic() >= self.next_report:
            LOG.info("仍在检查候选，最深到达%s，累计 IK 调用 %d", STAGES[self.deepest], self.calls)
            self.next_report = monotonic() + 15
        self.calls += 1
        result = super()._solve_ik(*args, **kwargs)
        if kwargs.get("return_code") and result == (None, None):
            raise RuntimeError("IK 服务未返回结果")
        return result

    def _solve_ik_candidates_from_seed(self, group, *args, **kwargs):
        kwargs["max_solutions"] = MAX_SOLUTIONS
        self.calls = 0
        solutions = super()._solve_ik_candidates_from_seed(group, *args, **kwargs)
        LOG.info("IK %s 尝试 %d 次，保留 %d 个解", group, self.calls, len(solutions))
        return solutions

    def generate(self):
        self.next_report = float("inf")
        # 耗尽生成器，即使纯臂已可行也继续求躯干联动候选。
        return list(self.pregrasp_candidates(self.initial, self.pregrasp))

    def plan_box_transfers(self, start, starts, moves):
        previous = self.stage
        try:
            if moves:
                self.stage = len(STAGES) - len(moves)
                self.deepest = max(self.deepest, self.stage)
            return super().plan_box_transfers(start, starts, moves)
        finally:
            self.stage = previous

    def timed_candidates(self, index, iterator):
        while True:
            t = monotonic()
            path = next(iterator, None)
            self.times[index] += monotonic() - t
            if path is None:
                return
            yield path

    def cartesian_candidates(self, *args, **kwargs):
        yield from self.timed_candidates(self.stage, super().cartesian_candidates(*args, **kwargs))

    def retreat_candidates(self, *args):
        yield from self.timed_candidates(3, super().retreat_candidates(*args))

    def verify(self, group, seed):
        self.stage = self.deepest = 1
        self.calls = 0
        self.times = np.zeros(7)
        self.next_report = monotonic() + 15
        target = dict(zip(JOINTS, seed, strict=True))
        names = b.ARM_JOINTS if group == "dual_arm" else JOINTS
        grasp = {frame: self.frame_poses[frame] for frame in self.grasp_boxes}

        def lines_at(state):
            return self.plan_box_lines(state, self.box_collision, self.pregrasp, grasp, self.moves, self.cache)

        lines = lines_at({**self.initial, **target})
        if not lines:
            return None, None, STAGES[self.deepest]
        t = monotonic()
        preparation = self.plan_joint_motion(self.initial, target, group, names)
        feasible = preparation is not None and self.validate_path(preparation, self.initial)
        self.times[0] += monotonic() - t
        if not feasible:
            return None, None, "OMPL"
        endpoint = b.trajectory_state(self.initial, preparation, -1)
        if max(abs(endpoint[n] - target[n]) for n in names) > 1e-4:
            self.deepest = 1
            lines = lines_at(endpoint)
            if not lines:
                return None, None, STAGES[self.deepest]
        if not self.check_pregrasp_endpoint(endpoint, self.pregrasp, group):
            return None, None, "FK"
        paths = [preparation] + [line[1] for line in lines]
        if len(paths) != 7:
            raise RuntimeError("规划结果缺少轨迹段")
        durations = [b.point_time_ns(tr.joint_trajectory.points[-1]) * 1e-9 for tr in paths]
        return [float(endpoint[n]) for n in JOINTS], durations, None


def collect_position(dataset, node, xyz, origin, delta):
    half_z = np.abs(b.Rotation.from_quat(origin["xyzw"]).as_matrix()[2]) @ np.array(b.BOX_SIZE_M) / 2
    if xyz[2] < half_z - 1e-9:
        LOG.info("箱底低于地面，记录空解")
        dataset.finish(xyz, [])
        return
    node.set_position(origin, delta)
    if dataset.resume is None:
        pending = []
        for group, _, target, label in node.generate():
            state = {**node.initial, **target}
            pending.append(dict(group=group, label=label, seed=[float(state[n]) for n in JOINTS]))
        node.check_services()
        dataset.resume = dict(xyz=xyz, solutions=[], total=len(pending), pending=pending)
        dataset.save()
    job = dataset.resume
    pending, solutions = job["pending"], job["solutions"]
    while pending:
        item = pending[0]
        seed = item["seed"]
        LOG.info("[%d/%d] %s，升降 %.4f m，腰部 %.2f°，左右臂 ° %s",
                 job["total"] - len(pending) + 1, job["total"], item["label"],
                 seed[0], np.degrees(seed[1]), np.degrees(seed[2:]).round(2))
        started = monotonic()
        q, durations, failed = node.verify(item["group"], seed)
        node.check_services()
        if failed:
            LOG.info("未通过，最深失败阶段 %s", failed)
        elif any(np.all(np.abs(np.asarray(old) - q) <= [0.001] + [0.01]*13) for old in solutions):
            LOG.info("七段通过，构型重复")
        else:
            solutions.append(q)
            LOG.info("七段通过，预计运动 %.3f s，各段 %s", sum(durations), np.round(durations, 3))
        LOG.info("规划耗时 %.3f s，已找到 %d 个不同构型，分段 %s", monotonic() - started,
                 len(solutions), dict(zip(STAGES, node.times.round(3).tolist())))
        pending.pop(0)
        if pending:
            dataset.save()
    dataset.finish(xyz, solutions)
    LOG.info("位置完成，保存 %d 组构型", len(solutions))


def previous_strategy(data, config, origin):
    # 只接受移除右臂主导之前的版本。标定、采样中心、其他规划参数仍须完全一致。
    if config["sha256"]["box.py"] != "c9d1a7126475bc553b34669d14b90200b518c70969d25f2f7ad03bcddd6c7a12":
        return False
    hashes = dict(config["sha256"])
    hashes["box.py"] = "277a3fc19e31f9b2e1e71ec1857fbc44abfe031214c3ce56c146db6248cc8c6d"
    return data["signature"] == signature(dict(config, sha256=hashes), origin)


def recheck_previous(path, data, node, origin):
    # 全部复验完成前不改原文件。旧数据只保存了预备位终点，无法判断用了哪条路径。
    backup = path.with_name(".before_left_lead.json")
    if not backup.exists():
        os.link(path, backup)
    elif backup.read_bytes() != path.read_bytes():
        raise ValueError(f"已有不同的迁移备份 {backup}，保留原文件")
    rows = list(data["samples"])
    if data["resume"]:
        rows.append(data["resume"])
    total = sum(len(row["solutions"]) for row in rows)
    LOG.info("已移除右臂主导，复验旧构型 %d 组，原文件备份 %s", total, backup)
    checked = kept = 0
    for row in rows:
        if not row["solutions"]:
            continue
        node.set_position(origin, np.asarray(row["xyz"]) - origin["center"])
        valid = []
        for seed in row["solutions"]:
            checked += 1
            LOG.info("复验旧构型 %d/%d，位置 %s", checked, total, row["xyz"])
            fixed = all(abs(seed[i] - node.initial[name]) < 1e-8 for i, name in enumerate(JOINTS[:2]))
            q, _, failed = node.verify("dual_arm" if fixed else "dual_arm_body", seed)
            node.check_services()
            if failed:
                LOG.info("新策略未通过，失败阶段 %s", failed)
            elif not any(np.all(np.abs(np.asarray(old) - q) <= [0.001] + [0.01]*13) for old in valid):
                valid.append(q)
                kept += 1
        row["solutions"] = valid
    LOG.info("复验完成，保留 %d/%d 组，继续原进度", kept, total)


def collect(path, node, config, args):
    origin = node.origin(config["initial"])
    dataset = Dataset(path, config, origin, node)
    center = np.array(origin["center"])
    LOG.info("基坐标系 %s，中心 %s，范围 %s 至 %s，松爪 %.3f m",
             b.SCENE_FRAME, center, center-RANGES, center+RANGES, RELEASE_Z_M)
    total = sum(round_count(i) for i in range(1, args.rounds+1))
    initial_count = len(dataset.samples)
    previous = initial_count
    started = monotonic()
    for r in range(1, args.rounds+1):
        for idx, (key, delta) in enumerate(offsets(r), 1):
            xyz = (center + delta).tolist()
            if previous:
                sample = dataset.samples[initial_count - previous]
                if not np.allclose(sample["xyz"], xyz, atol=1e-7, rtol=0):
                    raise ValueError("已保存位置与采样顺序不符，请检查 dataset.json")
                previous -= 1
                continue
            if dataset.resume and not np.allclose(dataset.resume["xyz"], xyz, atol=1e-7, rtol=0):
                raise ValueError("断点位置与采样顺序不符")
            LOG.info("第 %d 轮 %d/%d，网格 %s，XYZ(m) %s", r, idx, round_count(r), key, xyz)
            collect_position(dataset, node, xyz, origin, delta)
            done = len(dataset.samples)
            LOG.info("总进度 %d/%d，预计剩余 %.2f h", done, total,
                     (monotonic()-started) * (total-done) / (done-initial_count) / 3600)
            if args.limit and done-initial_count >= args.limit:
                return


@contextmanager
def connect_moveit():
    b.rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Collector()
    try:
        LOG.info("连接已有 MoveIt 仿真，ROS_DOMAIN_ID=%s，规划坐标系 %s",
                 os.getenv("ROS_DOMAIN_ID", "0"), b.SCENE_FRAME)
        deadline = monotonic() + 15
        while True:
            missing = [c.srv_name for c in node.planning_clients if not c.service_is_ready()]
            if not node.plan_client.server_is_ready():
                missing.append("move_action")
            if not missing:
                break
            if monotonic() >= deadline:
                raise RuntimeError(f"未发现 {', '.join(missing)}，请检查仿真是否已启动且 ROS 域一致")
            b.rclpy.spin_once(node, timeout_sec=.2)
        LOG.info("已连接 MoveIt，仅请求规划，不执行轨迹")
        yield node
    finally:
        try:
            if node.scene_used and node.scene_client.service_is_ready():
                node.apply_scene(b.CollisionObject(id=COLLECTION_BOX_ID, operation=b.CollisionObject.REMOVE))
        except Exception:
            LOG.exception("清理采集箱体 %s 失败", COLLECTION_BOX_ID)
        finally:
            node.destroy_node()
            b.rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--output", type=Path, default=ROOT / "arm_dataset")
    parser.add_argument("--rounds", type=int, default=4, help="采集到第几轮，默认 4")
    parser.add_argument("--limit", type=int, help="本次最多完成的位置数")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--preview", action="store_true")
    mode.add_argument("--status", action="store_true")
    args = parser.parse_args()
    if not 1 <= args.rounds <= 12 or (args.limit is not None and args.limit < 1):
        parser.error("轮次应为 1～12，位置数上限须为正数")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
    if not args.status:
        for r in range(1, args.rounds+1):
            half, radius = grid(r)
            LOG.info("第 %d 轮，间隔(m) %s，实际半范围(m) %s，新增 %d 点",
                     r, RANGES / half, RANGES * radius / half, round_count(r))
    if args.preview:
        return
    folder = args.output.resolve()
    path = folder / "dataset.json"
    if args.status:
        if not path.exists():
            parser.error(f"未找到 {path}")
        summary(json.loads(path.read_text()))
        return
    folder.mkdir(parents=True, exist_ok=True)
    # 对目录加锁，原子替换 JSON 时锁仍然有效，无需另建锁文件。
    lock = os.open(folder, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        LOG.info("数据文件 %s，自动续采，Ctrl+C 可中断", path)
        with connect_moveit() as node:
            collect(path, node, configuration(), args)
    except KeyboardInterrupt:
        LOG.info("采集中断，下次从未完成候选继续")
    finally:
        os.close(lock)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        LOG.exception("采集停止，已提交的记录保留")
        raise SystemExit(1)
