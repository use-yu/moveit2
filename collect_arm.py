#!/usr/bin/env python3
"""G01 单箱离线数据采集。加载 ROS 2 和工作空间环境后运行 python3 collect_arm.py。
请先启动 MoveIt 仿真，在同一 ROS 域运行。采集只规划，沿用仿真场景中的其他障碍物。Ctrl+C 后原命令续采。
--preview 预览位置网格，--status 查看进度，--export 从已完成的位置导出训练集。
--rounds 1 只跑第一轮，--limit 1 只完成一个新位置。默认四轮，可增大轮数续采。

classification.npz 的 xyz、y、status、pose_id 对应每个已完成位置。
diffusion.npz 的 xyz、q、pose_id 对应每个不同的成功预备构型，按 pose_id 划分训练集。
q 按 joint_names 排列，升降单位米，旋转关节单位弧度。duration_s 是七段预计运动时长。
NO_SOLUTION 仅表示本次搜索预算内未找到解。INVALID_GEOMETRY 单列，便于训练时过滤。
"""
import argparse
from collections import Counter
from contextlib import closing, contextmanager
import fcntl
import hashlib
import itertools
import json
import logging
import os
from pathlib import Path
import sqlite3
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
FINAL = ("SUCCESS", "NO_SOLUTION", "INVALID_GEOMETRY")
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


def initialize(db, config):
    db.executescript("""
        PRAGMA foreign_keys=ON;
        PRAGMA journal_mode=WAL;
        CREATE TABLE IF NOT EXISTS metadata(key TEXT PRIMARY KEY, value TEXT NOT NULL);
        CREATE TABLE IF NOT EXISTS poses(
            id INTEGER PRIMARY KEY, grid_key TEXT UNIQUE, round_id INTEGER,
            x REAL, y REAL, z REAL, xyzw TEXT, status TEXT DEFAULT 'PENDING',
            generated INTEGER DEFAULT 0, ik_stats TEXT, elapsed_s REAL DEFAULT 0,
            reason TEXT, success_count INTEGER DEFAULT 0);
        CREATE TABLE IF NOT EXISTS candidates(
            pose_id INTEGER REFERENCES poses(id), seq INTEGER, group_name TEXT, label TEXT,
            seed_q TEXT, status TEXT DEFAULT 'PENDING', q TEXT, failed_stage TEXT,
            planning_s REAL, duration_s TEXT, stage_planning_s TEXT, duplicate_of INTEGER,
            PRIMARY KEY(pose_id,seq));
    """)
    raw = json.dumps(config, sort_keys=True, allow_nan=False)
    with db:
        db.execute("INSERT OR IGNORE INTO metadata VALUES ('config',?)", (raw,))
        if db.execute("SELECT value FROM metadata WHERE key='config'").fetchone()[0] != raw:
            raise ValueError("采集配置或规划文件发生变化，请用 --output 指定新目录，避免混入旧数据")


def summary(db):
    states = dict(db.execute("SELECT status,count(*) FROM poses GROUP BY status"))
    done = sum(states.get(s, 0) for s in FINAL)
    successes, elapsed = db.execute("SELECT coalesce(sum(success_count),0),coalesce(sum(elapsed_s),0) FROM poses").fetchone()
    stats = dict(poses=states, completed=done, unique_solutions=successes, elapsed_s=elapsed,
                 candidates=dict(db.execute("SELECT status,count(*) FROM candidates GROUP BY status")))
    LOG.info("累计完成 %d 个位置，成功构型 %d，位姿 %s，候选 %s，累计规划采集 %.1f s",
             done, successes, states, stats["candidates"], elapsed)
    for row in db.execute("""SELECT grid_key,status,reason,(SELECT min(seq) FROM candidates
                             WHERE pose_id=poses.id AND status='PENDING') AS remaining
                             FROM poses WHERE status IN ('ERROR','RUNNING')"""):
        LOG.info("断点 %s，%s，下个候选 %s，%s", row["grid_key"], row["status"],
                 row["remaining"] or "尚未生成或等待汇总", row["reason"] or "")
    return stats


def export(db, folder):
    folder.mkdir(exist_ok=True)
    with db:
        db.execute("BEGIN")
        rows = db.execute("SELECT * FROM poses WHERE status IN (?,?,?) ORDER BY id", FINAL).fetchall()
        valid = db.execute("""SELECT c.*,p.x,p.y,p.z FROM candidates c JOIN poses p ON p.id=c.pose_id
            WHERE p.status='SUCCESS' AND c.status='SUCCESS' AND c.duplicate_of IS NULL
            ORDER BY c.pose_id,c.seq""").fetchall()
        meta = {k: json.loads(v) for k, v in db.execute("SELECT key,value FROM metadata")}
    def xyz(data):
        return np.array([[row[k] for k in "xyz"] for row in data], dtype=float).reshape(-1, 3)
    def save(name, **data):
        target = folder / name
        tmp = target.with_suffix(".tmp.npz")
        np.savez_compressed(tmp, metadata=json.dumps(meta), **data)
        tmp.replace(target)
    save("classification.npz", xyz=xyz(rows), y=np.array([r["status"] == "SUCCESS" for r in rows], dtype=np.uint8),
         status=np.array([r["status"] for r in rows], dtype=str), pose_id=np.array([r["id"] for r in rows], dtype=int))
    save("diffusion.npz", xyz=xyz(valid), q=np.array([json.loads(r["q"]) for r in valid]).reshape(-1, 14),
         pose_id=np.array([r["pose_id"] for r in valid], dtype=int), joint_names=JOINTS, stages=STAGES,
         duration_s=np.array([json.loads(r["duration_s"]) for r in valid]).reshape(-1, 7))
    LOG.info("导出至 %s，分类样本 %d，扩散样本 %d", folder, len(rows), len(valid))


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
        stats = dict(group=group, attempts=self.calls, kept=len(solutions))
        self.stats.append(stats)
        LOG.info("IK %s 尝试 %d 次，保留 %d 个解", group, self.calls, len(solutions))
        return solutions

    def generate(self):
        self.stats = []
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


def collect_position(db, node, row, origin, delta):
    pid = row["id"]
    started = monotonic()
    with db:
        db.execute("UPDATE poses SET status='RUNNING',reason=NULL WHERE id=?", (pid,))
    try:
        half_z = np.abs(b.Rotation.from_quat(origin["xyzw"]).as_matrix()[2]) @ np.array(b.BOX_SIZE_M) / 2
        if row["z"] < half_z - 1e-9:
            with db:
                db.execute("UPDATE poses SET status='INVALID_GEOMETRY',reason='BELOW_GROUND' WHERE id=?", (pid,))
            LOG.info("箱底低于地面，单独标记 INVALID_GEOMETRY")
            return
        node.set_position(origin, delta)
        LOG.info("左右预备点 XYZ(m) %s", {f: b.position_xyz(p).round(5).tolist()
                                        for f,p in node.pregrasp.items()})
        if not row["generated"]:
            candidates = node.generate()
            node.check_services()
            with db:
                for seq, (group, _, target, label) in enumerate(candidates, 1):
                    state = {**node.initial, **target}
                    seed = [float(state[n]) for n in JOINTS]
                    db.execute("INSERT INTO candidates(pose_id,seq,group_name,label,seed_q) VALUES(?,?,?,?,?)",
                               (pid, seq, group, label, json.dumps(seed, allow_nan=False)))
                db.execute("UPDATE poses SET generated=1,ik_stats=? WHERE id=?", (json.dumps(node.stats), pid))
        items = db.execute("SELECT * FROM candidates WHERE pose_id=? ORDER BY seq", (pid,)).fetchall()
        saved = {c["seq"]: np.array(json.loads(c["q"])) for c in items
                 if c["status"] == "SUCCESS" and c["duplicate_of"] is None}
        failures = Counter(c["failed_stage"] for c in items if c["status"] == "FAILED")
        LOG.info("候选共 %d 组，待验证 %d 组", len(items), sum(c["status"] == "PENDING" for c in items))
        for item in items:
            if item["status"] != "PENDING":
                continue
            seq = item["seq"]
            seed = json.loads(item["seed_q"])
            LOG.info("[%d/%d] %s，升降 %.4f m，腰部 %.2f°，左右臂 ° %s",
                     seq, len(items), item["label"], seed[0], np.degrees(seed[1]), np.degrees(seed[2:]).round(2))
            t = monotonic()
            q, durations, failed = node.verify(item["group_name"], seed)
            elapsed = monotonic() - t
            node.check_services()
            duplicate = None
            if failed:
                failures[failed] += 1
                LOG.info("未通过，最深失败阶段 %s，耗时 %.3f s", failed, elapsed)
            else:
                duplicate = next((i for i, old in saved.items()
                                  if np.all(np.abs(old - q) <= [0.001] + [0.01]*13)), None)
                if duplicate is None:
                    saved[seq] = np.asarray(q)
                LOG.info("七段通过，%s，预计运动 %.3f s，各段 %s", f"重复于 {duplicate}" if duplicate else "新增",
                         sum(durations), np.round(durations, 3))
            LOG.info("规划耗时 %.3f s，已找到 %d 个不同构型，分段 %s", elapsed, len(saved),
                     dict(zip(STAGES, node.times.round(3).tolist())))
            with db:
                db.execute("""UPDATE candidates SET status=?, q=?, failed_stage=?, planning_s=?,
                           duration_s=?, stage_planning_s=?, duplicate_of=? WHERE pose_id=? AND seq=?""",
                           ("FAILED" if failed else "SUCCESS", json.dumps(q, allow_nan=False) if q else None,
                            failed, elapsed, json.dumps(durations) if durations else None,
                            json.dumps(node.times.tolist()), duplicate, pid, seq))
                db.execute("UPDATE poses SET success_count=? WHERE id=?", (len(saved), pid))
        status = "SUCCESS" if saved else "NO_SOLUTION"
        reason = None if saved else (json.dumps(failures, ensure_ascii=False) if items else "NO_IK_PAIR")
        with db:
            db.execute("UPDATE poses SET status=?,reason=? WHERE id=?", (status, reason, pid))
        LOG.info("位置 %s，%s，去重成功 %d，失败统计 %s", row["grid_key"], status, len(saved), dict(failures))
    except Exception as error:
        with db:
            db.execute("UPDATE poses SET status='ERROR',reason=? WHERE id=?", (str(error), pid))
        raise
    finally:
        with db:
            db.execute("UPDATE poses SET elapsed_s=elapsed_s+? WHERE id=?", (monotonic()-started, pid))


def collect(db, node, config, args):
    origin = node.origin(config["initial"])
    raw = json.dumps(origin)
    with db:
        db.execute("INSERT OR IGNORE INTO metadata VALUES ('origin',?)", (raw,))
    previous = json.loads(db.execute("SELECT value FROM metadata WHERE key='origin'").fetchone()[0])
    if not np.allclose(previous["center"], origin["center"], atol=1e-7, rtol=0):
        raise RuntimeError("采样中心已变化，请换用新的输出目录")
    origin = previous
    center = np.array(origin["center"])
    LOG.info("基坐标系 %s，中心 %s，固定四元数 %s，范围 %s 至 %s，松爪 %.3f m",
             b.SCENE_FRAME, center, origin["xyzw"], center-RANGES, center+RANGES, RELEASE_Z_M)
    LOG.info("分段顺序 %s，初始关节 %s", STAGES, config["initial"])
    (args.output / "config.json").write_text(json.dumps(dict(config, origin=origin), indent=2, ensure_ascii=False))
    done = 0
    total = sum(round_count(i) for i in range(1, args.rounds+1))
    summary(db)
    for r in range(1, args.rounds+1):
        for idx, (key, delta) in enumerate(offsets(r), 1):
            row = db.execute("SELECT * FROM poses WHERE grid_key=?", (key,)).fetchone()
            if row and row["status"] in FINAL:
                continue
            xyz = center + delta
            if not row:
                with db:
                    db.execute("INSERT INTO poses(grid_key,round_id,x,y,z,xyzw) VALUES (?,?,?,?,?,?)",
                               (key, r, *xyz.tolist(), json.dumps(origin["xyzw"])))
                row = db.execute("SELECT * FROM poses WHERE grid_key=?", (key,)).fetchone()
            LOG.info("第 %d 轮 %d/%d，网格 %s，XYZ(m) %s，状态 %s", r, idx, round_count(r), key, xyz, row["status"])
            collect_position(db, node, row, origin, delta)
            done += 1
            stats = summary(db)
            remaining = max(0, total - stats["completed"])
            LOG.info("总进度 %d/%d，预计剩余 %.2f h", stats["completed"], total,
                     stats["elapsed_s"] * remaining / max(1, stats["completed"]) / 3600)
            (args.output / "statistics.json").write_text(json.dumps(stats, indent=2))
            if args.limit and done >= args.limit:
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
    mode.add_argument("--export", action="store_true")
    args = parser.parse_args()
    if not 1 <= args.rounds <= 12 or (args.limit is not None and args.limit < 1):
        parser.error("轮次应为 1～12，位置数上限须为正数")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
    if not (args.status or args.export):
        for r in range(1, args.rounds+1):
            half, radius = grid(r)
            LOG.info("第 %d 轮，间隔(m) %s，实际半范围(m) %s，新增 %d 点",
                     r, RANGES / half, RANGES * radius / half, round_count(r))
    if args.preview:
        return
    folder = args.output.resolve()
    db_path = folder / "dataset.sqlite3"
    if args.status or args.export:
        if not db_path.exists():
            parser.error(f"未找到 {db_path}")
        with closing(sqlite3.connect(db_path.as_uri()+"?mode=ro", uri=True)) as db:
            db.row_factory = sqlite3.Row
            summary(db)
            if args.export:
                export(db, folder / "export")
        return
    folder.mkdir(parents=True, exist_ok=True)
    handler = logging.FileHandler(folder / "collection.log", encoding="utf-8")
    handler.setFormatter(logging.Formatter("%(asctime)s %(message)s"))
    LOG.addHandler(handler)
    with (folder / ".lock").open("a") as lock, closing(sqlite3.connect(db_path)) as db:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        db.row_factory = sqlite3.Row
        config = configuration()
        initialize(db, config)
        LOG.info("数据库 %s，自动续采，Ctrl+C 可中断", db_path)
        try:
            with connect_moveit() as node:
                collect(db, node, config, args)
        except KeyboardInterrupt:
            LOG.info("采集中断，下次从未完成候选继续")
            summary(db)
        export(db, folder / "export")


if __name__ == "__main__":
    try:
        main()
    except Exception:
        LOG.exception("采集停止，已提交的记录保留")
        raise SystemExit(1)
