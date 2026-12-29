#!/usr/bin/env python3
"""按 1 cm 网格从长方体中心向外采集全部箱位，只规划不执行。

python3 collect_arm.py                       # 追加到 pick2.json，Ctrl+C 停止，再运行续采
python3 collect_arm.py --limit 1 --output /tmp/center.json

moveit_base_link 下箱体几何中心 X 0.7～0.9、Y -0.1～0.1、Z 0.6～1.5 m，含边界。
从 (0.8, 0, 1.05) 按空间距离递增遍历 40131 个点 → 跳过 JSON 中已有的箱位（含无解）
续采沿用文件头的起始关节和标定姿态，从最后一条成功记录恢复预备位 IK 初值。
无解和超时不更新初值。尚无成功记录时才用原固定初值。
  ↓
纯双臂（躯干保持起始位置）：上次成功的双臂 12 轴 → 其余纯臂候选
  ↓ 所有纯臂候选均未通过完整路径检查
躯干联动：上次成功的全部 14 轴 → 其余联动候选
  ↓
只保存第一个通过的结果，耗尽候选或超过 100 s 记 false。

新增 samples 为 [箱中心 xyz(m), 预备位轨迹终点, 腰部联动位串, 耗时秒] 或 [xyz, false, 耗时秒]。
耗时为单个箱位的总求解时间，四舍五入到毫秒。旧记录没有耗时字段。
终点顺序为升降(m)、腰部(rad)、左臂和右臂各 6 轴(rad)。位串从接近开始，每段一位，
1 表示规划包含腰部，0 表示纯臂。补抬或下降随箱高变化，按实际轨迹顺序记录。

关闭日志
ros2 launch \
  --launch-prefix "bash -c 'exec \"\$@\" --ros-args --log-level error --disable-external-lib-logs' _" \
  --launch-prefix-filter '^move_group$' \
  g01_moveit_config demo.launch.py use_rviz:=false

  python3 collect_arm.py 

"""
import argparse
import json
import sys
from itertools import product
from pathlib import Path
from time import monotonic

import numpy as np
import rclpy
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

import box as b

SIM_MARKER_ID = 1
SIM_MARKER_XYZ_M = (0.06834, 0.030735, 0.72)
SIM_MARKER_ROTVEC_RAD = (0.656389, 0.670438, -1.472261)
OUTPUT = Path(__file__).resolve().parent / "arm_dataset" / "pick2.json"
JOINTS = b.TORSO_JOINTS + b.ARM_JOINTS
BOUNDS_CM = ((70, 90), (-10, 10), (60, 150))
GRID_CENTER_CM = tuple((lo + hi) // 2 for lo, hi in BOUNDS_CM)
SAMPLE_TIMEOUT_SEC = 100.0  # 每个箱位的全部候选、直线和预备位规划共用


class SampleTimeout(TimeoutError):
    """当前箱位的求解时间耗尽。"""


def grid_points(radius_cm=None):
    """按距长方体中心的平方距离排序，同距离按 XYZ 顺序，输出绝对坐标（m）。"""
    def distance_sq(point):
        return sum((v - c) ** 2 for v, c in zip(point, GRID_CENTER_CM))

    points = product(*(range(lo, hi + 1) for lo, hi in BOUNDS_CM))
    for point in sorted(points, key=distance_sq):
        if radius_cm is not None and distance_sq(point) > radius_cm ** 2:
            break
        yield tuple(v / 100 for v in point)


def compact(values):
    return [round(float(x), 9) for x in values]


def summarize(stages):
    if stages is None:
        return [False]
    _, preparation, start, _ = stages[0]
    endpoint = b.trajectory_state(start, preparation, -1)
    # 与菜单 2 的联动标记一致：看规划组是否包含腰部，而非角度是否恰好变化。
    flags = "".join("1" if "body_joint2" in path.joint_trajectory.joint_names else "0"
                    for _, path, _, _ in stages[1:])
    return [compact(endpoint[name] for name in JOINTS), flags]


class Collector(b.BoxNode):
    def __init__(self):
        # 只创建规划客户端，无执行、底盘、夹爪或头部控制接口。
        b.Node.__init__(self, "collect_arm")
        self.deadline = None
        self.fixed_seed = False
        self.last_success = None
        self.select_marker(SIM_MARKER_ID)
        self.scene_boxes = {}
        self.scene_client = self.create_client(b.ApplyPlanningScene, "apply_planning_scene")
        self.scene_reader = self.create_client(GetPlanningScene, "get_planning_scene")
        self.ik_client = self.create_client(b.GetPositionIK, "compute_ik")
        self.plan_client = b.ActionClient(self, b.MoveGroup, "move_action")
        self.cartesian_client = self.create_client(b.GetCartesianPath, "compute_cartesian_path")
        self.validity_client = self.create_client(b.GetStateValidity, "check_state_validity")
        self.fk_client = self.create_client(b.GetPositionFK, "compute_fk")

    def wait_result(self, future, label, timeout):
        # 各次 ROS 调用仍有自身的超时，且不能超出当前箱位剩余的时间。
        if self.deadline is not None:
            timeout = min(timeout, max(0.0, self.deadline - monotonic()))
        result = super().wait_result(future, label, timeout) if timeout > 0 else None
        if self.deadline is not None and monotonic() >= self.deadline:
            if not future.done():
                future.cancel()
            raise SampleTimeout
        if result is None:
            future.cancel()
            raise RuntimeError(f"{label} 无响应，停止采集，不记录为无解")
        return result

    def check_services(self):
        for client in (self.scene_client, self.scene_reader, self.ik_client, self.cartesian_client,
                       self.validity_client, self.fk_client):
            if not client.wait_for_service(timeout_sec=b.TIMEOUT_SEC):
                raise RuntimeError(f"{client.srv_name} 不可用")
        if not self.plan_client.wait_for_server(timeout_sec=b.TIMEOUT_SEC):
            raise RuntimeError("move_action 不可用")

    def original_box(self):
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        scene = self.call_service(self.scene_reader, req)
        if scene is None:
            raise RuntimeError("读取规划场景失败")
        return next((obj for obj in scene.scene.world.collision_objects if obj.id == b.BOX_ID), None)

    def apply_scene(self, *objects):
        scene = b.PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = list(objects)
        # 请求发出后即使用户中断，也要在退出前尝试清理新增的采集箱体。
        for obj in objects:
            if obj.operation == b.CollisionObject.ADD:
                self.scene_boxes[obj.id] = obj
        response = self.call_service(self.scene_client, b.ApplyPlanningScene.Request(scene=scene))
        if response is None or not response.success:
            raise RuntimeError("更新采集箱体失败")
        for obj in objects:
            if obj.operation == b.CollisionObject.REMOVE:
                self.scene_boxes.pop(obj.id, None)
        return True

    def origin(self, current):
        marker = b.make_pose(SIM_MARKER_XYZ_M, b.Rotation.from_rotvec(SIM_MARKER_ROTVEC_RAD))
        result = self.marker_transforms({SIM_MARKER_ID: marker}, current)
        if result is None:
            raise RuntimeError("无法计算标定箱位")
        _, transforms, links, extrinsics = result
        _, center = self.marker_and_box(transforms[SIM_MARKER_ID])
        # 两臂分别保留手眼标定偏差，场景箱体采用右臂标定。
        arms = {}
        for frame, base in b.GRASP_BASE_FRAMES.items():
            transform = b.pose_matrix(links[base]) @ extrinsics[base] @ b.pose_matrix(marker)
            arms[frame] = self.marker_and_box(transform)[1]
        return center, arms

    def pregrasp_candidates(self, current, pregrasp):
        """两种模式各优先尝试上次成功的预备位，规划起点 current 不变。"""
        (lg, ll, lf, _), (rg, rl, rf, _) = b.ARMS
        left, right = b.ARM_JOINTS[:6], b.ARM_JOINTS[6:]
        preferred = self.last_success or b.FIXED_ARM_SEED
        source = "上次成功构型" if self.last_success else "首次固定初值"

        def restore_box():
            # 直线验证会移除箱体，仅在新一批预备位 IK 前恢复。
            if not self.scene_boxes:
                self.apply_scene(*self.pick_obstacles)

        def sample(group, link, frame, names, state, attempts, limit, seed_offset):
            restore_box()
            return self._solve_ik_candidates_from_seed(
                group, link, pregrasp[frame], names, state, plan_frame=b.SCENE_FRAME,
                n_attempts=attempts, max_solutions=limit, perturb_joint_names=names,
                random_seed=b.UNLOAD_PLACE_IK_RANDOM_SEED + seed_offset, avoid_collisions=True,
            )

        # 纯臂只替换 12 个手臂初值，不改变升降和腰部。
        seed = {**current, **{k: preferred[k] for k in b.ARM_JOINTS}}
        lq = self._solve_ik(lg, ll, pregrasp[lf], seed, plan_frame=b.SCENE_FRAME)
        if lq is not None and all(k in lq for k in left):
            rq = self._solve_ik(rg, rl, pregrasp[rf], seed, plan_frame=b.SCENE_FRAME)
            if rq is not None and all(k in rq for k in right):
                target = {k: lq[k] for k in left}
                target.update({k: rq[k] for k in right})
                yield "dual_arm", b.ARM_JOINTS, target, f"dual_arm {source}"

        attempts, limit = b.UNLOAD_PLACE_ARM_IK_ATTEMPTS, b.UNLOAD_PLACE_ARM_IK_MAX_SOLUTIONS
        left_solutions = sample(lg, ll, lf, left, current, attempts, limit, 101)
        right_solutions = sample(rg, rl, rf, right, current, attempts, limit, 202)
        pairs = [{**lq, **rq} for lq in left_solutions for rq in right_solutions]
        pairs.sort(key=lambda q: b.joint_distance_squared(q, current, b.ARM_JOINTS))
        for i, target in enumerate(b.spread_sorted_candidates(pairs, b.UNLOAD_PLACE_MAX_PAIR_PLANS), 1):
            yield "dual_arm", b.ARM_JOINTS, target, f"dual_arm 纯臂构型 {i}"

        # 联动时一并沿用升降和腰部。无历史解时使用 FIXED_SEED 的前两轴。
        restore_box()
        for group, names, target, _ in self.fixed_pregrasp_candidates(current, pregrasp, preferred, body_only=True):
            yield group, names, target, f"{group} {source}"
        bodies = sample("left_body", ll, lf, b.TORSO_JOINTS + left, current,
                        b.UNLOAD_PLACE_BODY_IK_ATTEMPTS, b.UNLOAD_PLACE_BODY_IK_MAX_SOLUTIONS, 1003)
        count = 0
        for i, lq in enumerate(bodies, 1):
            followers = sample(rg, rl, rf, right, {**current, **lq},
                               b.UNLOAD_PLACE_RIGHT_IK_ATTEMPTS_PER_BODY,
                               b.UNLOAD_PLACE_RIGHT_IK_MAX_SOLUTIONS_PER_BODY, 2100 + i)
            for j, rq in enumerate(followers, 1):
                yield "dual_arm_body", JOINTS, {**lq, **rq}, f"dual_arm_body 左侧构型{i}，右候选解{j}"
                count += 1
                if count >= b.UNLOAD_PLACE_MAX_PAIR_PLANS:
                    return

    def plan_sample(self, current, pose, arms, delta):
        self.deadline = monotonic() + SAMPLE_TIMEOUT_SEC
        try:
            result = self._plan_sample(current, pose, arms, delta)
            if monotonic() >= self.deadline:
                raise SampleTimeout
            return result
        finally:
            # 清理场景和下一个采样点不继承已耗尽的时间。
            self.deadline = None

    def _plan_sample(self, current, pose, arms, delta):
        if b.box_min_x(pose) < b.BOX_MIN_X_LIMIT_M:
            return [False]
        self.grasp_boxes = {frame: b.shifted_pose(origin, delta) for frame, origin in arms.items()}
        self.frame_poses = {
            frame: b.shifted_pose(box, b.pose_rotation(box).apply(b.GRASP_OFFSETS[frame]))
            for frame, box in self.grasp_boxes.items()
        }
        prelift_z = min(p.position.z for p in self.frame_poses.values()) + b.LIFT_M
        moves = b.pick_transfer_moves(prelift_z, b.RELEASE_Z_M)
        collision = b.box_collision_object(b.BOX_ID, pose)
        self.pick_obstacles = (collision,)
        self.apply_scene(collision)
        return summarize(self.plan_box_pick(current, moves))


def encode(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode()


def collect(node, args):
    path = args.output
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        with path.open("rb") as file:
            header = file.readline()
        saved = json.loads(header + b"]}")
        names = sorted(b.ARM_JOINTS + b.BODY_JOINTS)
        current = dict(zip(names, saved["start"], strict=True))
    else:
        saved = None
        current = node.read_joints()
        if current is None:
            raise RuntimeError("未收到完整的起始关节状态")
    # 文件 origin 保留原标定箱位。两臂从该箱位平移到目标点，姿态和标定偏差不变。
    reference, arms = node.origin(current)
    origin = b.position_xyz(reference)
    rotation = b.pose_rotation(reference)
    print(f"[{b.SCENE_FRAME}] 标签 {SIM_MARKER_ID} 原始箱体最小 X = {b.box_min_x(reference):.6f} m")
    metadata = dict(frame=b.SCENE_FRAME, origin=compact(origin),
                    xyzw=compact(rotation.as_quat()), step_m=0.01,
                    joints=JOINTS, units="m,rad", start=compact(current[k] for k in sorted(current)),
                    min_x=b.BOX_MIN_X_LIMIT_M)
    if saved is None:
        header = encode(metadata)[:-1] + b',"samples":[\n'
        with path.open("xb") as file:
            file.write(header + b"]}\n")
    else:
        saved_rotation = b.Rotation.from_quat(saved["xyzw"])
        if (saved["frame"] != b.SCENE_FRAME or saved["joints"] != list(JOINTS)
                or saved["units"] != "m,rad" or saved["step_m"] != 0.01
                or saved["min_x"] != b.BOX_MIN_X_LIMIT_M
                or np.linalg.norm(origin - saved["origin"]) > 1e-4
                or (rotation.inv() * saved_rotation).magnitude() > 1e-4):
            raise ValueError("已有文件的标定或配置不同，请用 --output 指定新文件")
        rotation = saved_rotation
    # 每条记录单独占一行，只改写末尾的 ]}，大范围采集时不反复重写整个文件。
    with path.open("r+b") as file:
        if file.readline() != header:
            raise ValueError("采集文件头已变化，停止写入")
        count = 0
        completed = set()
        last_joints = None
        for line in file:
            if line == b"]}\n":
                break
            row = json.loads(line.rstrip(b",\n"))
            completed.add(tuple(compact(row[0])))
            if row[1] is not False:
                last_joints = row[1]
            count += 1
        else:
            # 旧采集文件可能在完整记录后的逗号处中断，只补全这一种可确认的结尾。
            if not count or not line.endswith((b"],\n", b"],")):
                raise ValueError("已有 JSON 文件不完整，停止写入")
            file.seek(-2 if line.endswith(b"\n") else -1, 2)
            file.write(b"\n]}\n")
            file.flush()
            print(f"已补全 JSON 文件尾，保留 {count} 条旧记录")
        node.last_success = dict(zip(JOINTS, last_joints, strict=True)) if last_joints is not None else None
        index = count
        original = None
        touched = False
        try:
            for xyz in grid_points(args.radius_cm):
                if not rclpy.ok():
                    break
                if xyz in completed:
                    continue
                delta = np.asarray(xyz) - origin
                pose = b.make_pose(xyz, rotation)
                index += 1
                if not touched and b.box_min_x(pose) >= b.BOX_MIN_X_LIMIT_M:
                    node.check_services()
                    original = node.original_box()
                    touched = True
                started = monotonic()
                try:
                    result = node.plan_sample(current, pose, arms, delta)
                except SampleTimeout:
                    print(f"第 {index} 个箱位求解超过 {SAMPLE_TIMEOUT_SEC:g} s，记录为无解", file=sys.stderr)
                    result = [False]
                elapsed_s = round(monotonic() - started, 3)
                record = encode([xyz, *result, elapsed_s])
                file.seek(-3 if index == 1 else -4, 2)
                file.write((b"" if index == 1 else b",\n") + record + b"\n]}\n")
                file.flush()
                if result[0] is not False:
                    node.last_success = dict(zip(JOINTS, result[0], strict=True))
                print(index, record.decode(), flush=True)
                if node.scene_boxes:
                    node.apply_scene(b.CollisionObject(id=b.BOX_ID, operation=b.CollisionObject.REMOVE))
                if args.limit and index - count >= args.limit:
                    break
        finally:
            if touched:
                if original is not None:
                    node.apply_scene(original)
                elif node.scene_boxes:
                    node.apply_scene(b.CollisionObject(id=b.BOX_ID, operation=b.CollisionObject.REMOVE))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--radius-cm", type=int, help="可选，限制到长方体中心的距离（cm），默认采完整长方体")
    parser.add_argument("--limit", type=int, help="本次最多新增的采样点数")
    parser.add_argument("--output", type=Path, default=OUTPUT, help="JSON 路径，已有文件自动续采")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if (args.radius_cm is not None and args.radius_cm < 0) or (args.limit is not None and args.limit < 1):
        parser.error("半径须非负，采样点数须为正")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Collector()
    try:
        collect(node, args)
    except KeyboardInterrupt:
        print("采集停止，已完成的点保存在", args.output)
    except (RuntimeError, ValueError, OSError) as exc:
        print(exc, file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
