#!/usr/bin/env python3
"""只运行 box.py 菜单 2 的规划，按 1 cm 球壳采集，不执行运动。

python3 collect_arm.py                       # 持续扩张，Ctrl+C 停止，再运行续采
python3 collect_arm.py --radius-cm 3         # 只采半径 3 cm 内的网格点
python3 collect_arm.py --limit 1 --output /tmp/center.json


预备位 IK 采样与排序：
再由 Python 用固定随机种子在参与关节限位内均匀采样，有效解按相对本组初值的关节差平方和升序排列，

samples 每项为 [箱中心 xyz(m), 预备位轨迹终点, 腰部联动位串] 或 [xyz, false]。
终点顺序为升降(m)、腰部(rad)、左臂和右臂各 6 轴(rad)。位串从接近开始，每段一位，
1 表示规划包含腰部，0 表示纯臂。补抬或下降随箱高变化，按实际轨迹顺序记录。
"""
import argparse
import json
import math
import sys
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
SAMPLE_TIMEOUT_SEC = 100.0  # 每个箱位的全部候选、直线和预备位规划共用


class SampleTimeout(TimeoutError):
    """当前箱位的求解时间耗尽。"""


def offsets(radius_cm=None):
    """整厘米格点，逐层枚举 (r-1)² < x²+y²+z² <= r²，每层按距离排序。"""
    yield (0, 0, 0)
    r = 1
    while radius_cm is None or r <= radius_cm:
        shell = []
        for x in range(-r, r + 1):
            y_max = math.isqrt(r*r - x*x)
            for y in range(-y_max, y_max + 1):
                xy = x*x + y*y
                inner = (r-1)**2 - xy
                z_min = math.isqrt(inner) + 1 if inner >= 0 else 0
                for z in range(z_min, math.isqrt(r*r - xy) + 1):
                    shell.append((xy + z*z, x, y, z))
                    if z:
                        shell.append((xy + z*z, x, y, -z))
        for _, x, y, z in sorted(shell):
            yield x, y, z
        r += 1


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
            raise RuntimeError("无法计算采样中心")
        _, transforms, links, extrinsics = result
        _, center = self.marker_and_box(transforms[SIM_MARKER_ID])
        # 两臂分别保留手眼标定偏差，场景箱体采用右臂标定。
        arms = {}
        for frame, base in b.GRASP_BASE_FRAMES.items():
            transform = b.pose_matrix(links[base]) @ extrinsics[base] @ b.pose_matrix(marker)
            arms[frame] = self.marker_and_box(transform)[1]
        return center, arms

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
    current = node.read_joints()
    if current is None:
        raise RuntimeError("未收到完整的起始关节状态")
    center, arms = node.origin(current)
    print(f"[{b.SCENE_FRAME}] 标签 {SIM_MARKER_ID} 原始箱体最小 X = {b.box_min_x(center):.6f} m")
    metadata = dict(frame=b.SCENE_FRAME, origin=compact(b.position_xyz(center)),
                    xyzw=compact(b.pose_rotation(center).as_quat()), step_m=0.01,
                    joints=JOINTS, units="m,rad", start=compact(current[k] for k in sorted(current)),
                    min_x=b.BOX_MIN_X_LIMIT_M)
    header = encode(metadata)[:-1] + b',"samples":[\n'
    path = args.output
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
        with path.open("xb") as file:
            file.write(header + b"]}\n")
    # 每条记录单独占一行，只改写末尾的 ]}，大范围采集时不反复重写整个文件。
    with path.open("r+b") as file:
        if file.readline() != header:
            raise ValueError("已有文件的采样中心或起始状态不同，请用 --output 指定新文件")
        count = 0
        for line in file:
            if line == b"]}\n":
                break
            json.loads(line.rstrip(b",\n"))
            count += 1
        else:
            raise ValueError("已有 JSON 文件不完整，停止写入")
        points = offsets(args.radius_cm)
        for _ in range(count):
            if next(points, None) is None:
                return
        original = None
        touched = False
        try:
            for index, offset in enumerate(points, count + 1):
                if not rclpy.ok():
                    break
                delta = np.asarray(offset) / 100
                pose = b.shifted_pose(center, delta)
                xyz = compact(b.position_xyz(pose))
                if not touched and b.box_min_x(pose) >= b.BOX_MIN_X_LIMIT_M:
                    node.check_services()
                    original = node.original_box()
                    touched = True
                try:
                    result = node.plan_sample(current, pose, arms, delta)
                except SampleTimeout:
                    print(f"第 {index} 个箱位求解超过 {SAMPLE_TIMEOUT_SEC:g} s，记录为无解", file=sys.stderr)
                    result = [False]
                record = encode([xyz, *result])
                file.seek(-3 if index == 1 else -4, 2)
                file.write((b"" if index == 1 else b",\n") + record + b"\n]}\n")
                file.flush()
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
    parser.add_argument("--radius-cm", type=int, help="最大半径（整厘米），默认持续向外扩张")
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
