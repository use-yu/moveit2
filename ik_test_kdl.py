#!/usr/bin/env python3
"""通过 MoveIt /compute_ik 重复求解 G01 逆解。
需要启动配置了 KDL 的 move_group。

kdl无解自己内部会自己重试

"""

import argparse
import math
import os
import signal
import subprocess
from contextlib import contextmanager
import sys
import time

import rclpy
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from rclpy.duration import Duration
from rclpy.utilities import remove_ros_args
from scipy.spatial.transform import Rotation


# 用户输入参数。目标位姿相对于 BASE_LINK，位置单位为米。
BASE_LINK = "moveit_base_link"
EE_LINK = "l_box"  # 右臂用 r_box
TARGET_XYZ = [0.276, 0.346, 0.688]
TARGET_RPY = [-112.843, -90.000, -67.157]
TARGET_RPY_DEG = True

# moveit_base_link 用 8 轴（升降 m、腰部、手臂 1～6），其他基座只填手臂 6 轴。
SEED_JOINTS = [0, 10, 89, -48, -50, -79, -12, -138]
SEED_JOINTS_DEG = True
LIFT_JOINT = "body_joint1"
LIFT_POSITION = 0.0  # m，6 轴模式使用
WAIST_JOINT = "body_joint2"
WAIST_ANGLE = 30.0
WAIST_ANGLE_DEG = True

IK_TIMEOUT_SEC = 0.05
AVOID_COLLISIONS = True  # 与纯数值 IK 一致，设为 True 开启 MoveIt 碰撞检查


def call(node, client, request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    if not future.done():
        future.cancel()
        raise TimeoutError(f"{client.srv_name} 服务响应超时")
    return future.result()


def make_request(node):
    side = EE_LINK.split("_")[0]
    if side not in ("l", "r"):
        raise ValueError("EE_LINK 应以 l_ 或 r_ 开头")
    body = BASE_LINK == "moveit_base_link"
    arm = "left" if side == "l" else "right"
    names = [f"{side}_arm_joint{i}" for i in range(1, 7)]
    if body:
        names = [LIFT_JOINT, WAIST_JOINT] + names
    if len(SEED_JOINTS) != len(names):
        raise ValueError(f"SEED_JOINTS 需要 {len(names)} 个值，顺序为 {', '.join(names)}")

    request = GetPositionIK.Request()
    ik = request.ik_request
    ik.group_name = arm + ("_body" if body else "_arm")
    ik.ik_link_name = EE_LINK
    ik.avoid_collisions = AVOID_COLLISIONS
    ik.timeout = Duration(seconds=IK_TIMEOUT_SEC).to_msg()
    ik.robot_state.is_diff = True
    joints = ik.robot_state.joint_state
    joints.name = list(names)
    joints.position = [
        math.radians(v) if SEED_JOINTS_DEG and name != LIFT_JOINT else float(v)
        for name, v in zip(names, SEED_JOINTS)
    ]
    xyz = TARGET_XYZ
    rotation = Rotation.from_euler("xyz", TARGET_RPY, degrees=TARGET_RPY_DEG)
    if not body:
        joints.name.extend([LIFT_JOINT, WAIST_JOINT])
        joints.position.extend([float(LIFT_POSITION), math.radians(WAIST_ANGLE)
                                if WAIST_ANGLE_DEG else float(WAIST_ANGLE)])
        # 按指定躯干位置转换目标，避免使用实时 TF 中不同的腰部角度。
        fk = node.create_client(GetPositionFK, "compute_fk")
        if not fk.wait_for_service(timeout_sec=15.0):
            raise RuntimeError("无法连接 /compute_fk")
        query = GetPositionFK.Request()
        query.header.frame_id = "moveit_base_link"
        query.fk_link_names = [BASE_LINK]
        query.robot_state = ik.robot_state
        result = call(node, fk, query)
        if result.error_code.val != MoveItErrorCodes.SUCCESS or not result.pose_stamped:
            raise RuntimeError(f"无法计算基座 {BASE_LINK} 的位姿，错误码 {result.error_code.val}")
        base = result.pose_stamped[0].pose
        p, q = base.position, base.orientation
        base_rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
        xyz = base_rotation.apply(xyz) + [p.x, p.y, p.z]
        rotation = base_rotation * rotation

    ik.pose_stamped.header.frame_id = "moveit_base_link"
    pose = ik.pose_stamped.pose
    pose.position.x, pose.position.y, pose.position.z = map(float, xyz)
    q = pose.orientation
    q.x, q.y, q.z, q.w = map(float, rotation.as_quat())
    return request, names


@contextmanager
def isolated_move_group():
    """在本机独立 ROS 域运行测试，底盘固定在零位，不连接现场控制器。"""
    domain = str(100 + os.getpid() % 30)
    if domain == os.environ.get("ROS_DOMAIN_ID", "0"):
        domain = "99"
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_LOCALHOST_ONLY="1")
    processes = []
    try:
        for command in (
            ["ros2", "run", "tf2_ros", "static_transform_publisher",
             "--frame-id", "world", "--child-frame-id", "moveit_base_link"],
            ["ros2", "launch", "g01_moveit_config", "move_group.launch.py",
             "allow_trajectory_execution:=false"],
        ):
            processes.append(subprocess.Popen(
                command, start_new_session=True, stdout=subprocess.DEVNULL,
                stderr=subprocess.STDOUT))
        yield
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nums", nargs="?", type=int, const=100, default=1,
                        help="求解次数，单独使用 --nums 时为 100，省略时为 1")
    parser.add_argument("--isolated", action="store_true",
                        help="临时启动本机独立 MoveIt，底盘零位，无现场碰撞场景")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.nums < 1:
        parser.error("--nums 必须为正整数")

    if args.isolated:
        if AVOID_COLLISIONS:
            parser.error("独立模式无法使用现场碰撞场景，请关闭 AVOID_COLLISIONS 或去掉 --isolated")
        with isolated_move_group():
            return run(args)
    return run(args)


def run(args):
    rclpy.init()
    node = rclpy.create_node("ik_test_kdl")
    try:
        request, names = make_request(node)
        client = node.create_client(GetPositionIK, "compute_ik")
        if not client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError("无法连接 /compute_ik，请先启动 move_group")
        all_ok = True
        for _ in range(args.nums):
            start = time.perf_counter()
            try:
                response = call(node, client, request)
            except TimeoutError:
                elapsed_ms = (time.perf_counter() - start) * 1000
                print(f"success: False service_timeout time: {elapsed_ms:.3f} ms")
                print("/compute_ik 无响应，停止批量测试。请检查 move_group 日志输出或使用 --isolated。", file=sys.stderr)
                return 2
            elapsed_ms = (time.perf_counter() - start) * 1000
            code = response.error_code.val
            if code == MoveItErrorCodes.SUCCESS:
                js = response.solution.joint_state
                values = dict(zip(js.name, js.position))
                output = ",".join(f"{values[name]:.9f}" for name in names)
            else:
                all_ok = False
                output = f"error_code: {code}"
            print(f"success: {code == MoveItErrorCodes.SUCCESS} {output} time: {elapsed_ms:.3f} ms")
        return 0 if all_ok else 2
    except (ValueError, RuntimeError, TimeoutError) as exc:
        print(exc, file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
