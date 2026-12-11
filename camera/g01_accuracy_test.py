#!/usr/bin/env python3
"""规划并执行 G01 单臂 acc 到桌面标定板中心上方 2 mm 的运动，报告实际到位误差。

先启动 MoveIt，再运行本脚本，例如
  python3 g01_accuracy_test.py --left
  python3 g01_accuracy_test.py --right
脚本通过 USB 打开 RealSense 1920×1080、15 FPS 的彩色流。在预览窗口按回车开始识别棋盘，
识别成功后再按回车开始解算、规划并执行。按 Esc 或 q 退出预览。
桌面碰撞体保留在规划场景中，下一次运行会更新同名物体。
"""

import argparse
from collections import Counter, deque
import math
import os
import sys
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (
    CollisionObject, Constraints, JointConstraint, MoveItErrorCodes, PlanningScene,
)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPositionFK, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

from box import (
    ARM_JOINTS, BODY_JOINTS, HEAD_JOINT, HEAD_LINK, JOINT_STATES_TOPIC,
    MARKER_SAMPLE_COUNT, make_pose, pose_matrix, robot_state,
)
from camera.g01_handeye_calibration import ChessboardCamera, MAX_REPROJECTION_PX, PATTERN, SQUARE_M


WORLD_FRAME = "world"
TABLE_ID = "g01_accuracy_test_table"
TABLE_SIZE = (2.0, 0.7, 0.01)
TARGET_HEIGHT_M = 0.002
JOINT_TOLERANCE = 0.0001  # rad
PLAN_TIME = 10.0
MOTION_SCALE = 0.10
PREVIEW_MAX_FRAME_AGE_SEC = 0.25

# 相机光学坐标系相对于各臂基座的外参，依次为 XYZ (m)、四元数 XYZW、标定头部角度 (rad)。
HAND_EYE_CALIBRATION = {
    "left": (
        (0.15914582694075466, -0.1334127518137527, -0.14865413350383327),
        (-0.25163152983625203, 0.6582885297456095, 0.2707091940805646, 0.6557852674754766),
        0.7499717473983765,
    ),
    "right": (
        (-0.16988089394839018,
        -0.14668221732100156,
        -0.20697035188594096),
        (-0.27728085493810417,
        -0.6515780691991948,
        -0.26831141008402853,
        0.6531235215808444),
        0.7849993705749512,
    ),

}
def upward_board_normal(board, up_in_arm_base):
    # 两个向量都用所选臂的基座坐标表示。
    normal = board[:3, 2]
    return -normal if np.dot(normal, up_in_arm_base) < 0 else normal


def read_board():
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("标定板预览需要桌面图形会话。")
    try:
        camera = ChessboardCamera(None, argparse.Namespace(start_camera=True))
    except ImportError as error:
        raise RuntimeError("标定板识别需要安装带图形界面的 OpenCV。") from error
    cv = camera.cv
    window = "G01 Accuracy Test - Chessboard"
    window_open = False
    detecting = False
    samples = deque(maxlen=MARKER_SAMPLE_COUNT)
    center = np.array([(PATTERN[0] - 1) / 2, (PATTERN[1] - 1) / 2, 0.0]) * SQUARE_M
    try:
        camera.open_usb(width=640, height=480, fps=15)
        cv.namedWindow(window, cv.WINDOW_NORMAL)
        window_open = True
        started_at = time.monotonic()
        last_frame = None
        while True:
            image = camera.poll_usb()
            if image is not None:
                if last_frame is not None and time.monotonic() - last_frame > PREVIEW_MAX_FRAME_AGE_SEC:
                    samples.clear()
                pixels = camera.pixels(image).copy()
                status = "Press Enter to start detection"
                color = (0, 180, 255)
                if detecting:
                    detection = camera.detect(image, camera.info, Counter())
                    status = f"Searching for {PATTERN[0]}x{PATTERN[1]} inner corners"
                    if detection is None:
                        samples.clear()
                    else:
                        pose, rmse, corners = detection
                        cv.drawChessboardCorners(pixels, PATTERN, corners, True)
                        if rmse <= MAX_REPROJECTION_PX:
                            board = pose.copy()
                            board[:3, 3] += pose[:3, :3] @ center
                            # 保留原抓取目标的朝向约定，X 沿列、Y 反行方向、Z 朝棋盘正面。
                            board[:3, 1:3] *= -1
                            samples.append(board)
                            K = np.asarray(camera.info.k).reshape(3, 3)
                            distortion = np.asarray(camera.info.d)
                            rvec, _ = cv.Rodrigues(board[:3, :3])
                            cv.drawFrameAxes(pixels, K, distortion, rvec, board[:3, 3], 2 * SQUARE_M)
                            status = f"Board detected: {len(samples)}/{MARKER_SAMPLE_COUNT}, RMS {rmse:.2f} px"
                            if len(samples) == MARKER_SAMPLE_COUNT:
                                status = "Board ready. Press Enter to plan and execute"
                                color = (0, 220, 0)
                        else:
                            samples.clear()
                            status = f"Reprojection RMS too high: {rmse:.2f} px"
                cv.putText(pixels, status, (12, 26), cv.FONT_HERSHEY_SIMPLEX, 0.60, color, 2)
                cv.putText(pixels, "Esc / Q: quit", (12, 50), cv.FONT_HERSHEY_SIMPLEX, 0.55, color, 1)
                cv.imshow(window, pixels)
                last_frame = time.monotonic()
            key = cv.waitKey(10) & 0xFF
            visible = 1
            if last_frame is not None:
                try:
                    visible = cv.getWindowProperty(window, cv.WND_PROP_VISIBLE)
                except cv.error:
                    pass  # 部分 HighGUI 后端不支持查询窗口状态。
            if key in (27, ord("q"), ord("Q")) or visible < 1:
                raise KeyboardInterrupt
            frame_age = time.monotonic() - (started_at if last_frame is None else last_frame)
            if frame_age > 5.0:
                raise RuntimeError("等待 RealSense 彩色图像超时。")
            if key in (10, 13) and last_frame is not None and frame_age <= PREVIEW_MAX_FRAME_AGE_SEC:
                if not detecting:
                    detecting = True
                elif len(samples) == MARKER_SAMPLE_COUNT:
                    poses = np.stack(samples)
                    board = np.eye(4)
                    board[:3, 3] = np.median(poses[:, :3, 3], axis=0)
                    board[:3, :3] = Rotation.from_matrix(poses[:, :3, :3]).mean().as_matrix()
                    return board
    except cv.error as error:
        raise RuntimeError(f"OpenCV 标定板识别或预览失败：{error}") from error
    finally:
        try:
            if window_open:
                cv.destroyWindow(window)
        except cv.error:
            pass  # 预览窗口可能已被关闭。
        finally:
            camera.close()


class AccuracyTest(Node):
    def __init__(self, args):
        super().__init__("g01_accuracy_test")
        self.args = args
        prefix = args.arm[0]
        self.arm_base = f"{prefix}_base_link"
        self.acc = f"{prefix}_acc"
        self.group = f"{args.arm}_arm"
        self.arm_joints = {name for name in ARM_JOINTS if name.startswith(prefix + "_")}
        self.fk = self.create_client(GetPositionFK, "/compute_fk")
        self.ik = self.create_client(GetPositionIK, "/compute_ik")
        self.scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.planner = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.executor_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")

    def call(self, client, request, timeout=5.0):
        future = client.call_async(request)
        try:
            return self.wait_result(future, timeout, client.srv_name)
        finally:
            if not future.done():
                future.cancel()

    def wait_result(self, future, timeout, operation):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"等待 {operation} 响应超时。")
        return future.result()

    def read_joints(self, after_ns=None):
        required = ARM_JOINTS + BODY_JOINTS
        joints = None

        def receive(msg):
            nonlocal joints
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if after_ns is not None and stamp <= after_ns:
                return
            positions = dict(zip(msg.name, msg.position))
            if all(name in positions and math.isfinite(positions[name]) for name in required):
                joints = {name: positions[name] for name in required}

        subscription = self.create_subscription(
            JointState, self.args.joint_topic, receive, qos_profile_sensor_data,
        )
        try:
            deadline = time.monotonic() + 5.0
            while joints is None and (remaining := deadline - time.monotonic()) > 0:
                rclpy.spin_once(self, timeout_sec=remaining)
        finally:
            self.destroy_subscription(subscription)
        if joints is None:
            detail = "轨迹已执行完成，但未收到更新的" if after_ns is not None else "未收到"
            raise RuntimeError(f"{self.args.joint_topic} {detail}完整 G01 关节反馈。")
        return joints

    def forward_poses(self, joints, *links):
        # G01 的机器人模型根坐标系为 world，包含底盘关节的位置变化。
        request = GetPositionFK.Request(fk_link_names=list(links), robot_state=robot_state(joints))
        response = self.call(self.fk, request)
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"MoveIt FK 失败，连杆 {', '.join(links)}，错误码 {response.error_code.val}。")
        poses = {name: pose_matrix(stamped.pose)
                 for name, stamped in zip(response.fk_link_names, response.pose_stamped)
                 if stamped.header.frame_id == WORLD_FRAME}
        if set(poses) != set(links) or any(not np.isfinite(pose).all() for pose in poses.values()):
            raise RuntimeError(f"MoveIt FK 未返回完整有效的 {WORLD_FRAME} 位姿。")
        return poses

    def board_in_arm_base(self, camera_from_board, joints, base_from_camera, calibrated_angle):
        calibrated_joints = {**joints, HEAD_JOINT: calibrated_angle}
        calibrated = self.forward_poses(calibrated_joints, self.arm_base, HEAD_LINK)
        base_from_head = np.linalg.solve(calibrated[self.arm_base], calibrated[HEAD_LINK])
        head_from_camera = np.linalg.solve(base_from_head, base_from_camera)
        current = self.forward_poses(joints, self.arm_base, HEAD_LINK)
        world_from_base = current[self.arm_base]
        base_from_head = np.linalg.solve(world_from_base, current[HEAD_LINK])
        return base_from_head @ head_from_camera @ camera_from_board, world_from_base

    def add_table(self, board, normal):
        rotation = board[:3, :3]
        surface = board[:3, 3]
        x, y = self.args.table_center_offset
        center = surface + rotation @ [x, y, 0.0] - normal * (TABLE_SIZE[2] / 2)
        table = CollisionObject(id=TABLE_ID, operation=CollisionObject.ADD)
        table.header.frame_id = self.arm_base
        table.pose = make_pose(center, Rotation.from_matrix(rotation))
        table.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(TABLE_SIZE))]
        table.primitive_poses = [Pose(orientation=Quaternion(w=1.0))]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [table]
        if not self.call(self.scene, ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError("MoveIt 未能添加桌面碰撞体。")

    def solve_ik(self, target, start):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = self.group
        ik.ik_link_name = self.acc
        ik.robot_state = robot_state(start)
        ik.pose_stamped = PoseStamped(pose=make_pose(target[:3, 3], Rotation.from_matrix(target[:3, :3])))
        ik.pose_stamped.header.frame_id = WORLD_FRAME
        ik.timeout.sec = 1
        ik.avoid_collisions = True
        response = self.call(self.ik, request)
        code = response.error_code.val
        if code == MoveItErrorCodes.NO_IK_SOLUTION:
            # 只用无碰撞约束的结果区分 IK 失败原因，规划仍要求无碰撞逆解。
            ik.avoid_collisions = False
            diagnostic = self.call(self.ik, request).error_code.val
            if diagnostic == MoveItErrorCodes.SUCCESS:
                detail = "已找到几何逆解，但在当前场景中未找到无碰撞逆解。"
            elif diagnostic == MoveItErrorCodes.NO_IK_SOLUTION:
                detail = "跳过碰撞检查后仍未在求解时限内找到几何逆解。"
            else:
                detail = f"几何逆解复查失败，MoveIt 错误码 {diagnostic}。"
            raise RuntimeError(f"{self.group} 的 {self.acc} 逆解失败（NO_IK_SOLUTION，{code}）。{detail}")
        if code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"{self.group} 的 {self.acc} 逆解请求失败，MoveIt 错误码 {code}。")
        state = response.solution.joint_state
        solution = {name: angle for name, angle in zip(state.name, state.position) if name in self.arm_joints}
        if set(solution) != self.arm_joints or not all(map(math.isfinite, solution.values())):
            raise RuntimeError(f"MoveIt 返回的 {self.group} 逆解关节状态无效。")
        return solution

    def plan(self, solution, start):
        request = GetMotionPlan.Request()
        plan = request.motion_plan_request
        plan.group_name = self.group
        plan.start_state = robot_state(start)
        plan.num_planning_attempts = 5
        plan.allowed_planning_time = PLAN_TIME
        plan.max_velocity_scaling_factor = MOTION_SCALE
        plan.max_acceleration_scaling_factor = MOTION_SCALE
        plan.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=angle, weight=1.0,
                            tolerance_above=JOINT_TOLERANCE, tolerance_below=JOINT_TOLERANCE)
            for name, angle in solution.items()
        ])]
        response = self.call(self.planner, request, PLAN_TIME + 10.0).motion_plan_response
        code = response.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"{self.group} 已求得 {self.acc} 的无碰撞逆解，但到该关节解的路径规划失败，"
                               f"MoveIt 错误码 {code}。")
        trajectory = response.trajectory.joint_trajectory
        if not trajectory.points or set(trajectory.joint_names) != self.arm_joints:
            raise RuntimeError(f"MoveIt 未返回完整的 {self.group} 轨迹。")
        end = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
        if set(end) != self.arm_joints or not all(map(math.isfinite, end.values())):
            raise RuntimeError("MoveIt 返回的轨迹终点关节状态无效。")
        return response.trajectory

    def execute(self, trajectory):
        last_time = trajectory.joint_trajectory.points[-1].time_from_start
        duration = last_time.sec + last_time.nanosec * 1e-9
        send = self.executor_client.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory))
        handle = None
        try:
            handle = self.wait_result(send, 5.0, "MoveIt 接收轨迹")
            if not handle.accepted:
                raise RuntimeError("MoveIt 拒绝执行轨迹。")
            result = self.wait_result(handle.get_result_async(), 2 * duration + 10.0, "MoveIt 执行轨迹")
        except (RuntimeError, KeyboardInterrupt):
            if handle is None:
                # 目标可能已到达服务器。接到受理回执后尝试取消。
                rclpy.spin_until_future_complete(self, send, timeout_sec=2.0)
                if send.done() and not send.cancelled() and send.exception() is None:
                    handle = send.result()
            if handle is not None and handle.accepted:
                rclpy.spin_until_future_complete(self, handle.cancel_goal_async(), timeout_sec=3.0)
            raise
        code = result.result.error_code.val
        if result.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"{self.group} 轨迹执行失败，动作状态 {result.status}，MoveIt 错误码 {code}。")

    def report_arrival(self, target, actual):
        print(f"{self.acc} 到位结果（{WORLD_FRAME}）")
        for label, transform in (("目标", target), ("实际（关节反馈 FK）", actual)):
            xyz = transform[:3, 3].round(6).tolist()
            quat = Rotation.from_matrix(transform[:3, :3]).as_quat().round(6).tolist()
            print(f"  {label} xyz (m) {xyz}，四元数 xyzw {quat}")
        delta_mm = (actual[:3, 3] - target[:3, 3]) * 1000
        angle_deg = math.degrees(Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3]).magnitude())
        print(f"  位置误差 Δxyz (mm) {delta_mm.round(4).tolist()}，距离 {np.linalg.norm(delta_mm):.4f} mm，"
              f"姿态误差 {angle_deg:.4f}°。")

    def run(self):
        self.get_logger().info("请在相机预览窗口按回车开始识别，识别成功后再按回车开始解算。")
        camera_from_board = read_board()
        for client in (self.fk, self.scene, self.ik, self.planner):
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f"MoveIt 服务 {client.srv_name} 不可用。")
        if not self.executor_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("MoveIt /execute_trajectory 不可用。")
        translation, quaternion, calibrated_angle = HAND_EYE_CALIBRATION[self.args.arm]
        base_from_camera = np.eye(4)
        base_from_camera[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
        base_from_camera[:3, 3] = translation
        joints = self.read_joints()
        self.forward_poses(joints, self.acc)
        board, world_from_base = self.board_in_arm_base(camera_from_board, joints, base_from_camera, calibrated_angle)
        normal = upward_board_normal(board, world_from_base[2, :3])
        self.add_table(board, normal)
        target = board.copy()
        target[:3, 3] += TARGET_HEIGHT_M * normal
        target = world_from_base @ target
        xyz = np.round(target[:3, 3], 6).tolist()
        quat = Rotation.from_matrix(target[:3, :3]).as_quat().round(6).tolist()
        dimensions = " × ".join(f"{size:g}" for size in TABLE_SIZE)
        print(f"已在 {self.arm_base} 坐标系添加桌面 {TABLE_ID}（{dimensions} m）。")
        print(f"{self.acc} 目标（{WORLD_FRAME}，标定板中心上方 {TARGET_HEIGHT_M * 1000:g} mm）"
              f"xyz (m) {xyz}，四元数 xyzw {quat}。")
        start = self.read_joints()
        solution = self.solve_ik(target, start)
        self.get_logger().info(f"{self.group} 已求得 {self.acc} 的无碰撞逆解，开始关节路径规划。")
        trajectory = self.plan(solution, start)
        self.get_logger().info(f"{self.group} 规划成功，开始执行轨迹。")
        self.execute(trajectory)
        actual_joints = self.read_joints(after_ns=self.get_clock().now().nanoseconds)
        self.report_arrival(target, self.forward_poses(actual_joints, self.acc)[self.acc])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    arm = parser.add_mutually_exclusive_group(required=True)
    arm.add_argument("--left", dest="arm", action="store_const", const="left", help="规划并执行左臂")
    arm.add_argument("--right", dest="arm", action="store_const", const="right", help="规划并执行右臂")
    parser.add_argument("--joint-topic", default=JOINT_STATES_TOPIC, help="完整的 G01 关节状态话题")
    parser.add_argument("--table-center-offset", type=float, nargs=2, default=(0.0, 0.0), metavar=("X", "Y"),
                        help="沿标定板局部 X、Y 轴从标定板中心到桌面中心的偏移（米）")
    args, ros_args = parser.parse_known_args()
    if ros_args and ros_args[0] != "--ros-args":
        parser.error(f"未知参数 {' '.join(ros_args)}")
    if not all(map(math.isfinite, args.table_center_offset)):
        parser.error("桌面中心偏移须为有限数值。")

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = AccuracyTest(args)
        node.run()
        return 0
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, ValueError, np.linalg.LinAlgError) as error:
        print(f"精度测试失败：{error}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
