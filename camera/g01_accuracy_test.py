#!/usr/bin/env python3
"""规划并执行 G01 单臂末端到桌面标定板中心上方 3 mm 的运动，报告实际到位误差。

注意：
末端坐标系和模型不重合，因为DH参数不一样显示会有错位

先启动 MoveIt，再从项目根目录运行，例如
  python3 -m camera.g01_accuracy_test --left
  python3 -m camera.g01_accuracy_test --right
  python3 -m camera.g01_accuracy_test --left_body
  python3 -m camera.g01_accuracy_test --right_body
  python3 -m camera.g01_accuracy_test --left_body --aruco
  python3 -m camera.g01_accuracy_test --right --tag
带 _body 的模式允许腰部和升降关节参与规划。
脚本读取同目录的 g01_accuracy_calibration.json。
使用 --aruco 时，先单独运行 python3 aruco.py，在测试终端按回车后采集 /aruco_poses 并执行。
默认以桌面上的标签 33 为目标，可用 --marker-id 23 切换。
使用 --tag 时，先单独运行 python3 tag36h11.py，按回车后采集 /tag36h11_poses，默认 ID 0。
未指定 --aruco 或 --tag 时，打开指定分辨率的 RealSense 15 FPS 彩色流。
启动后立即识别棋盘，在终端打印每帧 PnP 原始位姿和重投影误差。
预览显示 Board ready 后，按一次回车开始运动求解、规划并执行。按 Esc 或 q 退出预览。
桌面碰撞体保留在规划场景中，下一次运行会更新同名物体。


右臂测试记录：
棋盘原始 PnP（相机光学坐标系）XYZ (m) [-0.023206, -0.105066, 0.357615]，旋转向量 (rad) [-0.080669, 0.009677, -0.035566]，板面倾角 4.65°，重投影 RMSE 0.787 px
棋盘原始 PnP（相机光学坐标系）XYZ (m) [-0.044871, -0.141634, 0.446441]，旋转向量 (rad) [-0.17414, 0.028497, -0.058269]，板面倾角 10.11°，
棋盘原始 PnP（相机光学坐标系）XYZ (m) [-0.016997, 0.025846, 0.707436]，旋转向量 (rad) [-0.511422, -0.023211, -0.117447]，板面倾角 29.32°，重投影 RMSE 0.367 px
棋盘原始 PnP（相机光学坐标系）XYZ (m) [0.011991, 0.104607, 0.776366]，旋转向量 (rad) [-0.597854, -0.007921, 0.0087]，板面倾角 34.26°，重投影 RMSE 0.340 px
棋盘原始 PnP（相机光学坐标系）XYZ (m) [-0.020302, 0.147942, 0.786391]，旋转向量 (rad) [-1.040219, -0.010693, -0.005727]，板面倾角 59.60°，重投影 RMSE 0.533 px


左臂测试记录：
棋盘原始 PnP（相机光学坐标系）XYZ (m) [-0.156104, -0.013937, 0.668682]，旋转向量 (rad) [-0.419386, -0.087505, -0.430666]，板面倾角 24.35°，重投影 RMSE 0.176 px
棋盘原始 PnP（相机光学坐标系）XYZ (m) [-0.077468, -0.091519, 0.59517]，旋转向量 (rad) [-0.409961, -0.00725, -0.078626]，板面倾角 23.49°，重投影 RMSE 0.258 px
棋盘原始 PnP（相机光学坐标系）XYZ (m) [-0.034755, 0.063502, 0.609249]，旋转向量 (rad) [-0.860723, -0.010153, -0.000161]，板面倾角 49.32°，重投影 RMSE 0.913 px
棋盘原始 PnP（相机光学坐标系）XYZ (m) [-0.027353, 0.142468, 0.69824]，旋转向量 (rad) [-1.048565, -0.007945, -0.00731]，板面倾角 60.08°，重投影 RMSE 0.567 px
棋盘原始 PnP（相机光学坐标系）XYZ (m) [0.002611, -0.051161, 0.939868]，旋转向量 (rad) [-0.773479, -0.000798, -0.013933]，板面倾角 44.32°，重投影 RMSE 0.216 px


tag测试：
0.5-0.8m,45度，精度大约是1mm-3mm
标签 0 AprilTag 原始位姿（相机光学坐标系）XYZ (m) [0.07259, 0.074195, 0.565334]，旋转向量 (rad) [-0.793515, -0.00428, -0.006181]，板面倾角 45.47°，重投影 RMSE 0.126 px
标签 0 AprilTag 原始位姿（相机光学坐标系）XYZ (m) [0.050197, 0.155714, 0.692731]，旋转向量 (rad) [-0.787024, -0.007543, -0.007633]，板面倾角 45.10°，重投影 RMSE 0.145 px
标签 0 AprilTag 原始位姿（相机光学坐标系）XYZ (m) [0.025543, 0.200535, 0.784854]，旋转向量 (rad) [-0.748491, 0.000722, -0.009127]，板面倾角 42.89°，重投影 RMSE 0.094 px
"""

import argparse
from collections import Counter, deque
import json
import math
import os
from pathlib import Path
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
    ARM_JOINTS, BODY_JOINTS, HEAD_JOINT, HEAD_LINK, JOINT_STATES_TOPIC, TORSO_JOINTS,
    MARKER_SAMPLE_COUNT, make_pose, pose_matrix, read_marker_pose, robot_state,
)


WORLD_FRAME = "world"
TABLE_ID = "g01_accuracy_test_table"
TABLE_SIZE = (2.0, 0.7, 0.01)
TARGET_HEIGHT_M = 0.003
JOINT_TOLERANCE = 0.0001  # 旋转关节 rad，升降关节 m
PLAN_TIME = 10.0
MOTION_SCALE = 0.10
PREVIEW_MAX_FRAME_AGE_SEC = 0.25

CALIBRATION_FILE = Path(__file__).with_name("g01_accuracy_calibration.json")


def load_camera_calibration(arm):
    try:
        calibration = json.loads(CALIBRATION_FILE.read_text(encoding="utf-8"))
        intrinsics = calibration["intrinsics"]
        width, height = intrinsics["width"], intrinsics["height"]
        k = np.asarray(intrinsics["camera_matrix"], dtype=float)
        distortion = np.asarray(intrinsics["distortion_coefficients"], dtype=float)
        extrinsics = calibration["extrinsics"][arm]
        translation = np.asarray(extrinsics["translation_m"], dtype=float)
        quaternion = np.asarray(extrinsics["quaternion_xyzw"], dtype=float)
        head_angle = float(extrinsics["head_joint_rad"])
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise RuntimeError(f"无法读取相机标定参数 {CALIBRATION_FILE}：{error}") from error

    if type(width) is not int or type(height) is not int or min(width, height) <= 0:
        raise RuntimeError(f"{CALIBRATION_FILE} 的图像宽高须为正整数。")
    if (k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
            or distortion.shape != (5,) or not np.isfinite(distortion).all()):
        raise RuntimeError(f"{CALIBRATION_FILE} 需要有效的 3×3 内参矩阵和 5 个畸变系数。")
    if (translation.shape != (3,) or not np.isfinite(translation).all()
            or quaternion.shape != (4,) or not np.isfinite(quaternion).all()
            or not np.any(quaternion) or not math.isfinite(head_angle)):
        raise RuntimeError(f"{CALIBRATION_FILE} 的 {arm} 臂外参无效。")
    return (width, height, k, distortion), (translation, quaternion, head_angle)


def upward_board_normal(board, up_in_arm_base):
    # 两个向量都用所选臂的基座坐标表示。
    normal = board[:3, 2]
    return -normal if np.dot(normal, up_in_arm_base) < 0 else normal


def read_board(intrinsics):
    from camera.g01_handeye_calibration import ChessboardCamera, MAX_REPROJECTION_PX, PATTERN, SQUARE_M

    width, height, k, distortion = intrinsics
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("标定板预览需要桌面图形会话。")
    try:
        camera = ChessboardCamera(None, argparse.Namespace(start_camera=True))
    except ImportError as error:
        raise RuntimeError("标定板识别需要安装带图形界面的 OpenCV。") from error
    cv = camera.cv
    window = "G01 Accuracy Test - Chessboard"
    window_open = False
    samples = deque(maxlen=MARKER_SAMPLE_COUNT)
    center = np.array([(PATTERN[0] - 1) / 2, (PATTERN[1] - 1) / 2, 0.0]) * SQUARE_M
    try:
        camera.open_usb(width=width, height=height, fps=15)
        if (camera.info.width, camera.info.height) != (width, height):
            raise RuntimeError(f"相机实际分辨率 {camera.info.width}×{camera.info.height} "
                               f"与标定内参的 {width}×{height} 不符。")
        camera.info.k = k.ravel().tolist()
        camera.info.d = distortion.tolist()
        camera.info.distortion_model = "plumb_bob"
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
                color = (0, 180, 255)
                detection = camera.detect(image, camera.info, Counter())
                status = f"Searching for {PATTERN[0]}x{PATTERN[1]} inner corners"
                if detection is None:
                    samples.clear()
                else:
                    pose, rmse, corners = detection
                    raw_xyz = pose[:3, 3].round(6).tolist()
                    raw_rvec, _ = cv.Rodrigues(pose[:3, :3])
                    # 棋盘 Z 轴是板面法线，取绝对值使倾角与法线正反无关。
                    tilt_deg = math.degrees(math.acos(min(1.0, abs(pose[2, 2]))))
                    print(f"棋盘原始 PnP（相机光学坐标系）XYZ (m) {raw_xyz}，"
                          f"旋转向量 (rad) {raw_rvec.ravel().round(6).tolist()}，"
                          f"板面倾角 {tilt_deg:.2f}°，"
                          f"重投影 RMSE {rmse:.3f} px", flush=True)
                    cv.drawChessboardCorners(pixels, PATTERN, corners, True)
                    if rmse <= MAX_REPROJECTION_PX:
                        board = pose.copy()
                        board[:3, 3] += pose[:3, :3] @ center
                        # 保留原抓取目标的朝向约定，X 沿列、Y 反行方向、Z 朝棋盘正面。
                        board[:3, 1:3] *= -1
                        samples.append(board)
                        rvec, _ = cv.Rodrigues(board[:3, :3])
                        cv.drawFrameAxes(pixels, k, distortion, rvec, board[:3, 3], 2 * SQUARE_M)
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
            if (key in (10, 13) and last_frame is not None
                    and frame_age <= PREVIEW_MAX_FRAME_AGE_SEC and len(samples) == MARKER_SAMPLE_COUNT):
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
        self.group = args.group
        self.arm, mode = self.group.split("_")
        prefix = self.arm[0]
        self.arm_base = f"{prefix}_base_link"
        self.acc = f"{prefix}_tag"
        self.group_joints = {name for name in ARM_JOINTS if name.startswith(prefix + "_")}
        if mode == "body":
            self.group_joints.update(TORSO_JOINTS)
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
        solution = {name: angle for name, angle in zip(state.name, state.position) if name in self.group_joints}
        if set(solution) != self.group_joints or not all(map(math.isfinite, solution.values())):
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
        if not trajectory.points or set(trajectory.joint_names) != self.group_joints:
            raise RuntimeError(f"MoveIt 未返回完整的 {self.group} 轨迹。")
        end = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
        if set(end) != self.group_joints or not all(map(math.isfinite, end.values())):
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
        intrinsics, (translation, quaternion, calibrated_angle) = load_camera_calibration(self.arm)
        if self.args.aruco or self.args.tag:
            script, topic = ("tag36h11.py", "/tag36h11_poses") if self.args.tag else ("aruco.py", "/aruco_poses")
            marker_id = self.args.marker_id
            try:
                input(f"请确认 {script} 已启动且标签 {marker_id} 位于桌面上。"
                      "按回车采集位姿并规划执行，Ctrl+C 取消。")
            except EOFError as error:
                raise RuntimeError("未收到终端回车确认，取消运动。") from error
            marker = read_marker_pose(self, marker_id, topic)
            if marker is None:
                raise RuntimeError(f"未能从 {topic} 获取标签 {marker_id} 的有效位姿。")
            camera_from_board = pose_matrix(marker)
        else:
            self.get_logger().info("已开始识别棋盘。预览显示 Board ready 后，按回车开始运动求解。")
            camera_from_board = read_board(intrinsics)
        for client in (self.fk, self.scene, self.ik, self.planner):
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError(f"MoveIt 服务 {client.srv_name} 不可用。")
        if not self.executor_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("MoveIt /execute_trajectory 不可用。")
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
    group = parser.add_mutually_exclusive_group(required=True)
    for side, label in (("left", "左臂"), ("right", "右臂")):
        group.add_argument(f"--{side}", dest="group", action="store_const", const=f"{side}_arm",
                           help=f"仅规划并执行{label}")
        group.add_argument(f"--{side}_body", dest="group", action="store_const", const=f"{side}_body",
                           help=f"联合规划并执行{label}、腰部和升降")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--aruco", action="store_true", help="订阅 aruco.py 的 /aruco_poses，不启动本地相机")
    source.add_argument("--tag", "--tag36h11", action="store_true", help="订阅 tag36h11.py 的 /tag36h11_poses")
    parser.add_argument("--marker-id", type=int, help="目标标签 ID（ArUco 默认 33，tag36h11 默认 0）")
    parser.add_argument("--joint-topic", default=JOINT_STATES_TOPIC, help="完整的 G01 关节状态话题")
    parser.add_argument("--table-center-offset", type=float, nargs=2, default=(0.0, 0.0), metavar=("X", "Y"),
                        help="沿标定板局部 X、Y 轴从标定板中心到桌面中心的偏移（米）")
    args, ros_args = parser.parse_known_args()
    if ros_args and ros_args[0] != "--ros-args":
        parser.error(f"未知参数 {' '.join(ros_args)}")
    if args.marker_id is not None and not (args.aruco or args.tag):
        parser.error("--marker-id 需要与 --aruco 或 --tag 一起使用。")
    if args.marker_id is None:
        args.marker_id = 0 if args.tag else 33
    if args.tag and not 0 <= args.marker_id <= 586:
        parser.error("tag36h11 编号须为 0~586")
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
