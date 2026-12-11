#!/usr/bin/env python3

"""G01 固定头部相机的眼在手外标定，支持 left/right 两条六轴臂。
让棋盘在初始姿态就斜对相机约 15°–25°。 
python3 g01_handeye_calibration.py --arm right --mode real --preview --start-camera
ros2 topic echo /driver_report/camera_motor_info pkg_msg_define/msg/MotorRuntimeInfo
功能position: 0.749996542930603标定位置
  1. 从当前末端位姿出发，先规划 12 个纯平移点，再规划 12 个姿态点（6 个单轴，6 个双轴组合）。
     平移方向由模型 camera_link 定义，横向和光轴幅度见文件开头的参数区。
     平移结束和验收结束时回到初始关节位置，检查棋盘及机器人重复性。
  2. MoveIt 先做带碰撞检查的 IK，再从上一段的实际规划终点规划下一段。
     跳过无解、规划失败或关节轨迹绕行过大的点。全部规划完毕后逐段执行，每段末尾停车。
     近远端验收点可换同一深度的横向位置或略调姿态，光轴采样范围由参数指定。
  3. 实机用 D435i 彩色图像及其 CameraInfo。12×9 格、边长 0.02 m 的
     棋盘有 11×8 个内角点。每次停车并等待后，检查连续配对的图像中棋盘是否稳定，
     再通过 MoveIt FK 和 solvePnP 得到一对位姿。运动中监视关节、相机和棋盘位姿一致性。
     训练样本及未参与求解的验收位姿，棋盘内角点最大三维偏差都通过参数区的门限才写入 JSON。
     日志显示逐点 FK/视觉对比，JSON 记录训练和独立验收的最大误差及点号。
     这是手眼标定的一致性门限。整机抓取的 4 mm 要求须独立实测。相机、头部和躯干须固定，
     棋盘必须刚性安装。实机前在 MoveIt 规划场景中配置板、支架和障碍物。
  4. --mode sim 只规划并执行轨迹，跳过相机、采样与求解。

公式（列向量，^aT_b 将 b 系坐标变换到 a 系，平移单位 m）
  b=选中机械臂基座，e=第六轴 L6/R6，c=D435i 彩色光学坐标系，t=棋盘。
  F_i = ^bT_e(q_i)；C_i = ^cT_t(i)，由像素 u ~ project(K, D, C_i P_t) 求得。
  X = ^bT_c 是所求外参；Y = ^eT_t 是固定的棋盘安装变换。
  F_i Y = X C_i  =>  F_i^-1 X C_i = Y。
  两帧相消： (F_j F_i^-1) X = X (C_j C_i^-1)。
  沿用 realsense-hand-eye-calibration/handeye_solver.py 的四种 OpenCV 方法，
  但 gripper2base 输入 F_i^-1，target2cam 输入 C_i，使其输出 X。
  用 Y_i = F_i^-1 X C_i 的平移及旋转离散程度选解，并输出残差。

用法（先 source ROS 2 Humble 和工作区）
  ros2 launch g01_moveit_config demo.launch.py use_real_hardware:=false
  python3 g01_handeye_calibration.py --arm left --mode sim

  实机先启动 G01 驱动，然后启动：
  ros2 launch g01_moveit_config demo.launch.py use_real_hardware:=true
  将棋盘摆到相机视野内，通过 pyrealsense2 直接打开 USB 相机：
  python3 g01_handeye_calibration.py --arm right --mode real --start-camera
  实机默认持续显示棋盘识别画面，按 Esc 可中止。加 --preview 会在启动时等待回车，
  无显示环境使用 --no-preview。
  使用已有 RealSense ROS 驱动时，去掉 --start-camera。脚本默认订阅
  /camera/camera/color/{image_raw,camera_info}，可用 --image-topic、--info-topic 覆盖。
python3 g01_handeye_calibration.py --arm right --mode real --start-camera --preview
  """

import argparse
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
from stat import S_IMODE
from tempfile import NamedTemporaryFile
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

import rclpy
from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListHardwareComponents
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image, JointState


# ==================== 实机标定常调参数 ====================
# 采样范围与运动。带命令行选项的参数可临时覆盖本次运行。
TRANSLATION_M = 0.035  # --translation-m，彩色相机 X/Y 单侧位移，米。棋盘横向出画时减小。
DEPTH_TRANSLATION_M = 0.06  # --depth-translation-m，光轴 Z 单侧位移，米。远端无解或近端出画时减小。
ROTATION_DEG = 20.0  # --rotation-deg，每个旋转轴的单侧转角，度。旋转覆盖不足时可增大，确认棋盘保持入镜。
COMBINED_ROTATION_SCALE = 0.7  # 双轴姿态中每轴使用的转角比例。组合姿态使棋盘出画时可减小。
SPEED_SCALE = 0.03  # --speed，关节速度和加速度上限的比例，范围 (0, 1]。运动抖动时先降速。
MAX_JOINT_TRAVEL_DEG = 90.0  # --max-joint-travel-deg，单段轨迹里任一关节累计转角上限，度。
MAX_DETOUR_DEG = 30.0  # --max-detour-deg，单段关节空间轨迹超过直达距离的角度上限，度。减小可限制绕行。

# 棋盘与采样质量。12×9 格对应 11×8 个内角点，格长用标定板实测值。
PATTERN = (11, 8)
SQUARE_M = 0.02  # 单格边长，米。
SETTLE_SEC = 0.6  # --settle，停车后等待时间，秒。棋盘仍晃动时增大。
CAPTURE_TIMEOUT_SEC = 5.0  # --capture-timeout，单点总时限，秒，包含停车等待。稳定采样间歇超时时可延长。
MAX_SAMPLE_SKEW_SEC = 0.12  # --max-skew，采样图像距前后反馈各自的最大时间差，秒。同步良好时可收紧。
MAX_REPROJECTION_PX = 1.0  # --max-reprojection，单帧棋盘重投影 RMSE 上限，像素。减小会提高图像筛选要求。
MIN_SAMPLES = 10  # --min-samples，参与求解的有效位姿下限，含初始点。增加数量仍须保证位置和旋转覆盖。
STABLE_FRAME_COUNT = 4  # 至少连续稳定帧数。增加可过滤瞬时识别波动。
STABLE_DURATION_NS = 100_000_000  # 稳定帧至少覆盖 100 ms。增大会延长单点采样。
MAX_STABLE_FRAME_GAP_NS = 250_000_000  # 相邻稳定帧最大间隔 250 ms。超出时重新累计。
MAX_CORNER_SHIFT_RMSE_PX = 0.5  # 稳定窗口内角点位移 RMSE 上限，像素。减小可要求棋盘停得更稳。

# 点位筛选和最终标定验收。
MAX_CALIBRATION_ERROR_MM = 4  # 训练和独立验收中棋盘角点最大三维偏差，mm。要求 1 mm 标定时设为 1.0。
REPEAT_ERROR_MULTIPLIER = 2  # 两点位移长度差及回起点偏差的容差倍数，乘以上面的标定门限。
MAX_POSITION_FK_ROTATION_DEG = 0.5  # 纯平移采样点之间允许的 FK 转角，度。
MAX_POSITION_ROTATION_DIFF_DEG = 2.0  # 纯平移采样中 FK 与视觉测得的相对转角差上限，度。
MAX_ORIENTATION_ROTATION_DIFF_DEG = 1.0  # 姿态采样中 FK 与视觉测得的相对转角差上限，度。

# 运动时的监控门限独立于停车后的精度验收，包含运动中时序误差的余量。
MOTION_MAX_ERROR_M = 0.008  # 运动中棋盘点位差或近似纯平移时的位移长度差上限，米。
MOTION_MAX_ROTATION_DIFF_DEG = 2.0  # 运动中 FK 与视觉测得的相对转角差上限，度。
MOTION_TRANSLATION_ONLY_DEG = 0.2  # FK 相对转角小于等于此值时，才比较运动中的位移长度。
MOTION_BAD_FRAME_LIMIT = 3  # 连续异常达到此帧数时请求取消运动。
MOTION_DATA_TIMEOUT = 1.5  # 运动中关节反馈或有效视觉/FK 配对中断超时，秒。
MOTION_MAX_SKEW_NS = 60_000_000  # 运动图像距前后反馈各自的最大时间差，60 ms。

CAMERA_LINK = "camera_link"
MAX_CALIBRATION_ERROR_M = MAX_CALIBRATION_ERROR_MM * 0.001
MAX_REPEAT_ERROR_M = REPEAT_ERROR_MULTIPLIER * MAX_CALIBRATION_ERROR_M
ZERO = (0, 0, 0)
AXIAL_OFFSETS = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))
POSITION_OFFSETS = AXIAL_OFFSETS + (
    (1, 1, 0), (-1, -1, 0), (0, 1, 1), (0, -1, -1), (1, 0, -1), (-1, 0, 1),
)
ORIENTATION_OFFSETS = AXIAL_OFFSETS + tuple(
    tuple(component * COMBINED_ROTATION_SCALE for component in angles)
    for angles in ((1, 1, 0), (-1, -1, 0), (1, 0, 1), (-1, 0, -1), (0, 1, -1), (0, -1, 1))
)
VALIDATION_OFFSETS = (
    ((0.5, -0.5, 1), ZERO),
    ((-0.5, 0.5, -1), ZERO),
    ((0.5, 0.5, 0.8), (0.75, -0.5, 0)),
    ((-0.5, -0.5, -0.8), (0, 0.5, -0.75)),
)
VALIDATION_LATERAL_ALTERNATIVES = (
    (0.5, 0.5), (-0.5, -0.5), (-0.5, 0.5), (0.5, -0.5),
    (0.9, 0), (-0.9, 0), (0, 0.9), (0, -0.9),
)
VALIDATION_TILT_ALTERNATIVES = ((0.55, 0, 0), (-0.55, 0, 0), (0, 0.55, 0), (0, -0.55, 0))
BOARD_CORNERS = np.array([(x * SQUARE_M, y * SQUARE_M, 0.0)
                          for x in (0, PATTERN[0] - 1) for y in (0, PATTERN[1] - 1)])


@dataclass
class MotionCheck:
    reference: dict
    anchor: dict
    model: dict | None
    allow_bad_images: bool = False
    last_observation: float = field(default_factory=time.monotonic)
    last_image_ns: int = 0
    next_check: float = 0.0
    pending: object = None
    bad_frames: int = 0


@dataclass(frozen=True)
class RelativeMotion:
    fk_angle_deg: float
    vision_angle_deg: float
    fk_distance_m: float
    vision_distance_m: float

    @property
    def angle_error_deg(self):
        return abs(self.fk_angle_deg - self.vision_angle_deg)

    @property
    def distance_error_m(self):
        return abs(self.fk_distance_m - self.vision_distance_m)

    def rotation_report(self):
        return (f"转角 FK {self.fk_angle_deg:.2f}° / 视觉 {self.vision_angle_deg:.2f}°，"
                f"差 {self.angle_error_deg:.2f}°")

    def distance_report(self):
        return (f"位移 FK {self.fk_distance_m * 1000:.2f} / 视觉 {self.vision_distance_m * 1000:.2f} mm，"
                f"差 {self.distance_error_m * 1000:.2f} mm")


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def pose_matrix(pose):
    p, q = pose.position, pose.orientation
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    matrix[:3, 3] = [p.x, p.y, p.z]
    return matrix


def target_pose(frame, matrix):
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = matrix[:3, 3].tolist()
    q = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
    pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
    return pose


def robot_state(joints):
    state = RobotState(is_diff=True)
    state.joint_state.name = list(joints)
    state.joint_state.position = list(joints.values())
    return state


def has_rotation_coverage(fk):
    relative = fk[0, :3, :3].T @ fk[:, :3, :3]
    singular = np.linalg.svd(Rotation.from_matrix(relative).as_rotvec(), compute_uv=False)
    return len(singular) >= 2 and singular[1] >= max(math.radians(8), 0.1 * singular[0])


def board_point_error(predicted, observed):
    # 位姿差在棋盘上的最大点位误差可在内角点矩形的四角求得。
    difference = BOARD_CORNERS @ (predicted[:3, :3] - observed[:3, :3]).T
    difference += predicted[:3, 3] - observed[:3, 3]
    return float(np.linalg.norm(difference, axis=1).max())


def relative_motion_errors(reference, fk, camera):
    reference_fk = np.asarray(reference["T_base_ee"])
    reference_camera = np.asarray(reference["T_camera_board"])
    fk_angle = Rotation.from_matrix(reference_fk[:3, :3].T @ fk[:3, :3]).magnitude()
    camera_angle = Rotation.from_matrix(reference_camera[:3, :3].T @ camera[:3, :3]).magnitude()
    return RelativeMotion(
        math.degrees(fk_angle), math.degrees(camera_angle),
        float(np.linalg.norm(fk[:3, 3] - reference_fk[:3, 3])),
        float(np.linalg.norm(camera[:3, 3] - reference_camera[:3, 3])),
    )


def calibrated_board_error(model, fk, camera):
    return board_point_error(fk @ np.asarray(model["T_ee_board"]),
                             np.asarray(model["T_base_camera"]) @ camera)


def validation_errors(model, fk, camera):
    predicted = fk @ np.asarray(model["T_ee_board"])
    observed = np.asarray(model["T_base_camera"]) @ camera
    angle = Rotation.from_matrix(predicted[:3, :3].T @ observed[:3, :3]).magnitude()
    return {
        "board_translation_error_mm": 1000 * float(np.linalg.norm(predicted[:3, 3] - observed[:3, 3])),
        "board_rotation_error_deg": math.degrees(angle),
        "max_board_point_error_mm": 1000 * board_point_error(predicted, observed),
    }


def chessboard_points():
    points = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    points[:, :2] = np.mgrid[:PATTERN[0], :PATTERN[1]].T.reshape(-1, 2) * SQUARE_M
    return points


def handeye_result(name, transform, board_in_ee, fk, camera, samples):
    boards = np.linalg.inv(fk) @ transform @ camera
    trans_errors = np.linalg.norm(boards[:, :3, 3] - board_in_ee[:3, 3], axis=1)
    angle_errors = (Rotation.from_matrix(board_in_ee[:3, :3]).inv() * Rotation.from_matrix(boards[:, :3, :3])).magnitude()
    board_errors = [board_point_error(f @ board_in_ee, transform @ c) for f, c in zip(fk, camera)]
    trans_worst, rotation_worst, board_worst = (int(np.argmax(errors))
                                               for errors in (trans_errors, angle_errors, board_errors))
    rmse_m = float(np.sqrt(np.mean(trans_errors**2)))
    rmse_rad = float(np.sqrt(np.mean(angle_errors**2)))
    # 用棋盘对角线将角度误差转换为同量纲的长度，比较手眼算法。
    score = math.hypot(rmse_m, math.hypot(12, 9) * SQUARE_M * rmse_rad)
    return {
        "method": name, "T_base_camera": transform.tolist(), "T_ee_board": board_in_ee.tolist(),
        "translation_m": transform[:3, 3].tolist(),
        "quaternion_xyzw": Rotation.from_matrix(transform[:3, :3]).as_quat().tolist(),
        "board_translation_rmse_mm": 1000 * rmse_m,
        "board_rotation_rmse_deg": math.degrees(rmse_rad),
        "board_translation_max_mm": 1000 * float(trans_errors[trans_worst]),
        "board_translation_max_sample_index": samples[trans_worst].get("index", trans_worst),
        "board_rotation_max_deg": math.degrees(angle_errors[rotation_worst]),
        "board_rotation_max_sample_index": samples[rotation_worst].get("index", rotation_worst),
        "max_board_point_error_mm": 1000 * board_errors[board_worst],
        "max_board_point_error_sample_index": samples[board_worst].get("index", board_worst),
        "score_m": score,
    }


def refine_reprojection(baseline, fk, camera, samples, cv):
    points = chessboard_points().astype(float)
    observations = [(np.asarray(s["corners_px"]), np.asarray(s["camera_matrix"]),
                     np.asarray(s["distortion_coefficients"])) for s in samples]

    def unpack(parameters):
        poses = np.repeat(np.eye(4)[None], 2, axis=0)
        parameters = parameters.reshape(2, 6)
        poses[:, :3, :3] = Rotation.from_rotvec(parameters[:, :3]).as_matrix()
        poses[:, :3, 3] = parameters[:, 3:]
        return poses

    def residuals(parameters):
        base_from_camera, ee_from_board = unpack(parameters)
        camera_from_boards = np.linalg.inv(base_from_camera) @ fk @ ee_from_board
        deltas = []
        for pose, (corners, k, d) in zip(camera_from_boards, observations):
            projected, _ = cv.projectPoints(points, Rotation.from_matrix(pose[:3, :3]).as_rotvec(),
                                            pose[:3, 3], k, d)
            deltas.append(projected.reshape(-1, 2) - corners)
        return np.concatenate(deltas).ravel()

    initial_poses = np.asarray([baseline["T_base_camera"], baseline["T_ee_board"]])
    initial = np.column_stack((Rotation.from_matrix(initial_poses[:, :3, :3]).as_rotvec(),
                               initial_poses[:, :3, 3])).ravel()
    before = residuals(initial)
    fitted = least_squares(residuals, initial, loss="soft_l1", f_scale=1.0, x_scale="jac", max_nfev=200)
    if not fitted.success or not np.isfinite(fitted.x).all() or not np.isfinite(fitted.fun).all():
        raise ValueError("联合重投影优化未收敛到有限解。")
    transform, board_in_ee = unpack(fitted.x)
    camera_from_boards = np.linalg.inv(transform) @ fk @ board_in_ee
    depths = points @ camera_from_boards[:, 2, :3].T + camera_from_boards[:, 2, 3]
    if np.any(depths <= 0):
        raise ValueError("联合重投影优化得到相机后方的训练角点。")

    result = handeye_result(f"{baseline['method']} + 重投影联合优化", transform, board_in_ee, fk, camera, samples)
    baseline["training_reprojection_rmse_px"] = float(np.sqrt(2 * np.mean(before**2)))
    result["training_reprojection_rmse_px"] = float(np.sqrt(2 * np.mean(fitted.fun**2)))
    return result


def solve_handeye(samples, cv):
    fk = np.asarray([sample["T_base_ee"] for sample in samples])
    camera = np.asarray([sample["T_camera_board"] for sample in samples])
    inverse_fk = np.linalg.inv(fk)
    if not has_rotation_coverage(fk):
        raise RuntimeError("有效样本的转动方向过于单一，无法可靠标定。")

    results = []
    for name, method in (
        ("Tsai-Lenz", cv.CALIB_HAND_EYE_TSAI),
        ("Park", cv.CALIB_HAND_EYE_PARK),
        ("Horaud", cv.CALIB_HAND_EYE_HORAUD),
        ("Daniilidis", cv.CALIB_HAND_EYE_DANIILIDIS),
    ):
        try:
            rotation, translation = cv.calibrateHandEye(
                inverse_fk[:, :3, :3], inverse_fk[:, :3, 3],
                camera[:, :3, :3], camera[:, :3, 3], method=method,
            )
        except cv.error:
            continue
        if (not np.isfinite(rotation).all() or not np.isfinite(translation).all()
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
                or not np.isclose(np.linalg.det(rotation), 1, atol=1e-6)):
            continue
        transform = np.eye(4)
        transform[:3, :3], transform[:3, 3] = rotation, translation.ravel()
        boards = inverse_fk @ transform @ camera
        positions = boards[:, :3, 3]
        rotations = Rotation.from_matrix(boards[:, :3, :3])
        board_in_ee = np.eye(4)
        board_in_ee[:3, 3] = positions.mean(axis=0)
        mean_rotation = rotations.mean()
        board_in_ee[:3, :3] = mean_rotation.as_matrix()
        results.append(handeye_result(name, transform, board_in_ee, fk, camera, samples))
    if not results:
        raise RuntimeError("四种手眼算法都未得到有效解。")
    calibration = {"methods": results}
    for baseline in tuple(results):
        try:
            results.append(refine_reprojection(baseline, fk, camera, samples, cv))
        except (ValueError, np.linalg.LinAlgError, cv.error) as error:
            calibration.setdefault("refinement_errors", {})[baseline["method"]] = str(error)
    results.sort(key=lambda result: result["score_m"])
    best = next((result for result in results
                 if result["max_board_point_error_mm"] <= MAX_CALIBRATION_ERROR_MM), None)
    if best is None:
        closest = min(results, key=lambda result: result["max_board_point_error_mm"])
        error, index = closest["max_board_point_error_mm"], closest["max_board_point_error_sample_index"]
        raise RuntimeError(f"标定样本最大点位偏差最低仍为 {error:.2f} mm（{closest['method']}，点 {index}），"
                           f"超过 {MAX_CALIBRATION_ERROR_MM:g} mm，请检查棋盘安装和机械臂运动学。")
    calibration["best"] = best
    return calibration


class ChessboardCamera:
    def __init__(self, node, args):
        import cv2

        self.cv = cv2
        self.info = None
        self.images = deque(maxlen=6)
        self.detections = deque(maxlen=self.images.maxlen)
        self.pipeline = None
        self.points = chessboard_points()
        if not args.start_camera:
            node.create_subscription(CameraInfo, args.info_topic, self.on_info, qos_profile_sensor_data)
            node.create_subscription(Image, args.image_topic, self.on_image, qos_profile_sensor_data)

    def open_usb(self, *, width=1920, height=1080, fps=15):
        try:
            import pyrealsense2 as rs
        except ImportError as error:
            raise RuntimeError("--start-camera 需要安装 pyrealsense2。") from error

        try:
            pipeline = rs.pipeline()
            config = rs.config()
            config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
            profile = pipeline.start(config)
        except RuntimeError as error:
            raise RuntimeError(f"无法打开 RealSense 彩色流，请检查 USB 连接及相机是否被占用：{error}") from error
        self.pipeline = pipeline
        self.system_timestamp_domains = (rs.timestamp_domain.global_time, rs.timestamp_domain.system_time)
        sensor = profile.get_device().first_color_sensor()
        if sensor.supports(rs.option.global_time_enabled):
            sensor.set_option(rs.option.global_time_enabled, 1)

        stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = stream.get_intrinsics()
        coeffs = list(intr.coeffs)
        if intr.model == rs.distortion.none:
            coeffs = [0.0] * 5
        elif intr.model != rs.distortion.brown_conrady and not (
            intr.model in (rs.distortion.inverse_brown_conrady, rs.distortion.modified_brown_conrady)
            and not any(coeffs)
        ):
            raise RuntimeError(f"USB 彩色流的畸变模型 {intr.model} 无法用于当前棋盘解算。")
        self.info = CameraInfo(
            width=intr.width, height=intr.height, distortion_model="plumb_bob",
            k=[intr.fx, 0.0, intr.ppx, 0.0, intr.fy, intr.ppy, 0.0, 0.0, 1.0], d=coeffs,
        )
        self.info.header.frame_id = "camera_color_optical_frame"
        return stream.fps()

    def poll_usb(self):
        if self.pipeline is None:
            return None
        frames = self.pipeline.poll_for_frames()
        if not frames:
            return None
        color = frames.get_color_frame()
        # 全局时间或系统时间才能与使用系统时钟的 ROS 关节反馈配对。
        if not color or color.get_frame_timestamp_domain() not in self.system_timestamp_domains:
            return None
        seconds, milliseconds = divmod(color.get_timestamp(), 1_000)
        timestamp_ns = int(seconds) * 1_000_000_000 + round(milliseconds * 1e6)
        width, height = color.get_width(), color.get_height()
        image = Image(width=width, height=height, encoding="bgr8", step=width * 3,
                      data=np.asanyarray(color.get_data()).tobytes())
        image.header.frame_id = self.info.header.frame_id
        image.header.stamp.sec, image.header.stamp.nanosec = divmod(timestamp_ns, 1_000_000_000)
        self.on_image(image)
        return image

    def close(self):
        if self.pipeline is not None:
            self.pipeline.stop()

    def on_info(self, msg):
        self.info = msg

    def on_image(self, msg):
        self.images.append(msg)

    def pixels(self, image):
        channels = {"mono8": 1, "rgb8": 3, "bgr8": 3}.get(image.encoding)
        if channels is None:
            raise RuntimeError(f"不支持图像编码 {image.encoding}。")
        rows = np.frombuffer(bytes(image.data), dtype=np.uint8).reshape(image.height, image.step)
        pixels = rows[:, :image.width * channels]
        return pixels if channels == 1 else pixels.reshape(image.height, image.width, channels)

    def detect(self, image, info, rejected):
        for cached_image, cached_info, result, reasons in self.detections:
            if image is cached_image and info is cached_info:
                rejected.update(reasons)
                return result
        reasons = Counter()
        result = self.detect_chessboard(image, info, reasons)
        self.detections.append((image, info, result, reasons))
        rejected.update(reasons)
        return result

    def detect_chessboard(self, image, info, rejected):
        cv = self.cv
        if ((image.width, image.height) != (info.width, info.height)
                or not image.header.frame_id or image.header.frame_id != info.header.frame_id
                or info.distortion_model not in ("plumb_bob", "rational_polynomial", "")
                or info.k[0] <= 0 or info.k[4] <= 0
                or info.binning_x > 1 or info.binning_y > 1
                or info.roi.x_offset or info.roi.y_offset
                or info.roi.width not in (0, info.width)
                or info.roi.height not in (0, info.height)):
            raise RuntimeError("彩色图像和 CameraInfo 不匹配，或相机内参/畸变模型不支持。")
        pixels = self.pixels(image)
        gray = pixels if image.encoding == "mono8" else cv.cvtColor(
            pixels,
            cv.COLOR_RGB2GRAY if image.encoding == "rgb8" else cv.COLOR_BGR2GRAY,
        )
        found, corners = cv.findChessboardCornersSB(gray, PATTERN, cv.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            rejected["未找到 11×8 内角点"] += 1
            return None
        grid = corners.reshape(PATTERN[1], PATTERN[0], 2)
        # 对角内格是反色（11×8 内角点）。固定棋盘的第一个内格为黑色，
        # 使角点顺序在检测器发生 180° 翻转时仍指向同一实体坐标。
        first = grid[:2, :2].mean(axis=(0, 1))
        last = grid[-2:, -2:].mean(axis=(0, 1))
        a, b = (float(cv.getRectSubPix(gray, (3, 3), tuple(point)).mean())
                for point in (first, last))
        if abs(a - b) < 20:
            rejected["棋盘黑白格对比度不足"] += 1
            return None
        if a > b:
            corners = np.ascontiguousarray(corners[::-1])
        k, d = np.asarray(info.k).reshape(3, 3), np.asarray(info.d)
        ok, rvec, tvec = cv.solvePnP(self.points, corners, k, d)
        if not ok or not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            rejected["PnP 位姿解算失败"] += 1
            return None
        rotation = cv.Rodrigues(rvec)[0]
        if np.min((self.points @ rotation.T + tvec.ravel())[:, 2]) <= 0:
            rejected["PnP 解算的棋盘位于相机后方"] += 1
            return None
        projected = cv.projectPoints(self.points, rvec, tvec, k, d)[0]
        rmse = float(np.sqrt(np.mean(np.sum((projected - corners)**2, axis=-1))))
        transform = np.eye(4)
        transform[:3, :3], transform[:3, 3] = rotation, tvec.ravel()
        return transform, rmse, corners


class RosResponseTimeout(RuntimeError):
    pass


class SampleImageQualityError(RuntimeError):
    pass


class Calibration(Node):
    def __init__(self, args):
        super().__init__("g01_handeye_calibration")
        self.args = args
        side = args.arm[0]
        self.base, self.tip, self.group = f"{side}_base_link", f"{side.upper()}6", f"{args.arm}_arm"
        self.arm = [f"{side}_arm_joint{i}" for i in range(1, 7)]
        self.required = ["base_joint1", "base_joint2", "body_joint1", "body_joint2", "head_joint"]
        self.required += [f"{s}_arm_joint{i}" for s in ("l", "r") for i in range(1, 7)]
        self.fixed = [name for name in self.required if name not in self.arm]
        self.history = deque(maxlen=300)
        self.create_subscription(JointState, args.joint_topic, self.on_joints, qos_profile_sensor_data)
        self.fk_client = self.create_client(GetPositionFK, "/compute_fk")
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.validity_client = self.create_client(GetStateValidity, "/check_state_validity")
        self.hardware_client = self.create_client(
            ListHardwareComponents, "/controller_manager/list_hardware_components"
        )
        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.execute_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.camera = ChessboardCamera(self, args) if args.mode == "real" else None
        self.preview_window = None
        self.preview_image = None
        self.preview_next = 0.0
        self.preview_confirmed = False
        self.preview_stage = "Waiting for calibration board"
        self.motion_check = None
        self.vision_worker = ThreadPoolExecutor(max_workers=1)

    def on_joints(self, msg):
        joints = dict(zip(msg.name, msg.position))
        if all(name in joints and math.isfinite(joints[name]) for name in self.required):
            self.history.append((time.monotonic(), stamp_ns(msg.header.stamp),
                                 {name: joints[name] for name in self.required}))

    def detect_frame(self, image, info, rejected):
        # 高分辨率角点检测期间继续取图和接收关节反馈。
        future = self.vision_worker.submit(self.camera.detect, image, info, rejected)
        while not future.done() and rclpy.ok():
            self.camera.poll_usb()
            rclpy.spin_once(self, timeout_sec=0.01)
        return future.result()

    def await_future(self, future, timeout, operation):
        if self.wait_until(lambda: future if future.done() else None, timeout) is None:
            raise RosResponseTimeout(f"{operation} 在 {timeout:g} 秒内未响应。")
        return future.result()

    def query(self, client, request, *, detail=""):
        # 只对无副作用的查询重试，避免重复发送轨迹或动作目标。
        operation = f"服务 {client.srv_name}{detail}"
        for attempt in range(1, 4):
            future = client.call_async(request)
            try:
                return self.await_future(future, 5.0, operation)
            except RosResponseTimeout:
                client.remove_pending_request(future)
                if attempt == 3:
                    raise RosResponseTimeout(f"{operation} 连续 {attempt} 次未响应（每次等待 5 秒）。") from None
                self.get_logger().warning(f"{operation} 第 {attempt} 次查询超时，正在重试。")

    def wait_until(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            if self.camera is not None:
                self.refresh_camera()
            if self.motion_check is not None:
                self.watch_motion()
            value = predicate()
            if value is not None:
                return value
            rclpy.spin_once(self, timeout_sec=min(remaining, 0.05))
        return None

    def current(self):
        since = time.monotonic()
        value = self.wait_until(
            lambda: self.history[-1][2] if self.history and self.history[-1][0] >= since else None,
            5.0,
        )
        if value is None:
            raise RuntimeError(f"{self.args.joint_topic} 未收到完整的 G01 关节反馈。")
        return value

    def require_close(self, actual, expected, names, angle_tol, label):
        changed = [name for name in names
                   if abs(actual[name] - expected[name]) > (0.002 if name in
                      ("base_joint1", "body_joint1") else angle_tol)]
        if changed:
            raise RuntimeError(f"{label}：{', '.join(changed)}。停止执行。")

    def connect(self):
        for client in (self.hardware_client, self.fk_client, self.ik_client):
            if not self.wait_until(lambda: client.service_is_ready() or None, 30.0):
                raise RuntimeError(f"服务 {client.srv_name} 不可用。")
        result = self.query(self.hardware_client, ListHardwareComponents.Request())
        expected = ("mock_components/GenericSystem" if self.args.mode == "sim"
                    else "g01_topic_hardware/G01TopicSystem")
        components = [item for item in result.component if item.name == "G01System"]
        if len(components) != 1 or components[0].class_type != expected:
            raise RuntimeError(f"--mode {self.args.mode} 要求 ros2_control 使用 {expected}。")
        for client in (self.move_client, self.execute_client):
            if not self.wait_until(lambda: client.server_is_ready() or None, 10.0):
                raise RuntimeError("MoveIt 规划或执行 action 不可用。")

    def fk_request(self, joints, frame, link=None):
        request = GetPositionFK.Request()
        request.header.frame_id = frame
        request.fk_link_names = [link or self.tip]
        request.robot_state = robot_state(joints)
        return request

    def fk_matrix(self, response, frame):
        if (response.error_code.val != MoveItErrorCodes.SUCCESS
                or len(response.pose_stamped) != 1 or response.pose_stamped[0].header.frame_id != frame):
            raise RuntimeError(f"MoveIt FK 失败，坐标系 {frame}，错误码 {response.error_code.val}。")
        matrix = pose_matrix(response.pose_stamped[0].pose)
        if not np.isfinite(matrix).all():
            raise RuntimeError(f"MoveIt FK 在 {frame} 中返回了无效位姿。")
        return matrix

    def fk(self, joints, frame, *, link=None):
        response = self.query(self.fk_client, self.fk_request(joints, frame, link),
                              detail=f"（{link or self.tip} → {frame}）")
        return self.fk_matrix(response, frame)

    def action(self, client, goal, timeout, operation, motion_check=None):
        send = handle = result = None
        self.motion_check = motion_check
        try:
            send = client.send_goal_async(goal)
            handle = self.await_future(send, 10, f"{operation}的目标确认")
            if not handle.accepted:
                raise RuntimeError("MoveIt 拒绝 action 目标。")
            result = handle.get_result_async()
            return self.await_future(result, timeout, f"{operation}的结果")
        except (Exception, KeyboardInterrupt):
            if handle is None and send is not None:
                # 给还在途中的目标确认一次机会，以便取消已接受的动作。
                rclpy.spin_until_future_complete(self, send, timeout_sec=2)
                if send.done() and not send.cancelled() and send.exception() is None:
                    handle = send.result()
            if handle is not None and handle.accepted:
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel, timeout_sec=3)
                result = result if result is not None else handle.get_result_async()
                rclpy.spin_until_future_complete(self, result, timeout_sec=3)
                if not result.done():
                    self.get_logger().error("已请求取消轨迹，仍未收到 MoveIt 的终止确认。")
            raise
        finally:
            if motion_check is not None and motion_check.pending is not None:
                future = motion_check.pending[0]
                if not future.done():
                    self.fk_client.remove_pending_request(future)
            self.motion_check = None

    def pose_ik(self, seed, pose, index, *, avoid_collisions=True):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name, ik.ik_link_name = self.group, self.tip
        ik.pose_stamped, ik.robot_state = pose, robot_state(seed)
        ik.avoid_collisions = avoid_collisions
        ik.timeout.nanosec = 250_000_000
        response = self.query(self.ik_client, request, detail=f"（候选点 {index}）")
        code = response.error_code.val
        if code in (MoveItErrorCodes.NO_IK_SOLUTION, MoveItErrorCodes.GOAL_IN_COLLISION,
                    MoveItErrorCodes.TIMED_OUT):
            return None, code
        if code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"MoveIt IK 请求失败，错误码 {code}。")
        joints = response.solution.joint_state
        solution = dict(zip(joints.name, joints.position))
        if not all(name in solution and math.isfinite(solution[name]) for name in self.arm):
            raise RuntimeError("MoveIt IK 返回的关节解不完整。")
        return solution, code

    def plan(self, seed, pose, index, reference):
        reason = MoveItErrorCodes.NO_IK_SOLUTION
        seeds = [seed]
        if max(abs(seed[name] - reference[name]) for name in self.arm) > 0.01:
            seeds.append(reference)
        last_solution = None
        for ik_seed in seeds:
            solution, ik_code = self.pose_ik(ik_seed, pose, index)
            if solution is None:
                if last_solution is None:
                    reason = ik_code
                continue
            if last_solution is not None and max(abs(last_solution[name] - solution[name]) for name in self.arm) < 0.001:
                continue
            last_solution = solution
            # IK 可以换种子。轨迹起点始终是上一段规划终点对应的关节状态。
            trajectory, reason = self.plan_joint_target(seed, solution, index)
            if trajectory is not None:
                return trajectory, reason
        return None, reason

    def diagnose_ik(self, reference, pose, index):
        solution, _ = self.pose_ik(reference, pose, index, avoid_collisions=False)
        if solution is None:
            return "名义点跳过碰撞检查复查后仍未找到几何逆解，请检查起始姿态和可达范围。"
        if self.validity_client.service_is_ready():
            state = robot_state({**reference, **{name: solution[name] for name in self.arm}})
            request = GetStateValidity.Request(robot_state=state, group_name=self.group)
            result = self.query(self.validity_client, request, detail=f"（验收点 {index} 诊断）")
            contacts = sorted({f"{c.contact_body_1} ↔ {c.contact_body_2}" for c in result.contacts})
            if contacts:
                return f"名义点有几何逆解，该解的碰撞连杆为 {', '.join(contacts)}。"
        return "名义点已找到几何逆解，请检查碰撞场景及到达该点的轨迹。"

    def plan_joint_target(self, seed, solution, index):
        if max(abs(seed[name] - solution[name]) for name in self.arm) < 0.005:
            return None, "位姿重复"

        goal = MoveGroup.Goal()
        goal.planning_options.plan_only = True
        goal.request.group_name = self.group
        goal.request.start_state = robot_state(seed)
        goal.request.num_planning_attempts = 3
        goal.request.allowed_planning_time = 3.0
        goal.request.max_velocity_scaling_factor = self.args.speed
        goal.request.max_acceleration_scaling_factor = self.args.speed
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=solution[name],
                            tolerance_above=0.001, tolerance_below=0.001, weight=1.0)
            for name in self.arm
        ])]
        action = self.action(self.move_client, goal, 15, f"候选点 {index} 的 MoveIt 规划")
        code = action.result.error_code.val
        if code in (MoveItErrorCodes.PLANNING_FAILED, MoveItErrorCodes.GOAL_IN_COLLISION,
                    MoveItErrorCodes.INVALID_MOTION_PLAN, MoveItErrorCodes.TIMED_OUT,
                    MoveItErrorCodes.GOAL_VIOLATES_PATH_CONSTRAINTS,
                    MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED):
            return None, code
        if action.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"MoveIt 规划请求失败，错误码 {code}。")
        trajectory = action.result.planned_trajectory
        jt = trajectory.joint_trajectory
        if (not jt.points or len(jt.joint_names) != len(self.arm)
                or set(jt.joint_names) != set(self.arm)
                or trajectory.multi_dof_joint_trajectory.points):
            raise RuntimeError("MoveIt 返回的轨迹没有覆盖且仅覆盖所选六轴。")
        positions = np.asarray([point.positions for point in jt.points], dtype=float)
        if positions.shape != (len(jt.points), len(self.arm)) or not np.isfinite(positions).all():
            raise RuntimeError("MoveIt 返回的轨迹包含无效的关节位置。")
        start = dict(zip(jt.joint_names, jt.points[0].positions))
        self.require_close(start, seed, self.arm, 0.02, "规划轨迹起点与种子不一致")

        steps = np.diff(positions, axis=0)
        joint_travel = np.degrees(np.abs(steps).sum(axis=0))
        longest_joint = int(np.argmax(joint_travel))
        if joint_travel[longest_joint] > self.args.max_joint_travel_deg:
            return None, (f"关节 {jt.joint_names[longest_joint]} 累计转动 {joint_travel[longest_joint]:.1f}°，"
                          f"超过 {self.args.max_joint_travel_deg:g}° 上限")
        path_length = np.linalg.norm(steps, axis=1).sum()
        direct_length = np.linalg.norm(positions[-1] - positions[0])
        detour = math.degrees(path_length - direct_length)
        if detour > self.args.max_detour_deg:
            return None, (f"关节空间轨迹比起终点直线多走 {detour:.1f}°，"
                          f"超过 {self.args.max_detour_deg:g}° 上限")
        return trajectory, code

    def watch_motion(self):
        check = self.motion_check
        now = time.monotonic()
        if not self.history or now - self.history[-1][0] > MOTION_DATA_TIMEOUT:
            raise RuntimeError("运动期间关节反馈中断。")
        self.require_close(self.history[-1][2], check.reference, self.fixed, 0.005, "运动期间固定关节发生移动")

        if check.pending is not None and check.pending[0].done():
            future, camera = check.pending
            check.pending = None
            fk = self.fk_matrix(future.result(), self.base)
            motion = relative_motion_errors(check.anchor, fk, camera)
            mismatch = (motion.angle_error_deg > MOTION_MAX_ROTATION_DIFF_DEG
                        or (motion.fk_angle_deg <= MOTION_TRANSLATION_ONLY_DEG
                            and motion.distance_error_m > MOTION_MAX_ERROR_M))
            detail = f"{motion.rotation_report()}，{motion.distance_report()}"
            if check.model is not None:
                error = calibrated_board_error(check.model, fk, camera)
                mismatch |= error > MOTION_MAX_ERROR_M
                detail += f"，棋盘最大点位差 {error * 1000:.2f} mm"
            check.bad_frames = check.bad_frames + 1 if mismatch else 0
            if check.bad_frames >= MOTION_BAD_FRAME_LIMIT:
                raise RuntimeError(f"运动期间连续 {check.bad_frames} 帧不一致，{detail}。"
                                   "请检查棋盘安装、零点和机械臂运动学。")
            check.last_observation = now

        if now - check.last_observation > MOTION_DATA_TIMEOUT:
            raise RuntimeError("运动期间未收到可与关节反馈配对的有效棋盘位姿或 FK。")
        if check.pending is not None or now < check.next_check or self.camera.info is None:
            return

        # 运动中按图像时间插值关节状态，避免用最新反馈代替曝光时的位姿。
        for image in reversed(tuple(self.camera.images)):
            stamp = stamp_ns(image.header.stamp)
            if stamp <= check.last_image_ns:
                break
            before = next((item for item in reversed(self.history) if item[1] <= stamp), None)
            after = next((item for item in self.history if item[1] >= stamp), None)
            if before is None or after is None or max(stamp - before[1], after[1] - stamp) > MOTION_MAX_SKEW_NS:
                continue
            if image.header.frame_id != check.anchor["camera_frame"]:
                raise RuntimeError("运动期间相机光学坐标系发生变化。")
            check.last_image_ns = stamp
            check.next_check = now + 0.12
            detection = self.detect_frame(image, self.camera.info, Counter())
            if detection is not None and detection[1] <= self.args.max_reprojection:
                alpha = (stamp - before[1]) / (after[1] - before[1]) if after[1] > before[1] else 0.0
                joints = {name: before[2][name] + alpha * (after[2][name] - before[2][name])
                          for name in self.required}
                future = self.fk_client.call_async(self.fk_request(joints, self.base))
                check.pending = (future, detection[0])
            elif check.allow_bad_images:
                # 训练途中棋盘可能出画。仍要求新图像、同步关节反馈和有效轨迹执行。
                check.last_observation = now
            break

    def collect(self, index, reference, expected):
        after = self.get_clock().now().nanoseconds + int(self.args.settle * 1e9)
        max_skew = int(self.args.max_skew * 1e9)
        seen = 0
        best_rmse = None
        best_skew = None
        longest_gap = 0
        paired = 0
        rejected = Counter()
        stable_frames = []

        def synchronized_frames():
            nonlocal best_skew
            info = self.camera.info
            if info is None or not self.history:
                return None
            pairs = []
            cutoff = max(seen, after)
            for image in self.camera.images:
                stamp = stamp_ns(image.header.stamp)
                if stamp <= cutoff or stamp > self.history[-1][1]:
                    continue
                before = next((item for item in reversed(self.history)
                               if after <= item[1] <= stamp), None)
                later = next((item for item in self.history if item[1] >= stamp), None)
                if before is not None and later is not None:
                    skew = max(stamp - before[1], later[1] - stamp)
                    best_skew = skew if best_skew is None else min(best_skew, skew)
                    if skew <= max_skew:
                        pairs.append((image, info, before, later))
                        cutoff = stamp
            return pairs or None

        deadline = time.monotonic() + self.args.capture_timeout
        pending = deque()
        while time.monotonic() < deadline:
            if not pending:
                batch = self.wait_until(synchronized_frames, deadline - time.monotonic())
                if batch is None:
                    break
                # 持有已配对的帧，避免逐帧解算时被相机缓冲区中的新帧覆盖。
                pending.extend(batch)
            paired += 1
            image, info, before, later = pending.popleft()
            seen = stamp_ns(image.header.stamp)
            for frame in (before, later):
                self.require_close(frame[2], reference, self.fixed, 0.005, "头部、躯干或另一条臂发生移动")
            if max(abs(before[2][name] - later[2][name]) for name in self.arm) > 0.002:
                rejected["采样时机械臂仍在移动"] += 1
                stable_frames.clear()
                continue
            nearest = min((before, later), key=lambda item: abs(item[1] - seen))
            self.require_close(nearest[2], expected, self.arm, 0.025, "末端未到达轨迹终点")
            detection = self.detect_frame(image, info, rejected)
            if detection is None:
                stable_frames.clear()
                continue
            matrix, rmse, corners = detection
            best_rmse = rmse if best_rmse is None else min(best_rmse, rmse)
            if not math.isfinite(rmse) or rmse > self.args.max_reprojection:
                rejected["重投影误差超限"] += 1
                stable_frames.clear()
                continue

            if stable_frames and seen - stable_frames[-1][0] > MAX_STABLE_FRAME_GAP_NS:
                longest_gap = max(longest_gap, seen - stable_frames[-1][0])
                rejected["稳定检查帧间隔过长"] += 1
                stable_frames.clear()
            # 与整个窗口比较，避免棋盘缓慢漂移却逐帧通过检查。
            if any(np.mean(np.sum((corners - previous)**2, axis=-1)) > MAX_CORNER_SHIFT_RMSE_PX**2
                   for _, previous in stable_frames):
                rejected["棋盘角点仍在移动"] += 1
                stable_frames.clear()
            stable_frames.append((seen, corners))
            if time.monotonic() >= deadline:
                break
            if len(stable_frames) >= STABLE_FRAME_COUNT and seen - stable_frames[0][0] >= STABLE_DURATION_NS:
                return {
                    "index": index, "image_stamp_ns": seen, "joint_stamp_ns": nearest[1],
                    "joint_positions_rad_or_m": nearest[2], "camera_frame": image.header.frame_id,
                    "T_base_ee": self.fk(nearest[2], self.base).tolist(),
                    "T_camera_board": matrix.tolist(), "reprojection_rmse_px": rmse,
                    "corners_px": corners.reshape(-1, 2).tolist(),
                    "camera_matrix": np.asarray(info.k).reshape(3, 3).tolist(),
                    "distortion_coefficients": list(info.d),
                }

        if paired:
            details = [f"已配对 {paired} 帧", *(f"{reason} {count} 帧" for reason, count in rejected.items())]
            if longest_gap:
                details.append(f"最长帧间隔 {longest_gap / 1e6:.1f} ms（上限 {MAX_STABLE_FRAME_GAP_NS / 1e6:g} ms）")
            if best_rmse is not None:
                details.append(f"最佳重投影误差 {best_rmse:.2f} px（上限 {self.args.max_reprojection:g} px）")
            summary = "，".join(details)
        elif self.camera.info is None or not self.camera.images or not self.history:
            missing = []
            if self.camera.info is None:
                missing.append("相机内参")
            if not self.camera.images:
                missing.append("彩色图像")
            if not self.history:
                missing.append("完整的关节反馈")
            summary = f"没有可配对的数据，缺少{'、'.join(missing)}"
        else:
            now = self.get_clock().now().nanoseconds
            image_stamp = stamp_ns(self.camera.images[-1].header.stamp)
            joint_stamp = self.history[-1][1]
            summary = (f"图像与关节反馈未配对（每侧上限 {self.args.max_skew * 1e3:g} ms）。"
                       f"最新图像时间减节点时间 {(image_stamp - now) / 1e6:.1f} ms，"
                       f"最新关节时间减节点时间 {(joint_stamp - now) / 1e6:.1f} ms")
            if best_skew is not None:
                summary += f"，最接近的前后关节反馈最大时间差 {best_skew / 1e6:.1f} ms"
        image_rejections = (rejected.keys() - {"采样时机械臂仍在移动", "稳定检查帧间隔过长"})
        error_type = SampleImageQualityError if image_rejections and not rejected["采样时机械臂仍在移动"] else RuntimeError
        raise error_type(f"点 {index} 在 {self.args.capture_timeout:g} 秒内未获得稳定的相机数据。"
                           f"需连续至少 {STABLE_FRAME_COUNT} 帧且覆盖 {STABLE_DURATION_NS / 1e6:g} ms，"
                           f"帧间角点位移 RMSE 不超过 {MAX_CORNER_SHIFT_RMSE_PX:g} px。{summary}。")

    def save(self, data):
        output = self.args.output or Path(f"g01_handeye_{self.args.arm}.json")
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=output.parent, delete=False) as handle:
            temporary = Path(handle.name)
            try:
                handle.write(json.dumps(data, indent=2, allow_nan=False) + "\n")
                handle.close()
                if output.exists():
                    temporary.chmod(S_IMODE(output.stat().st_mode))
                temporary.replace(output)
            finally:
                temporary.unlink(missing_ok=True)
        return output

    def open_preview(self):
        if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            raise RuntimeError("实时预览需要桌面图形会话，无显示环境可使用 --no-preview。")
        cv = self.camera.cv
        window = "G01 Camera Preview"
        try:
            cv.namedWindow(window, cv.WINDOW_NORMAL)
        except cv.error as error:
            raise RuntimeError(f"无法打开 OpenCV 预览窗口：{error}") from error
        self.preview_window = window

    def refresh_camera(self):
        self.camera.poll_usb()
        if self.preview_window is None:
            return
        cv = self.camera.cv
        now = time.monotonic()
        image = self.camera.images[-1] if self.camera.images else None
        if image is not None and image is not self.preview_image and now >= self.preview_next:
            self.preview_next = now + 0.1
            self.preview_image = image
            pixels = self.camera.pixels(image)
            if image.encoding == "rgb8":
                pixels = cv.cvtColor(pixels, cv.COLOR_RGB2BGR)
            elif image.encoding == "mono8":
                pixels = cv.cvtColor(pixels, cv.COLOR_GRAY2BGR)
            else:
                pixels = pixels.copy()
            status = "Waiting for CameraInfo"
            color = (0, 180, 255)
            info = self.camera.info
            if info is not None:
                detection = self.detect_frame(image, info, Counter())
                status = "Board not found"
                if detection is not None:
                    _, rmse, corners = detection
                    cv.drawChessboardCorners(pixels, PATTERN, corners, True)
                    status = f"Board detected, reprojection RMS {rmse:.2f} px"
                    color = (0, 220, 0) if rmse <= self.args.max_reprojection else (0, 180, 255)
            cv.putText(pixels, self.preview_stage, (12, 25), cv.FONT_HERSHEY_SIMPLEX, 0.60, color, 2)
            cv.putText(pixels, status, (12, 50), cv.FONT_HERSHEY_SIMPLEX, 0.60, color, 2)
            cv.imshow(self.preview_window, pixels)
        key = cv.waitKey(1) & 0xff
        if key == 27:
            raise KeyboardInterrupt
        try:
            visible = cv.getWindowProperty(self.preview_window, cv.WND_PROP_VISIBLE)
        except cv.error:
            visible = 1  # 部分 HighGUI 后端不支持查询窗口状态。
        if self.preview_image is not None and visible < 1:
            raise KeyboardInterrupt
        if key in (10, 13):
            self.preview_confirmed = True

    def candidate_pose(self, initial, world_from_camera, offset, angles):
        translation_scale = np.array([self.args.translation_m, self.args.translation_m,
                                      self.args.depth_translation_m])
        target = initial.copy()
        target[:3, 3] += world_from_camera[:3, :3] @ (translation_scale * offset)
        target[:3, :3] = initial[:3, :3] @ Rotation.from_euler(
            "xyz", math.radians(self.args.rotation_deg) * np.asarray(angles)
        ).as_matrix()
        return target_pose("world", target)

    def plan_calibration(self, reference, initial, world_from_camera):
        candidates = (
            [("Position", offset, ZERO) for offset in POSITION_OFFSETS]
            + [("Position check", None, None)]
            + [("Orientation", ZERO, angles) for angles in ORIENTATION_OFFSETS]
            + [("Validation", offset, angles) for offset, angles in VALIDATION_OFFSETS]
            + [("Final check", None, None)]
        )
        segments = []
        seed = reference.copy()
        translation_scale = np.array([self.args.translation_m, self.args.translation_m,
                                      self.args.depth_translation_m])
        self.preview_stage = "Planning calibration trajectories"

        for index, (stage, offset, angles) in enumerate(candidates, 1):
            if offset is None:
                trajectory, code = self.plan_joint_target(seed, reference, index)
            else:
                nominal_pose = self.candidate_pose(initial, world_from_camera, offset, angles)
                trajectory, code = self.plan(seed, nominal_pose, index, reference)
                if trajectory is None and stage == "Validation" and abs(offset[2]) == 1:
                    depth_mm = offset[2] * self.args.depth_translation_m * 1000
                    self.get_logger().warning(f"验收点 {index} 名义位姿不可达，尝试同一光轴偏移 {depth_mm:+g} mm 的候选。")
                    alternatives = [((x, y, offset[2]), angles) for x, y in VALIDATION_LATERAL_ALTERNATIVES
                                    if (x, y) != offset[:2]]
                    alternatives += [(offset, tilt) for tilt in VALIDATION_TILT_ALTERNATIVES]
                    for alternative, tilt in alternatives:
                        pose = self.candidate_pose(initial, world_from_camera, alternative, tilt)
                        trajectory, _ = self.plan(seed, pose, index, reference)
                        if trajectory is not None:
                            x, y, z = translation_scale * alternative * 1000
                            rpy = self.args.rotation_deg * np.asarray(tilt)
                            self.get_logger().info(f"验收点 {index} 采用相机坐标偏移 "
                                                   f"({x:+.1f}, {y:+.1f}, {z:+.1f}) mm，"
                                                   f"末端转角 {rpy.round(1).tolist()}°。")
                            break
            if trajectory is None:
                reason = code if isinstance(code, str) else f"IK 或规划返回错误码 {code}"
                if offset is None:
                    if code == "位姿重复":
                        segments.append((index, stage, None))
                        continue
                    raise RuntimeError(f"无法规划第 {index} 点返回初始关节位置，{reason}。")
                if stage == "Validation":
                    depth_mm = offset[2] * self.args.depth_translation_m * 1000
                    detail = self.diagnose_ik(reference, nominal_pose, index)
                    raise RuntimeError(f"验收点 {index} 无可执行轨迹，光轴偏移 {depth_mm:+g} mm，{reason}。{detail}")
                self.get_logger().warning(f"跳过候选点 {index}，{reason}。")
                continue
            segments.append((index, stage, trajectory))
            jt = trajectory.joint_trajectory
            seed.update(zip(jt.joint_names, jt.points[-1].positions))
            self.get_logger().info(f"候选点 {index} 规划通过。")

        planned = Counter(stage for _, stage, _ in segments)
        positions, orientations = planned["Position"], planned["Orientation"]
        if positions + orientations + 1 < self.args.min_samples or orientations < 3 or positions < 6:
            raise RuntimeError(f"可达位置点 {positions}、姿态点 {orientations}，采样数量不足。")
        if np.linalg.matrix_rank([candidates[index - 1][1] for index, stage, _ in segments
                                  if stage == "Position"]) < 3:
            raise RuntimeError("可达平移点未覆盖三个独立方向。")
        if planned["Validation"] != len(VALIDATION_OFFSETS):
            raise RuntimeError(f"只规划到 {planned['Validation']}/{len(VALIDATION_OFFSETS)} 个独立验收点。")
        return segments

    def execute_checkpoint(self, index, stage, trajectory, reference, anchor, model, *, sample_board=True):
        self.preview_stage = f"{stage} {index} - moving"
        actual = self.current()
        self.require_close(actual, reference, self.fixed, 0.005, "固定关节发生移动")
        expected = reference
        if trajectory is not None:
            jt = trajectory.joint_trajectory
            self.require_close(actual, dict(zip(jt.joint_names, jt.points[0].positions)),
                               self.arm, 0.025, "实测关节偏离下一段轨迹起点")
            duration = stamp_ns(jt.points[-1].time_from_start) / 1e9
            check = MotionCheck(reference, anchor, model, allow_bad_images=stage in ("Position", "Orientation")) if anchor is not None else None
            result = self.action(self.execute_client, ExecuteTrajectory.Goal(trajectory=trajectory),
                                 duration * 2 + 15, f"候选点 {index} 的轨迹执行", check)
            code = result.result.error_code.val
            if result.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
                raise RuntimeError(f"第 {index} 段执行失败，MoveIt 错误码 {code}。")
            expected = dict(zip(jt.joint_names, jt.points[-1].positions))
        if self.camera is None or not sample_board:
            self.require_close(self.current(), expected, self.arm, 0.025, "未到达轨迹终点")
            return None
        self.preview_stage = f"{stage} {index} - settling / sampling"
        sample = self.collect(index, reference, expected)
        if sample["camera_frame"] != anchor["camera_frame"]:
            raise RuntimeError("采样过程中相机光学坐标系发生变化。")
        z_mm = sample["T_camera_board"][2][3] * 1000
        self.get_logger().info(f"点 {index} 采样完成，棋盘原点相机 Z {z_mm:.1f} mm，"
                               f"重投影误差 {sample['reprojection_rmse_px']:.2f} px。")
        return sample

    def replace_training_sample(self, index, stage, trajectory, reference, anchor, initial, world_from_camera):
        if stage == "Position":
            offset, angles = POSITION_OFFSETS[index - 1], ZERO
        else:
            offset, angles = ZERO, ORIENTATION_OFFSETS[index - len(POSITION_OFFSETS) - 2]
        jt = trajectory.joint_trajectory
        original_endpoint = {**reference, **dict(zip(jt.joint_names, jt.points[-1].positions))}
        for scale in (0.75, 0.5):
            actual = self.current()
            self.require_close(actual, reference, self.fixed, 0.005, "固定关节发生移动")
            pose = self.candidate_pose(initial, world_from_camera, np.asarray(offset) * scale,
                                       np.asarray(angles) * scale)
            outbound, _ = self.plan(actual, pose, index, reference)
            if outbound is None:
                continue
            jt = outbound.joint_trajectory
            endpoint = {**actual, **dict(zip(jt.joint_names, jt.points[-1].positions))}
            inbound, _ = self.plan_joint_target(endpoint, original_endpoint, index)
            if inbound is None:
                continue
            self.get_logger().info(f"点 {index} 尝试原幅度 {scale:.0%} 的替代位姿。")
            try:
                sample = self.execute_checkpoint(index, stage, outbound, reference, anchor, None)
            except SampleImageQualityError as error:
                self.get_logger().warning(str(error))
                sample = None
            self.execute_checkpoint(index, stage, inbound, reference, anchor, None, sample_board=False)
            if sample is not None:
                return sample
        self.get_logger().warning(f"点 {index} 没有合格的替代样本，继续下一点。")
        return None

    def run(self):
        if self.camera is not None and not self.args.no_preview:
            self.open_preview()
        if self.args.start_camera:
            if self.get_parameter("use_sim_time").value:
                raise RuntimeError("USB 相机的时间戳需要 ROS 使用系统时钟，请关闭 use_sim_time。")
            fps = self.camera.open_usb()
            info = self.camera.info
            self.get_logger().info(f"RealSense USB 彩色流已就绪（{info.width}×{info.height}，{fps} FPS）。")
        if self.camera is not None:
            if self.wait_until(lambda: self.camera.images[-1] if self.camera.images else None,
                               self.args.capture_timeout) is None:
                raise RuntimeError("未收到带有效时间戳的相机彩色图像。")
            if self.args.preview:
                self.preview_stage = "Press Enter to start, Esc to stop"
                self.get_logger().info("请让完整棋盘入镜。点击窗口后按回车开始，按 Esc 退出。")
                self.preview_confirmed = False
                if self.wait_until(lambda: self.preview_confirmed or None, math.inf) is None:
                    raise KeyboardInterrupt

        self.connect()
        reference = self.current()
        initial = self.fk(reference, "world")
        world_from_camera = self.fk(reference, "world", link=CAMERA_LINK)
        self.preview_stage = "Reference pose - sampling"
        anchor = self.collect(0, reference, reference) if self.camera is not None else None
        if anchor is not None:
            z_start_mm = anchor["T_camera_board"][2][3] * 1000
            self.get_logger().info(f"起始棋盘原点相机 Z {z_start_mm:.1f} mm，"
                                   f"验收光轴偏移 ±{self.args.depth_translation_m * 1000:g} mm。")
        segments = self.plan_calibration(reference, initial, world_from_camera)
        samples = [anchor] if anchor is not None else []
        checks, validation = [], []
        calibration = None
        position_directions = []
        orientation_count = 0
        for index, stage, trajectory in segments:
            if stage == "Validation" and calibration is None and anchor is not None:
                if len(samples) < self.args.min_samples or len(position_directions) < 6 or orientation_count < 3:
                    raise RuntimeError(f"筛选后有效训练点不足，共 {len(samples)} 点，"
                                       f"其中平移 {len(position_directions)} 点、姿态 {orientation_count} 点。")
                if np.linalg.matrix_rank(position_directions) < 3:
                    raise RuntimeError("筛选后平移样本未充分覆盖三个独立方向。")
                calibration = solve_handeye(samples, self.camera.cv)
            model = calibration["best"] if calibration is not None else None
            try:
                sample = self.execute_checkpoint(index, stage, trajectory, reference, anchor, model)
            except SampleImageQualityError as error:
                if stage not in ("Position", "Orientation"):
                    raise
                self.get_logger().warning(f"跳过原训练样本。{error}")
                sample = self.replace_training_sample(index, stage, trajectory, reference, anchor,
                                                      initial, world_from_camera)
            if sample is None:
                continue

            fk, camera = np.asarray(sample["T_base_ee"]), np.asarray(sample["T_camera_board"])
            if stage == "Position":
                comparisons = []
                for previous in samples:
                    motion = relative_motion_errors(previous, fk, camera)
                    comparisons.append((previous["index"], motion))
                    if (motion.fk_angle_deg > MAX_POSITION_FK_ROTATION_DEG
                            or motion.angle_error_deg > MAX_POSITION_ROTATION_DIFF_DEG
                            or motion.distance_error_m > MAX_REPEAT_ERROR_M):
                        raise RuntimeError(f"平移点 {index} 与点 {previous['index']} 不一致，"
                                           f"{motion.rotation_report()}，{motion.distance_report()}。"
                                           "请检查棋盘和机械臂运动学。")
                rotation_index, rotation_check = max(comparisons, key=lambda item: item[1].angle_error_deg)
                distance_index, distance_check = max(comparisons, key=lambda item: item[1].distance_error_m)
                self.get_logger().info(f"平移点 {index} [{len(comparisons)} 组比较] "
                                       f"最大转角差对应点 {rotation_index}，{rotation_check.rotation_report()}。"
                                       f"最大位移差对应点 {distance_index}，{distance_check.distance_report()}。")
                samples.append(sample)
                position_directions.append(POSITION_OFFSETS[index - 1])
            elif stage == "Orientation":
                motion = relative_motion_errors(anchor, fk, camera)
                detail = motion.rotation_report()
                if motion.angle_error_deg > MAX_ORIENTATION_ROTATION_DIFF_DEG:
                    raise RuntimeError(f"姿态点 {index} 相对初始点，{detail}，"
                                       f"转角差超过 {MAX_ORIENTATION_ROTATION_DIFF_DEG:g}°。")
                self.get_logger().info(f"姿态点 {index} 相对初始点，{detail}。")
                samples.append(sample)
                orientation_count += 1
            elif stage == "Validation":
                motion = relative_motion_errors(anchor, fk, camera)
                errors = validation_errors(model, fk, camera)
                error_mm = errors["max_board_point_error_mm"]
                self.get_logger().info(f"独立验收点 {index} 相对初始点，{motion.rotation_report()}，"
                                       f"{motion.distance_report()}。"
                                       f"棋盘原点偏差 {errors['board_translation_error_mm']:.2f} mm，"
                                       f"姿态偏差 {errors['board_rotation_error_deg']:.2f}°，"
                                       f"角点最大偏差 {error_mm:.2f} mm。")
                if error_mm > MAX_CALIBRATION_ERROR_MM:
                    raise RuntimeError(f"独立标定验收点 {index} 最大点位偏差 {error_mm:.2f} mm，"
                                       f"超过 {MAX_CALIBRATION_ERROR_MM:g} mm。")
                sample.update(errors)
                validation.append(sample)
            else:
                self.require_close(sample["joint_positions_rad_or_m"], reference, self.arm, 0.005,
                                   "未能重复到达初始关节位置")
                error = board_point_error(np.asarray(anchor["T_camera_board"]), camera)
                motion = relative_motion_errors(anchor, fk, camera)
                self.get_logger().info(f"回初始位置复查点 {index}，{motion.rotation_report()}，{motion.distance_report()}，"
                                       f"棋盘角点最大偏移 {error * 1000:.2f} mm。")
                if error > MAX_REPEAT_ERROR_M:
                    raise RuntimeError(f"返回初始关节位置后棋盘偏移 {error * 1000:.2f} mm，"
                                       "请检查棋盘安装、关节零点及重复定位。")
                checks.append({"index": index, "max_board_point_error_mm": error * 1000})

        if calibration is not None:
            for method, error in calibration.get("refinement_errors", {}).items():
                self.get_logger().warning(f"未得到 {method} 的联合优化结果。{error}")
            for method in calibration["methods"]:
                if "training_reprojection_rmse_px" not in method:
                    continue
                comparison = [
                    {"index": sample["index"], **validation_errors(
                        method, np.asarray(sample["T_base_ee"]), np.asarray(sample["T_camera_board"]))}
                    for sample in validation
                ]
                worst = max(comparison, key=lambda sample: sample["max_board_point_error_mm"])
                method["validation_samples"] = comparison
                method["validation_max_board_point_error_mm"] = worst["max_board_point_error_mm"]
                method["validation_max_board_point_error_sample_index"] = worst["index"]
                self.get_logger().info(f"{method['method']} 训练重投影 RMSE {method['training_reprojection_rmse_px']:.3f} px，"
                                       f"独立验收角点最大偏差 {worst['max_board_point_error_mm']:.2f} mm"
                                       f"（点 {worst['index']}）。")
            translation_worst = max(validation, key=lambda sample: sample["board_translation_error_mm"])
            rotation_worst = max(validation, key=lambda sample: sample["board_rotation_error_deg"])
            corner_worst = max(validation, key=lambda sample: sample["max_board_point_error_mm"])
            maximum = corner_worst["max_board_point_error_mm"]
            data = {
                "arm": self.args.arm, "base_frame": self.base, "end_effector_frame": self.tip,
                "camera_frame": anchor["camera_frame"], "head_joint_rad": reference["head_joint"],
                "pattern_inner_corners": list(PATTERN), "square_size_m": SQUARE_M,
                "samples": samples, "reference_checks": checks, "validation_samples": validation,
                "validation_max_board_translation_error_mm": translation_worst["board_translation_error_mm"],
                "validation_max_board_translation_error_sample_index": translation_worst["index"],
                "validation_max_board_rotation_error_deg": rotation_worst["board_rotation_error_deg"],
                "validation_max_board_rotation_error_sample_index": rotation_worst["index"],
                "validation_max_board_point_error_mm": maximum,
                "validation_max_board_point_error_sample_index": corner_worst["index"],
                "validation_limit_mm": MAX_CALIBRATION_ERROR_MM,
                "calibration": calibration,
            }
            output = self.save(data)
            best = calibration["best"]
            self.get_logger().info(f"{best['method']} 训练最大误差，"
                                   f"原点 {best['board_translation_max_mm']:.2f} mm（点 {best['board_translation_max_sample_index']}），"
                                   f"姿态 {best['board_rotation_max_deg']:.2f}°（点 {best['board_rotation_max_sample_index']}），"
                                   f"角点 {best['max_board_point_error_mm']:.2f} mm（点 {best['max_board_point_error_sample_index']}）。")
            self.get_logger().info(f"独立验收最大误差，原点 {translation_worst['board_translation_error_mm']:.2f} mm"
                                   f"（点 {translation_worst['index']}），姿态 {rotation_worst['board_rotation_error_deg']:.2f}°"
                                   f"（点 {rotation_worst['index']}），角点 {maximum:.2f} mm（点 {corner_worst['index']}），"
                                   f"上限 {MAX_CALIBRATION_ERROR_MM:g} mm。已保存到 {output}。")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--arm", choices=("left", "right"), required=True)
    parser.add_argument("--mode", choices=("sim", "real"), default="sim")
    parser.add_argument("--start-camera", action="store_true",
                        help="实机模式下用 pyrealsense2 直接打开 USB 相机")
    preview = parser.add_mutually_exclusive_group()
    preview.add_argument("--preview", action="store_true", help="在实时识别窗口按回车确认开始")
    preview.add_argument("--no-preview", action="store_true", help="无图形环境下关闭预览")
    parser.add_argument("--joint-topic", default="/g01/joint_states")
    parser.add_argument("--image-topic", default="/camera/camera/color/image_raw")
    parser.add_argument("--info-topic", default="/camera/camera/color/camera_info")
    parser.add_argument("--translation-m", type=float, default=TRANSLATION_M,
                        help="相机横向 X/Y 单侧平移幅度（米，默认 %(default)s）")
    parser.add_argument("--depth-translation-m", type=float, default=DEPTH_TRANSLATION_M,
                        help="相机光轴 Z 单侧平移幅度（米，默认 %(default)s）")
    parser.add_argument("--rotation-deg", type=float, default=ROTATION_DEG,
                        help="末端绕单轴旋转的单侧幅度（度，默认 %(default)s）")
    parser.add_argument("--max-joint-travel-deg", type=float, default=MAX_JOINT_TRAVEL_DEG,
                        help="每段轨迹中单个关节累计转动角度上限（度，默认 %(default)s）")
    parser.add_argument("--max-detour-deg", type=float, default=MAX_DETOUR_DEG,
                        help="每段轨迹在关节空间中比起终点直线多走的长度上限（度，默认 %(default)s）")
    parser.add_argument("--speed", type=float, default=SPEED_SCALE,
                        help="关节速度和加速度上限的比例（默认 %(default)s）")
    parser.add_argument("--settle", type=float, default=SETTLE_SEC,
                        help="停车后开始检查相机稳定性前的等待时间（秒，默认 %(default)s）")
    parser.add_argument("--capture-timeout", type=float, default=CAPTURE_TIMEOUT_SEC,
                        help="单点采样总超时（秒，含停车后的等待，默认 %(default)s）")
    parser.add_argument("--max-skew", type=float, default=MAX_SAMPLE_SKEW_SEC,
                        help="图像与每侧关节反馈的最大时间差（秒，默认 %(default)s）")
    parser.add_argument("--max-reprojection", type=float, default=MAX_REPROJECTION_PX,
                        help="最大重投影 RMSE（像素，默认 %(default)s）")
    parser.add_argument("--min-samples", type=int, default=MIN_SAMPLES,
                        help="参与求解的最少有效位姿数（含初始点，默认 %(default)s）")
    parser.add_argument("--output", type=Path)
    args, ros_args = parser.parse_known_args()
    if ros_args and ros_args[0] != "--ros-args":
        parser.error(f"未知参数 {' '.join(ros_args)}")
    if args.start_camera and args.mode != "real":
        parser.error("--start-camera 仅用于 --mode real")
    if args.preview and args.mode != "real":
        parser.error("--preview 仅用于 --mode real")
    for name in ("translation_m", "depth_translation_m", "rotation_deg", "max_joint_travel_deg", "max_detour_deg", "speed", "settle",
                 "capture_timeout", "max_skew", "max_reprojection"):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            parser.error(f"--{name.replace('_', '-')} 必须为正数")
    max_samples = 1 + len(POSITION_OFFSETS) + len(ORIENTATION_OFFSETS)
    if args.speed > 1 or not 5 <= args.min_samples <= max_samples:
        parser.error(f"--speed 须在 (0, 1]，--min-samples 须在 [5, {max_samples}]")
    if args.capture_timeout <= args.settle:
        parser.error("--capture-timeout 必须大于 --settle")

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = Calibration(args)
        node.run()
        return 0
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, ValueError, OSError, ImportError) as error:
        print(f"标定流程停止：{error}", flush=True)
        return 1
    finally:
        try:
            if node is not None:
                node.vision_worker.shutdown()
                if node.camera is not None:
                    node.camera.close()
        finally:
            if node is not None:
                if node.preview_window is not None:
                    node.camera.cv.destroyAllWindows()
                node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
