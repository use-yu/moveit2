# 测试箱子姿态：
# ros2 run tf2_ros tf2_echo moveit_base_link aruco_33
# [moveit_base_link] 标签 33 xyz (m) (0.6488, 0.0067, 0.7318)，
# 箱中心 xyz (m) (0.8303, 0.0077, 0.7340)，
# 箱体四元数 xyzw (-0.4970, 0.4978, 0.4997, -0.5054)

# [moveit_base_link] 标签 33 xyz (m) (0.5158, -0.0323, 0.6835)，箱中心 xyz (m) (0.6939, -0.0314, 0.6486)，箱体四元数 xyzw (-0.4437, 0.4428, 0.5487, -0.5532)
# [SJ] 标签 33 xyz (m) (0.6118, -0.0323, 0.4295)，箱中心 xyz (m) (0.7899, -0.0314, 0.3946)，箱体四元数 xyzw (-0.4437, 0.4428, 0.5487, -0.5532)
# [YB] 标签 33 xyz (m) (-0.6436, -0.0658, 0.0850)，箱中心 xyz (m) (-0.8251, -0.0593, 0.0859)，箱体四元数 xyzw (-0.0063, -0.7089, 0.0034, -0.7053)
# head 0.75

#!/usr/bin/env python3
"""
ros2 run pkg_driver_control_v2 chest_board_node

Detect a box, publish grasp TFs, and plan a staged dual-arm pick with MoveIt."""

import argparse
import bisect
from collections.abc import Mapping, Sequence
from copy import deepcopy
import json
import math
from math import ceil, isfinite
from pathlib import Path
from queue import Empty, SimpleQueue
import random
import re
import sys
from threading import Thread
import time
from time import monotonic

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, TransformStamped, Twist, Vector3
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    CollisionObject, Constraints, JointConstraint, MoveItErrorCodes, PlanningScene,
    RobotState, RobotTrajectory,
)
from moveit_msgs.srv import (
    ApplyPlanningScene, GetCartesianPath, GetPositionFK, GetPositionIK,
    GetStateValidity,
)
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from scipy.interpolate import CubicHermiteSpline, PchipInterpolator
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float32, Float64MultiArray
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import JointTrajectoryPoint


CAMERA_FRAME = "camera_color_optical_frame"  # aruco.py 发布的标签位姿以这个相机光学系为参考。
HEAD_LINK = "head"  # MoveIt 模型中用来计算头部位姿的连杆。
HEAD_JOINT = "head_joint"  # 控制相机安装部位转动的关节名。
SCENE_FRAME = "moveit_base_link"  # 箱体碰撞物体和抓取 TF 统一以这个坐标系为参考。
TARGET_FRAMES = (SCENE_FRAME, "SJ", "YB")  # 输出诊断时还会计算升降 SJ 和腰部 YB 坐标系下的位姿。
# --sim：固定视觉结果，坐标均位于 moveit_base_link。
SIM_MARKER_XYZ = (0.5397, -0.0025, 0.7278)  # 仿真中标签中心在场景坐标系里的固定位置，单位为米。
SIM_BOX_XYZ = (0.7208, 0.0063, 0.7375)  # 仿真中箱体中心在场景坐标系里的固定位置。
SIM_BOX_XYZW = (-0.5173, 0.4981, 0.4773, -0.5064)  # 仿真箱体的固定姿态，四元数顺序为 xyzw。
BOX_ID = "aruco_box"  # 箱体在 MoveIt 规划场景中的对象标识。
BOX_TABLE_ID = "aruco_box_table"  # 桌子在 MoveIt 规划场景中的独立对象标识。
REAR_WALL_ID = "rear_wall"  # 手动添加的后墙在规划场景中的对象标识。
REAR_WALL_SIZE_M = (0.10, 3.0, 2.5)  # 后墙的厚度、宽度和高度，单位为米。
REAR_WALL_CLEARANCE_M = 0.5  # 后墙近面到机器人基座的预设距离。
TF_PUBLISH_PERIOD_SEC = 0.1  # 间隔 0.1 秒重发一次当前缓存的 TF。
#箱子尺寸
BOX_SIZE_M = (0.593, 0.312, 0.395)  # 箱体局部 X、Y、Z 三轴的尺寸，单位为米。
# 桌子沿箱体局部 X 取箱体尺寸的三倍，另外两轴沿用箱体尺寸。
BOX_TABLE_SIZE_M = (3 * BOX_SIZE_M[0], BOX_SIZE_M[1], BOX_SIZE_M[2])
# 抓取点相对箱体局部 ±X 和 +Y 边缘的外偏移。
LEFT_GRASP_X_OUTSIDE_M = 0.035  # 左侧抓取点距离箱体局部负 X 边缘的额外距离。
RIGHT_GRASP_X_OUTSIDE_M = 0.035  # 右侧抓取点距离箱体局部正 X 边缘的额外距离。
LEFT_GRASP_Y_OUTSIDE_M = 0.033  # 左侧抓取点沿箱体局部正 Y 边缘向外的距离。
RIGHT_GRASP_Y_OUTSIDE_M = 0.043  # 右侧抓取点沿箱体局部正 Y 边缘向外的距离。
# 抓取点相对箱体局部 Z 中心的偏移。
LEFT_GRASP_Z_OFFSET_M = -0.025  # 左侧抓取点相对箱体中心的局部 Z 偏移。
RIGHT_GRASP_Z_OFFSET_M = -0.029  # 右侧抓取点相对箱体中心的局部 Z 偏移。
# 抓取姿态从箱体姿态出发，先绕局部 Y 轴转 180°，再绕旋转后的局部 Z 轴转指定角度。
GRASP_OFFSETS = (  # 将两侧偏移和末端姿态参数整理成配置表。
    (  # 第一条配置描述左臂对应的抓取点。
        # 左抓取点用负 X 一侧，并采用左臂的 X、Y 外偏量。
        "l_box_grasp", -1, LEFT_GRASP_X_OUTSIDE_M, LEFT_GRASP_Y_OUTSIDE_M,
        LEFT_GRASP_Z_OFFSET_M, 225.0,  # 左抓取点采用左臂 Z 偏移和局部 Z 转角 225°。
    ),  # 左侧参数到此结束。
    (  # 第二条配置描述右臂对应的抓取点。
        # 右抓取点用正 X 一侧，并采用右臂的 X、Y 外偏量。
        "r_box_grasp", 1, RIGHT_GRASP_X_OUTSIDE_M, RIGHT_GRASP_Y_OUTSIDE_M,
        RIGHT_GRASP_Z_OFFSET_M, 135.0,  # 右抓取点采用右臂 Z 偏移和局部 Z 转角 135°。
    ),  # 右侧参数到此结束。
)  # 两条配置随后由 BoxNode 展开成预设抓取位姿。
ARMS = (  # 将规划组、末端连杆、抓取 TF、箱体侧边符号对应起来。
    ("left_arm", "l_tool", "l_box_grasp", -1),  # 左臂使用 l_tool，对应箱体局部负 X 一侧。
    ("right_arm", "r_tool", "r_box_grasp", 1),  # 右臂使用 r_tool，对应箱体局部正 X 一侧。
)  # 两臂配置供识别和后续规划共同使用。
# 从末端名称的首字母得到基座名，建立抓取点到手臂基座的映射。
GRASP_BASE_FRAMES = {frame: f"{link[0]}_base_link" for _, link, frame, _ in ARMS}
# 先生成左臂的六个关节名，再生成右臂的六个。
ARM_JOINTS = tuple(f"{side}_arm_joint{i}" for side in "lr" for i in range(1, 7))
TORSO_JOINTS = ("body_joint1", "body_joint2")  # 识别前允许移动的躯干关节是升降和腰部。
# 这是代码实际使用的识别目标，升降为 0 m、腰部为 0°。
BOX_RECOGNITION_TORSO_TARGET = {"body_joint1": 0.0, "body_joint2": math.radians(0.0)}
BOX_RECOGNITION_SETTLE_SEC = 1.0  # 到位后继续处理 ROS 回调并等待 1 秒。
# 读取状态时除双臂外，还要求底盘、躯干和头部关节。
BODY_JOINTS = ("base_joint1", "base_joint2", "body_joint1", "body_joint2", "head_joint")
LINEAR_JOINTS = ("base_joint1", "body_joint1")  # 这两个是以米表示位置的移动关节，用来选取对应的容差。
# Shared parameters copied from grasp_actor.py input 7.
PLAN_FRAME = "r_base_link"
PLANNER_ID = "RRTConnect"
PLAN_TIME_SEC = 10.0
#ik
IK_TIMEOUT_SEC = 0.005
SVC_COMPUTE_IK = "compute_ik"
SVC_CARTESIAN_PATH = "compute_cartesian_path"
UNLOAD_PLACE_JOINT_SPEED = 0.3
UNLOAD_PLACE_POSITION_TOLERANCE = 0.001
UNLOAD_PLACE_ORIENTATION_TOLERANCE = math.radians(0.1)
UNLOAD_PLACE_ARM_IK_ATTEMPTS = 200
UNLOAD_PLACE_ARM_IK_MAX_SOLUTIONS = 20
UNLOAD_PLACE_BODY_IK_ATTEMPTS = 200
UNLOAD_PLACE_BODY_IK_MAX_SOLUTIONS = 20
UNLOAD_PLACE_RIGHT_IK_ATTEMPTS_PER_BODY = 40
UNLOAD_PLACE_RIGHT_IK_MAX_SOLUTIONS_PER_BODY = 10
UNLOAD_PLACE_MAX_PAIR_PLANS = 200
UNLOAD_PLACE_IK_PERTURB = math.pi
UNLOAD_PLACE_IK_RANDOM_SEED = 20260724
BODY_JOINT1_LIMITS = (0.0, 0.19)
BODY_JOINT2_LIMITS = (0.0, 1.0)
ARM_JOINT_LIMITS_BY_INDEX = {
    1: (-3.14, 3.8),
    2: (-3.14, 3.14),
    3: (-2.79, 2.79),
    4: (-3.14, 3.14),
    5: (-3.14, 3.14),
    6: (-3.14, 3.14),
}
UNLOAD_PLACE_CARTESIAN_SPEED = 0.3
UNLOAD_SYNC_SAMPLE_PERIOD = 0.01
UNLOAD_PLACE_SELF_COLLISION_SAMPLE_PERIOD = 0.02
CART_EEF_STEP = 0.005
CART_MIN_FRACTION = 0.99
CART_JUMP_THRESHOLD = 2.0
CART_REVOLUTE_JUMP_THRESHOLD = 0.2
CART_PRISMATIC_JUMP_THRESHOLD = 0.02
JOINT_STATES_TOPIC = "/g01/joint_states"  # 与 comm.py 发布汇总关节状态的话题对应。
PREGRASP_OUTSIDE_M = 0.15
LIFT_M = 0.15
CLAW_TOPIC = "/driver_control/claw"
CLAW_OPEN = -45.0
CLAW_CLOSED = 12.0
CLAW_SETTLE_SEC = 1.0
MOBILE_SPEED_TOPIC = "/mobile_set_speed"
MOBILE_SPEED_Y_MPS = -0.05
MOBILE_SPEED_DURATION_SEC = 6
MOBILE_SPEED_RATE_HZ = 10
TRANSFER_REFERENCE_TAG_XZ_M = (0.5407, 0.7426)
# REFERENCE_RETRACT_M = 0.43
REFERENCE_RETRACT_M = 0.43
REFERENCE_LOWER_M = 0.342
POST_RELEASE_LOWER_M = 0.03
SPREAD_M = 0.10
RETREAT_CARTESIAN_SPEED = 0.6
RETREAT_LABEL = "双臂后退"
LOWER_LABEL = "双臂下降"
BOX_TRANSFER_CARTESIAN_SPEEDS = {
    RETREAT_LABEL: RETREAT_CARTESIAN_SPEED,
    LOWER_LABEL: 0.5,
}
CARTESIAN_STEP_M = CART_EEF_STEP
COLLISION_CHECK_STEP_RAD = 0.025
COLLISION_CHECK_STEP_M = 0.005
SYNC_TRANSLATION_TOLERANCE_M = 0.01
MOVEIT_START_TOLERANCE = 0.01  # 运动前用这个数值检查关节反馈与计划起点的差距。
FOLLOWER_JOINT_STEP_RAD = 0.12
CONTROLLER_PERIOD_SEC = 0.01
# Conservative velocity and acceleration caps from the G01 joint limits.
ARM_PATH_LIMIT = 3.14
TORSO_PATH_LIMITS = {
    "body_joint1": 0.1,
    "body_joint2": 0.3,
}
# 箱体局部 X、Y、Z 的单侧保护量。
PADDING_PER_SIDE_M = (0.02, 0.08, 0.02)  # 每个轴的碰撞盒会在两侧各增加一次对应保护量。
# 用于把标签姿态转换为箱体姿态。
BOX_RPY_DEG = (-1.6, -0.5, 0.0)  # 箱体相对识别到的二维码，绕局部 X、Y、Z 轴旋转（度）
# 二维码位于 X 中线，距箱体 +Y 边缘 6.15 cm、+Z 边缘 0 cm。
# 由贴标位置和箱尺寸算出标签原点到箱体中心的平移。
MARKER_TO_CENTER_M = (0.0, 0.0615 - BOX_SIZE_M[1] / 2, -BOX_SIZE_M[2] / 2)
# 搬运距离基准按旧贴标位置标定，距 +Y 边缘 18.7 cm、+Z 边缘 1.6 cm。
TRANSFER_REFERENCE_MARKER_TO_CENTER_M = (0.0, 0.187 - BOX_SIZE_M[1] / 2, 0.016 - BOX_SIZE_M[2] / 2)
TIMEOUT_SEC = 3.0  # 读话题或等待指定 ROS 接口时使用的通用超时。
MARKER_SAMPLE_COUNT = 10  # 识别一次箱体需要汇总同一目标标签的 10 条有效观测。
GREEN = "\033[32m"  # 终端 ANSI 颜色控制码，将提示文字切换成绿色。
RESET = "\033[0m"  # 输出完彩色提示后恢复终端默认颜色。


def make_pose(position, rotation):  # 把数值位置和 SciPy 旋转对象转成 ROS Pose。
    x, y, z = map(float, position)  # 取出三个位置分量并转为普通浮点数。
    qx, qy, qz, qw = rotation.as_quat().tolist()  # 将姿态取为 ROS 四元数使用的 xyzw 顺序。
    # 将位置和姿态装进同一条位姿消息。
    return Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(x=qx, y=qy, z=qz, w=qw))


def position_xyz(pose):  # 从 Pose 提取可用于向量计算的三维位置。
    p = pose.position  # 取出 ROS 消息中的位置字段。
    return np.array((p.x, p.y, p.z))  # 按 x、y、z 顺序构造成 NumPy 向量。


def pose_rotation(pose):  # 从 Pose 提取适合做旋转运算的对象。
    q = pose.orientation  # 取出消息中的四元数字段。
    return Rotation.from_quat((q.x, q.y, q.z, q.w))  # 用 xyzw 四元数创建 SciPy Rotation。


def pose_matrix(pose):  # 将 ROS Pose 转成可以连乘的 4×4 齐次矩阵。
    matrix = np.eye(4)  # 先创建单位矩阵，保留末行的齐次坐标形式。
    matrix[:3, :3] = pose_rotation(pose).as_matrix()  # 左上角 3×3 填旋转。
    matrix[:3, 3] = position_xyz(pose)  # 右侧列向量的前三格填平移。
    return matrix  # 返回同时包含旋转和平移的矩阵。


def load_extrinsics(arm, base_frame):  # 读取某一侧的手眼标定和当时的头部角度。
    path = Path(__file__).with_name(f"g01_handeye_{arm}.json")  # 用脚本所在目录查找该侧的标定 JSON。
    try:  # 集中处理读文件、取字段和转换数值时的错误。
        result = json.loads(path.read_text(encoding="utf-8"))  # 用 UTF-8 读取并解析 JSON 内容。
        # 取标定选中的 T_base_camera，表示从相机系到该侧基座系的变换。
        transform = np.asarray(result["calibration"]["best"]["T_base_camera"], dtype=float)
        head_angle = float(result["head_joint_rad"])  # 取保存外参时的头部转角，单位为弧度。
    # 捕获文件缺失、字段缺失或数值不合法等错误。
    except (OSError, KeyError, TypeError, ValueError) as error:
        # 将标定文件路径和原始错误一起交给调用方。
        raise RuntimeError(f"无法从 {path} 读取完整的手眼标定结果：{error}") from error

    # 检查文件标注的手臂侧别和基座名称是否符合当前请求。
    if (result.get("arm") != arm or result.get("base_frame") != base_frame
            # 相机坐标系名称也必须和 aruco.py 发布的协议一致。
            or result.get("camera_frame") != CAMERA_FRAME):
        # 坐标系不符时停止，避免把外参套到另一条坐标链上。
        raise RuntimeError(f"{path} 的坐标系应为 {CAMERA_FRAME} → {base_frame}。")
    if (transform.shape != (4, 4) or not np.isfinite(transform).all()  # 确认矩阵为 4×4，且内部均为有限数。
            # 再检查齐次矩阵末行和标定时的头部角度。
            or not np.allclose(transform[3], [0, 0, 0, 1]) or not isfinite(head_angle)):
        raise RuntimeError(f"{path} 的外参矩阵或头部关节角度无效。")  # 对不合法的矩阵或头部角度报告错误。
    rotation = transform[:3, :3]  # 提取外参矩阵中表示旋转的部分。
    # 检查旋转矩阵的正交性与行列式，排除失真或反射。
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(rotation), 1):
        raise RuntimeError(f"{path} 的外参旋转矩阵无效。")  # 外参旋转不合格时拒绝继续计算。
    return transform, head_angle  # 返回相机到基座的变换与配套的标定头部角度。


def shifted_pose(pose, offset):  # 给一个位姿加上已转换到参考坐标系的平移。
    shifted = deepcopy(pose)  # 复制整个消息，以免后续修改原来的箱体姿态。
    x, y, z = (position_xyz(pose) + offset).tolist()  # 将向量偏移量加到原始位置上。
    shifted.position = Point(x=x, y=y, z=z)  # 把算出的新位置写入副本。
    return shifted  # 返回位置更新、姿态保持原样的位姿。


def robot_state(joints):  # 把关节名到位置值的字典装成 MoveIt 请求使用的机器人状态。
    return RobotState(  # 构建 MoveIt RobotState 消息。
        is_diff=True,  # 将此状态标记为一次差量更新。
        # 按字典遍历顺序填入一一对应的关节名和位置值。
        joint_state=JointState(name=list(joints), position=list(joints.values())),
    )  # 返回封装完毕的机器人状态。


def point_time_ns(point):  # 取轨迹点相对起点的时间并统一换算为纳秒。
    # 将秒乘十亿，再加上纳秒部分。
    return point.time_from_start.sec * 1_000_000_000 + point.time_from_start.nanosec


def trajectory_state(start, trajectory, point_index):  # 根据指定的轨迹点更新一份起始关节状态。
    joints = trajectory.joint_trajectory  # 取出轨迹的关节名称与路径点数据。
    # 用该轨迹点覆盖涉及的关节，其余关节仍用传入的状态。
    return {**start, **dict(zip(joints.joint_names, joints.points[point_index].positions))}


def scale_joint_trajectory_speed(trajectory, speed_scale):
    for point in trajectory.joint_trajectory.points:
        elapsed_ns = round(point_time_ns(point) / speed_scale)
        sec, nanosec = divmod(elapsed_ns, 1_000_000_000)
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)
        point.velocities = [value * speed_scale for value in point.velocities]
        point.accelerations = [value * speed_scale ** 2 for value in point.accelerations]


def reverse_joint_trajectory(trajectory):
    result = deepcopy(trajectory)
    points = result.joint_trajectory.points
    end_ns = point_time_ns(points[-1])
    points.reverse()
    for point in points:
        sec, nanosec = divmod(end_ns - point_time_ns(point), 1_000_000_000)
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)
        point.velocities = [-value for value in point.velocities]
    return result


def collision_step_sizes(names):  # 根据每个关节的运动类型选择碰撞检查的插值间隔。
    return np.array([  # 构造与轨迹关节顺序一致的 NumPy 向量。
        # 移动关节用米作为间隔，旋转关节用弧度。
        COLLISION_CHECK_STEP_M if name in LINEAR_JOINTS else COLLISION_CHECK_STEP_RAD
        for name in names  # 为轨迹包含的每个关节分别选取间隔。
    ])  # 返回后面用于计算采样数量的间隔数组。


def time_shared_body_path(times, positions, speed_scale=UNLOAD_PLACE_CARTESIAN_SPEED):
    """Fit a smooth joint path and time it for the G01 10 ms torso controllers."""
    names = TORSO_JOINTS + ARM_JOINTS
    times = np.asarray(times, dtype=float)
    positions = np.asarray(positions, dtype=float)
    slopes = PchipInterpolator(times, positions).derivative()(times)
    slopes[[0, -1]] = 0.0
    path = CubicHermiteSpline(times, positions, slopes)

    # Cubic velocity extrema occur at each span boundary or where acceleration is zero.
    a, b, c, _ = path.c
    span = np.diff(times)[:, None]
    extrema = np.divide(-b, 3 * a, out=np.zeros_like(a), where=a != 0)
    extrema = np.clip(extrema, 0.0, span)
    velocity = np.maximum.reduce([
        np.abs(c),
        np.abs((3 * a * span + 2 * b) * span + c),
        np.abs((3 * a * extrema + 2 * b) * extrema + c),
    ])
    acceleration = np.maximum(np.abs(2 * b), np.abs(6 * a * span + 2 * b))
    limits = speed_scale * np.array([TORSO_PATH_LIMITS.get(name, ARM_PATH_LIMIT) for name in names])
    scale = max(1.0, float(np.max(velocity / limits)), float(np.sqrt(np.max(acceleration / limits))))
    sample_count = ceil(times[-1] * scale / CONTROLLER_PERIOD_SEC)
    trajectory = RobotTrajectory()
    trajectory.joint_trajectory.header.frame_id = SCENE_FRAME
    trajectory.joint_trajectory.joint_names = list(names)
    # Positions only: the synchronized samples are also used by the standard arm controllers.
    samples = path(np.linspace(0.0, times[-1], sample_count + 1))
    period_ns = round(CONTROLLER_PERIOD_SEC * 1_000_000_000)
    for index, values in enumerate(samples):
        sec, nanosec = divmod(index * period_ns, 1_000_000_000)
        trajectory.joint_trajectory.points.append(JointTrajectoryPoint(
            positions=values.tolist(), time_from_start=Duration(sec=sec, nanosec=nanosec)
        ))
    return trajectory


def joint_distance_squared(
    candidate: dict[str, float],
    reference: dict[str, float],
    joint_names: Sequence[str],
) -> float:
    """用于按接近当前构型的程度排序 IK 解。"""
    return sum(
        (candidate[name] - reference[name]) ** 2
        for name in joint_names
    )


def spread_sorted_candidates(
    candidates: Sequence,
    max_count: int,
) -> list:
    """从已排序候选中均匀取样，兼顾近、中、远构型。"""
    candidates = list(candidates)
    max_count = max(0, int(max_count))
    if max_count == 0:
        return []
    if len(candidates) <= max_count:
        return candidates
    if max_count == 1:
        return [candidates[0]]
    last_index = len(candidates) - 1
    return [
        candidates[round(index * last_index / (max_count - 1))]
        for index in range(max_count)
    ]


def _clamp01(x: float) -> float:
    return max(0.0, min(1.0, float(x)))


def _moveit_error_name(val: int) -> str:
    # 只覆盖常见错误，其他按数值输出
    mapping = {
        MoveItErrorCodes.SUCCESS: "SUCCESS",
        MoveItErrorCodes.FAILURE: "FAILURE",
        MoveItErrorCodes.PLANNING_FAILED: "PLANNING_FAILED",
        MoveItErrorCodes.INVALID_MOTION_PLAN: "INVALID_MOTION_PLAN",
        MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE: "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE",
        MoveItErrorCodes.CONTROL_FAILED: "CONTROL_FAILED",
        MoveItErrorCodes.UNABLE_TO_AQUIRE_SENSOR_DATA: "UNABLE_TO_AQUIRE_SENSOR_DATA",
        MoveItErrorCodes.TIMED_OUT: "TIMED_OUT",
        MoveItErrorCodes.PREEMPTED: "PREEMPTED",
        MoveItErrorCodes.START_STATE_IN_COLLISION: "START_STATE_IN_COLLISION",
        MoveItErrorCodes.START_STATE_VIOLATES_PATH_CONSTRAINTS: "START_STATE_VIOLATES_PATH_CONSTRAINTS",
        MoveItErrorCodes.GOAL_IN_COLLISION: "GOAL_IN_COLLISION",
        MoveItErrorCodes.GOAL_VIOLATES_PATH_CONSTRAINTS: "GOAL_VIOLATES_PATH_CONSTRAINTS",
        MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED: "GOAL_CONSTRAINTS_VIOLATED",
        MoveItErrorCodes.INVALID_GROUP_NAME: "INVALID_GROUP_NAME",
        MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS: "INVALID_GOAL_CONSTRAINTS",
        MoveItErrorCodes.INVALID_ROBOT_STATE: "INVALID_ROBOT_STATE",
        MoveItErrorCodes.INVALID_LINK_NAME: "INVALID_LINK_NAME",
        MoveItErrorCodes.INVALID_OBJECT_NAME: "INVALID_OBJECT_NAME",
        MoveItErrorCodes.FRAME_TRANSFORM_FAILURE: "FRAME_TRANSFORM_FAILURE",
        MoveItErrorCodes.COLLISION_CHECKING_UNAVAILABLE: "COLLISION_CHECKING_UNAVAILABLE",
        MoveItErrorCodes.ROBOT_STATE_STALE: "ROBOT_STATE_STALE",
        MoveItErrorCodes.SENSOR_INFO_STALE: "SENSOR_INFO_STALE",
        MoveItErrorCodes.NO_IK_SOLUTION: "NO_IK_SOLUTION",
    }
    return mapping.get(int(val), f"UNKNOWN({int(val)})")


# 把目标关节字典转为 MoveIt 约束，识别位和抱箱规划都复用。
def make_joint_constraints(group: str, joints: dict[str, float]) -> Constraints:
    """关节目标（dict）→ MoveIt goal_constraints（每个关节一个 JointConstraint）。"""
    c = Constraints()  # 创建一组等待填充的目标约束。
    c.name = f"{group}_joint_goal"  # 用规划组名称生成可读的约束名。
    for name, pos in joints.items():  # 每个关节和值分别形成一项约束。
        jc = JointConstraint()  # 创建单个 JointConstraint。
        jc.joint_name = name  # 指明目标值对应的是哪一个关节。
        jc.position = pos  # 指定该关节的目标位置。
        jc.tolerance_above = jc.tolerance_below = 1e-5  # 在目标位置两侧设置同样大小的容差。
        jc.weight = 1.0  # 将目标约束的权重设为 1。
        c.joint_constraints.append(jc)  # 把这项约束添加到整组关节目标。
    return c  # 返回可以直接填入 MoveGroup 请求的完整约束。


def _trajectory_duration_seconds(point: JointTrajectoryPoint) -> float:
    return point.time_from_start.sec + point.time_from_start.nanosec * 1e-9


def _trajectory_positions_at_phase(
    trajectory: RobotTrajectory,
    phase: float,
) -> list[float]:
    """按归一化路径进度插值轨迹关节位置。"""
    points = trajectory.joint_trajectory.points
    if not points:
        raise ValueError("轨迹没有路径点")
    if len(points) == 1:
        return list(points[0].positions)

    times = [_trajectory_duration_seconds(point) for point in points]
    source_time = max(0.0, min(1.0, phase)) * times[-1]
    if source_time <= times[0]:
        return list(points[0].positions)
    if source_time >= times[-1]:
        return list(points[-1].positions)

    upper = bisect.bisect_right(times, source_time)
    lower = upper - 1
    span = times[upper] - times[lower]
    ratio = 0.0 if span <= 1e-12 else (source_time - times[lower]) / span
    return [
        start + ratio * (end - start)
        for start, end in zip(
            points[lower].positions,
            points[upper].positions,
        )
    ]


def merge_dual_arm_cartesian_trajectories(
    left: RobotTrajectory,
    right: RobotTrajectory,
) -> RobotTrajectory:
    """把左右臂 Cartesian 路径同步重采样为一条可一次执行的 dual_arm 轨迹。"""
    left_names = list(left.joint_trajectory.joint_names)
    right_names = list(right.joint_trajectory.joint_names)
    overlap = set(left_names).intersection(right_names)
    if overlap:
        raise ValueError(f"左右轨迹包含重复关节: {sorted(overlap)}")
    if not left.joint_trajectory.points or not right.joint_trajectory.points:
        raise ValueError("左右 Cartesian 轨迹不能为空")

    left_duration = _trajectory_duration_seconds(left.joint_trajectory.points[-1])
    right_duration = _trajectory_duration_seconds(right.joint_trajectory.points[-1])
    duration = max(left_duration, right_duration)
    if duration <= 0.0:
        raise ValueError(
            f"Cartesian 轨迹时长无效: left={left_duration}, right={right_duration}"
        )

    sample_count = max(
        1,
        int(math.ceil(duration / UNLOAD_SYNC_SAMPLE_PERIOD)),
    )
    merged = RobotTrajectory()
    merged.joint_trajectory.header.frame_id = SCENE_FRAME
    merged.joint_trajectory.joint_names = left_names + right_names

    for index in range(sample_count + 1):
        phase = index / sample_count
        timestamp = duration * phase
        point = JointTrajectoryPoint()
        point.positions = (
            _trajectory_positions_at_phase(left, phase)
            + _trajectory_positions_at_phase(right, phase)
        )
        point.time_from_start.sec = int(timestamp)
        point.time_from_start.nanosec = int(
            round((timestamp - int(timestamp)) * 1e9)
        )
        if point.time_from_start.nanosec >= 1_000_000_000:
            point.time_from_start.sec += 1
            point.time_from_start.nanosec -= 1_000_000_000
        merged.joint_trajectory.points.append(point)
    return merged


class BoxNode(Node):  # 抱箱 ROS 2 节点，集中管理识别、规划场景、TF 和执行入口。
    def __init__(self, sim=False):  # 建立节点所需的参数、缓存、客户端和发布者。
        super().__init__("aruco_box_obstacle")  # 注册节点名称 aruco_box_obstacle。
        self.sim = sim  # 保存当前是否使用仿真视觉。
        self.marker_id = self.declare_parameter("marker_id", 33).value  # 声明目标标签参数，默认为编号 33。
        if self.sim:  # 仿真分支会使用一组固定视觉数据。
            self.marker_id = 33  # 仿真数据对应标签 33，因此强制使用该编号。
            # 提示仿真跳过实机定位，但后续动作仍会请求 MoveIt。
            self.get_logger().info("--sim：使用标签 33 的固定视觉数据，跳过识别定位；运动仍由 MoveIt 执行")
        self.tag_frame = f"aruco_{self.marker_id}"  # 按选定标签 ID 生成可在 RViz 中查看的子坐标系名称。
        self.tf_broadcaster = TransformBroadcaster(self)  # 创建用于发送标签和抓取点位姿的 TF 广播器。
        self.frame_poses = {}  # 缓存等待广播的子坐标系位姿，初始为空。
        self.box_collision = None  # 缓存已提交给 MoveIt 的箱体碰撞对象。
        self.grasp_boxes = {}  # 缓存左右臂各自用来生成抓取点的箱体估计。
        # 根据实验校正角计算箱体相对标签的旋转。
        self.box_rotation_in_tag = Rotation.from_euler("XYZ", BOX_RPY_DEG, degrees=True)
        # 依据当前箱体旋转，将中心偏移表示到标签坐标系。
        self.box_center_in_tag = self.box_rotation_in_tag.apply(MARKER_TO_CENTER_M)
        edge_x = BOX_SIZE_M[0] / 2  # 取箱体 X 半长，便于从中心找到左右两侧边缘。
        edge_y = BOX_SIZE_M[1] / 2  # 取箱体 Y 半长，便于从中心找到正 Y 边缘。
        self.grasps_in_box = {  # 建立两侧抓取点在箱体局部坐标系里的位姿表。
            frame: (  # 每个条目的键是抓取 TF 名称，值由位置和旋转组成。
                # 用半长和外偏量计算抓取点距箱体中心的三轴位置。
                (side * (edge_x + x_outside), edge_y + y_outside, z_offset),
                # 按当前配置生成末端相对箱体的局部旋转。
                Rotation.from_euler("YZ", (180.0, z_rotation_deg), degrees=True),
            )  # 完成一个抓取点的位置和旋转组合。
            # 将左、右两条偏移配置各转换为一个抓取点条目。
            for frame, side, x_outside, y_outside, z_offset, z_rotation_deg in GRASP_OFFSETS
        }  # 至此得到可直接套到箱体位姿上的两个局部抓取位姿。
        # 定时调用 publish_tfs，使 RViz 能持续收到抓取坐标系。
        self.tf_timer = self.create_timer(TF_PUBLISH_PERIOD_SEC, self.publish_tfs)
        # 创建用于向 MoveIt 写入箱体、桌子等场景对象的客户端。
        self.scene_client = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        # 创建逆运动学客户端，供抱箱规划将末端目标转换成关节解。
        self.ik_client = self.create_client(GetPositionIK, "compute_ik")
        # 使用 MoveGroup 动作接口请求关节空间规划。
        self.plan_client = ActionClient(self, MoveGroup, "move_action")
        # 创建笛卡尔路径客户端，供后续规划末端直线。
        self.cartesian_client = self.create_client(GetCartesianPath, "compute_cartesian_path")
        # 创建状态检查客户端，供移动时验证场景碰撞。
        self.validity_client = self.create_client(GetStateValidity, "check_state_validity")
        # 创建正运动学客户端，查询头部、左臂和右臂基座位姿。
        self.fk_client = self.create_client(GetPositionFK, "compute_fk")
        # 创建轨迹执行客户端，识别位移动和抱箱时都使用它。
        self.execution_client = ActionClient(self, ExecuteTrajectory, "execute_trajectory")
        # 建立夹爪命令发布者，供后续动作控制夹爪。
        self.claw_publisher = self.create_publisher(Float32, CLAW_TOPIC, 10)
        # 建立底盘速度发布者，供放箱后的移动使用。
        self.mobile_speed_publisher = self.create_publisher(Twist, MOBILE_SPEED_TOPIC, 10)

    def read_marker(self):  # 在有限时间内收集当前目标标签的有效观测。
        """Aggregate fresh detections of the target marker."""
        samples = []  # 新建样本列表，每次识别从空列表开始。
        mismatched_frame = None  # 缓存收到过的错误坐标系，超时时可打印具体原因。

        def on_poses(msg):  # 每收到一条 /aruco_poses 消息就运行这个回调。
            nonlocal mismatched_frame  # 允许回调更新外层函数中的错误坐标系。
            if len(msg.data) % 8:  # 按协议，每个标签恰好占消息中的八个数。
                return  # 消息长度不完整时整条跳过。
            # 从第一个维度的标签读取相机坐标系，缺省时得到空串。
            source_frame = msg.layout.dim[0].label if msg.layout.dim else ""
            if source_frame != CAMERA_FRAME:  # 确认位姿表达在预期的彩色相机光学系。
                mismatched_frame = source_frame or "未标记"  # 记录错误坐标系名称，未填写时用可读的文字。
                return  # 错误参考系的数据不参加位姿汇总。
            # /aruco_poses packs [x, y, z, qx, qy, qz, qw, id] for each tag.
            for start in range(0, len(msg.data), 8):  # 每隔八个数取出一组标签数据。
                # 解包后前七个数是位置与姿态，第八个数是标签 ID。
                *pose, marker_id = msg.data[start:start + 8]
                # 同时筛选目标编号和有限的位姿分量。
                if marker_id != self.marker_id or not all(map(isfinite, pose)):
                    continue  # 这组无效时继续检查消息里的下一组。
                try:  # 单独捕获四元数转换错误。
                    rotation = Rotation.from_quat(pose[3:])  # 将后四个数按 xyzw 顺序转换成 SciPy 旋转对象。
                except ValueError:  # SciPy 无法接受这个四元数时走此分支。
                    continue  # 跳过该组，等待有效的目标观测。
                samples.append((pose[:3], rotation))  # 缓存目标标签的前三个位置分量和已解析的旋转。
                break  # 单条消息最多取该标签的一组结果。

        # 本次识别临时订阅视觉话题，并把队列深度设为 1。
        subscription = self.create_subscription(Float64MultiArray, "/aruco_poses", on_poses, 1)
        try:  # 保护临时订阅，保证结束采集后能注销。
            deadline = monotonic() + TIMEOUT_SEC  # 用单调时钟计算截止时刻，避免系统时间调整影响超时。
            while len(samples) < MARKER_SAMPLE_COUNT and rclpy.ok():  # 样本未满且节点仍运行时继续接收。
                remaining = deadline - monotonic()  # 算出本次还允许等待多长时间。
                if remaining <= 0:  # 剩余时间耗尽时结束采样。
                    break  # 跳出等待循环，进入后面的样本数量检查。
                # 处理一次 ROS 事件，让订阅回调有机会接收观测。
                rclpy.spin_once(self, timeout_sec=remaining)
        finally:  # 无论样本足够、等到超时还是出现异常，都做清理。
            self.destroy_subscription(subscription)  # 注销这次识别创建的临时订阅。

        if len(samples) < MARKER_SAMPLE_COUNT:  # 样本数不足时不给下游返回识别位姿。
            if mismatched_frame is not None:  # 如果曾收到错坐标系的消息，附上这一诊断。
                # 打印实际坐标系和要求的坐标系。
                self.get_logger().error(f"/aruco_poses 的坐标系为 {mismatched_frame}，要求 {CAMERA_FRAME}。")
            self.get_logger().error(  # 汇报本次样本不足的情况。
                # 指出缺少的是哪个目标标签的观测。
                f"/aruco_poses 中标签 {self.marker_id} 的有效位姿只收到 "
                f"{len(samples)}/{MARKER_SAMPLE_COUNT} 条"  # 同时打印实际收到条数与计划条数。
            )  # 输出完整的错误信息。
            return None  # 用 None 告知 add_box 停止当前识别流程。

        positions, rotations = zip(*samples)  # 将样本拆分为一组位置和一组旋转。
        position = np.median(positions, axis=0)  # 位置逐坐标取中位数，降低零星位置异常的影响。
        rotation = Rotation.concatenate(rotations).mean()  # 将所有旋转合成 Rotation 集合后取平均姿态。
        # 打印成功汇总的标签和样本数量。
        self.get_logger().info(f"已汇总标签 {self.marker_id} 的 {MARKER_SAMPLE_COUNT} 条有效位姿")
        return make_pose(position, rotation)  # 将汇总结果打包为相机系下的标签 Pose。

    # 已知标签在某个参考系的变换后，计算同一参考系里的标签和箱体 Pose。
    def marker_and_box(self, transform):
        tag_xyz = transform[:3, 3]  # 从变换的平移列取出标签中心位置。
        tag_rotation = Rotation.from_matrix(transform[:3, :3])  # 从左上角旋转矩阵取出标签姿态。
        # 先把局部中心偏移转到外部参考系，再加到标签位置。
        center = tag_xyz + tag_rotation.apply(self.box_center_in_tag)
        # 返回标签位姿和箱体位姿，箱体旋转由标签旋转再乘相对旋转得到。
        return make_pose(tag_xyz, tag_rotation), make_pose(center, tag_rotation * self.box_rotation_in_tag)

    # 变量 A_from_B 表示把 B 坐标系里的点转换到 A 坐标系，本函数将相机观测转换到机器人场景。
    def box_poses(self, camera_marker, joints):
        log = self.get_logger()  # 准备记录坐标系计算失败或头部角度校验的日志。
        # 列出要从 FK 查询的头部、左右臂基座、SJ 和 YB 连杆。
        links = [HEAD_LINK, *GRASP_BASE_FRAMES.values(), *TARGET_FRAMES[1:]]
        current = self.forward_poses(joints, links)  # 用实测关节位置求这些连杆在场景坐标系下的当前位姿。
        if current is None:  # FK 服务失败或连杆结果不完整时，停止转换。
            log.error("无法使用实测关节状态计算头部和双臂基座的 FK。")  # 提示在哪一组正运动学查询上失败。
            return None  # 向 add_box 返回无结果，现场物体保持原样。

        scene_from_head = pose_matrix(current[HEAD_LINK])  # 得到当前头部坐标到场景坐标的变换。
        # 得到标签坐标到相机坐标的变换，这是视觉节点的观测。
        camera_from_marker = pose_matrix(camera_marker)
        arm_poses = {}  # 保存各自手臂基座系下的标签与箱体位姿。
        scene_from_markers = {}  # 保存由两侧外参分别推算出的场景系标签变换。
        grasp_boxes = {}  # 保存将用于左右抓取目标的场景系箱体位姿。
        # 左右抓取点分别用对应手臂基座和外参计算。
        for grasp_frame, base_frame in GRASP_BASE_FRAMES.items():
            # 从基座连杆名判断应该加载哪一侧的标定文件。
            arm = "left" if base_frame == "l_base_link" else "right"
            try:  # 单独处理该侧标定文件不可用的情况。
                # 读取标定时相机到该臂基座的变换，以及当时的头部角度。
                calibrated_base_from_camera, calibrated_angle = load_extrinsics(arm, base_frame)
            except RuntimeError as error:  # 文件、字段、坐标系或矩阵校验失败时进入此分支。
                log.error(str(error))  # 打印标定文件检查失败的具体原因。
                return None  # 其中一侧外参无效就终止本次箱体转换。
            # 保持其他实测关节位置，仅把头部角度替换为标定值后再求一次 FK。
            calibrated = self.forward_poses({**joints, HEAD_JOINT: calibrated_angle}, [HEAD_LINK, base_frame])
            if calibrated is None:  # 若标定角度下的 FK 无法得到完整结果，就不能分离安装外参。
                # 打印是哪一侧基座、哪个标定头部角度无法求 FK。
                log.error(f"无法计算 {base_frame} 在标定头部角度 {calibrated_angle:.6f} rad 时的 FK。")
                return None  # 停止转换，等待后续可用结果。

            scene_from_base = pose_matrix(current[base_frame])  # 将该臂当前基座在场景系里的 Pose 转成矩阵。
            # 解 scene_from_base × base_from_head = scene_from_head，得到当前头部到基座的变换。
            base_from_head = np.linalg.solve(scene_from_base, scene_from_head)
            # 用标定时刻的 FK 做同样的相对变换，先传入基座到场景的变换矩阵作为方程系数。
            calibrated_base_from_head = np.linalg.solve(pose_matrix(calibrated[base_frame]),
                                                        # 右侧传入标定时头部在场景系中的矩阵，解得标定时头部到基座的变换。
                                                        pose_matrix(calibrated[HEAD_LINK]))
            # 从标定和当前的头部旋转求实际模型旋转差，单位为弧度。
            head_delta = Rotation.from_matrix(calibrated_base_from_head[:3, :3].T @ base_from_head[:3, :3]).magnitude()
            # 检查模型旋转差是否符合实测角度减去标定角度的绝对值。
            if abs(head_delta - abs(joints[HEAD_JOINT] - calibrated_angle)) > 1e-3:
                # 差异超限时指出 MoveIt 里的 head_joint 模型可能和实物不匹配。
                log.error(f"{base_frame} 的 FK 头部转角与实测关节角不一致，请检查 MoveIt 的 head_joint 模型。")
                return None  # 停止使用当前变换，避免生成错误的箱体位置。

            # 用标定时的头部变换消去基座这一层，求出相机到头部的固定安装变换。
            head_from_camera = np.linalg.solve(calibrated_base_from_head, calibrated_base_from_camera)
            # 依次把标签点从标签系转到相机系、头部系、该臂基座系。
            base_from_marker = base_from_head @ head_from_camera @ camera_from_marker
            # 计算该臂基座系下的标签和箱体位姿，供诊断输出。
            arm_poses[base_frame] = self.marker_and_box(base_from_marker)
            # 再用当前手臂基座变换，把标签转到场景系。
            scene_from_markers[base_frame] = scene_from_base @ base_from_marker
            # 取此侧估算的场景系箱体位姿，作为该侧抓取点的基准。
            grasp_boxes[grasp_frame] = self.marker_and_box(scene_from_markers[base_frame])[1]
            # 打印这次补偿用到的标定和实测角度，便于现场核对。
            log.info(f"{base_frame} 使用头部标定角 {calibrated_angle:.6f} rad，实测角 {joints[HEAD_JOINT]:.6f} rad。")

        # 保留单个场景碰撞箱和标签 TF，采用右臂标定结果。规划目标使用各臂自己的结果。
        scene_from_marker = scene_from_markers["r_base_link"]  # 单一场景碰撞模型选用右臂估算出的标签变换。
        # 汇总场景坐标系与两臂基座坐标系下的显示用位姿。
        poses = {SCENE_FRAME: self.marker_and_box(scene_from_marker), **arm_poses}
        for frame in TARGET_FRAMES[1:]:  # 另外遍历 SJ 和 YB，计算这两个坐标系下的结果。
            # 用场景中的连杆位姿消去场景坐标系，再求同一标签和箱体在该连杆系里的 Pose。
            poses[frame] = self.marker_and_box(np.linalg.solve(pose_matrix(current[frame]), scene_from_marker))
        return poses, grasp_boxes  # 返回诊断和场景用位姿，以及两侧单独的抓取箱体估计。

    def simulated_box_poses(self):  # 生成使用 --sim 时的一组固定场景位姿。
        box_rotation = Rotation.from_quat(SIM_BOX_XYZW)  # 将预设的箱体 xyzw 四元数转成旋转对象。
        # 未提供标签朝向，沿用箱体相对标签的标定关系反推。
        # 用箱体姿态乘箱体到标签相对旋转的逆，反推出标签的旋转。
        marker_rotation = box_rotation * self.box_rotation_in_tag.inv()
        return {SCENE_FRAME: (  # 仿真只在场景坐标系下提交一对位姿。
            make_pose(SIM_MARKER_XYZ, marker_rotation),  # 构造仿真标签位姿，位置来自固定样本。
            make_pose(SIM_BOX_XYZ, box_rotation),  # 构造由固定样本给定的仿真箱体位姿。
        )}  # 返回场景系下的标签和箱体。

    def add_box(self):  # 菜单 1 到位后获取箱体位姿并提交规划场景。
        # 先确认 MoveIt 已提供更新规划场景的服务。
        if not self.scene_client.wait_for_service(timeout_sec=TIMEOUT_SEC):
            # 记录无法把碰撞物体交给 MoveIt 的原因。
            self.get_logger().error("MoveIt 的 apply_planning_scene 服务不可用")
            return  # 服务不可用时结束本次识别。

        if self.sim:  # 根据启动参数选择仿真或实机视觉的数据源。
            poses = self.simulated_box_poses()  # 直接拿到仿真的固定标签和箱体位姿。
            # 两侧抓取点在仿真里共享同一个固定箱体位姿。
            grasp_boxes = {frame: poses[SCENE_FRAME][1] for frame in GRASP_BASE_FRAMES}
        else:  # 实机需要相机观测、关节反馈和手眼坐标换算。
            detection = self.read_marker()  # 从 aruco.py 的话题收集并汇总当前标签的位姿。
            if detection is None:  # 没有收齐有效视觉观测时停止。
                return  # 本次不继续读取关节或添加碰撞物体。
            joints = self.read_joints()  # 读取一条包含所有所需关节的当前反馈消息。
            if joints is None:  # 未收到完整反馈时没有足够数据执行坐标换算。
                return  # 让菜单循环继续，等待操作者下一次识别。
            result = self.box_poses(detection, joints)  # 结合视觉、当前关节和标定计算箱体及抓取基准。
            if result is None:  # 坐标换算失败时跳过本次场景更新。
                return  # 不输出未经确认的箱体位姿。
            poses, grasp_boxes = result  # 将换算结果分别解包为诊断位姿和两侧抓取基准。
        for frame, (marker_pose, pose) in poses.items():  # 逐个打印同一个目标在场景和各参考系下的位置。
            tag = marker_pose.position  # 取标签原点的位置。
            p = pose.position  # 取箱体中心的位置。
            q = pose.orientation  # 取为日志准备的箱体姿态四元数。
            print(  # 将一组参考系的识别信息组合为一条终端输出。
                f"{GREEN}[{frame}] 标签 {self.marker_id} xyz (m) "  # 显示本行坐标系和目标标签 ID。
                f"({tag.x:.4f}, {tag.y:.4f}, {tag.z:.4f})，"  # 输出该系下标签中心的三维坐标，单位为米。
                f"箱中心 xyz (m) ({p.x:.4f}, {p.y:.4f}, {p.z:.4f})，"  # 输出该系下箱体中心的三维坐标。
                # 输出箱体的 xyzw 四元数，再结束颜色高亮。
                f"箱体四元数 xyzw ({q.x:.4f}, {q.y:.4f}, {q.z:.4f}, {q.w:.4f}){RESET}"
            )  # 打印以上格式化内容。

        # 取场景坐标系下的标签与箱体位姿，并把两侧抓取基准一起交给建模函数。
        if self.apply_box(*poses[SCENE_FRAME], grasp_boxes):
            # 更新成功时显示已添加的两个碰撞对象。
            print(f"{GREEN}已更新箱体 {BOX_ID} 和桌子 {BOX_TABLE_ID}，发布 TF {SCENE_FRAME} → "
                  f"{', '.join(self.frame_poses)}{RESET}")  # 附上本次生成的所有子坐标系名称。

    def apply_box(self, marker_pose, box_pose, grasp_boxes):  # 创建箱体和桌子碰撞模型，同时计算抓取 TF。
        # 新建标识为 aruco_box 的添加或更新请求对象。
        collision = CollisionObject(id=BOX_ID, operation=CollisionObject.ADD)
        collision.header.frame_id = SCENE_FRAME  # 让碰撞模型以场景坐标系为参考。
        collision.pose = box_pose  # 将几何体的对象坐标系放在识别出的箱体位姿上。
        dimensions = [  # 按箱体三个轴分别构造带保护量的尺寸。
            # 一个轴的两侧都需要保护量，因此每项在实物尺寸上加两倍。
            round(size + 2 * padding, 3) for size, padding in zip(BOX_SIZE_M, PADDING_PER_SIDE_M)
        ]  # 得到用于碰撞检查的三个总尺寸。
        # 把带保护量的尺寸装入 BOX 几何体。
        collision.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=dimensions)]
        # 单位位姿让具体几何体和对象本身使用同一原点与方向。
        primitive_pose = make_pose((0.0, 0.0, 0.0), Rotation.identity())
        collision.primitive_poses = [primitive_pose]  # 让箱体几何体与碰撞对象的位姿对齐。

        # 为桌子创建另一条独立的场景对象记录。
        table = CollisionObject(id=BOX_TABLE_ID, operation=CollisionObject.ADD)
        table.header.frame_id = SCENE_FRAME  # 桌子也用场景坐标系表达。
        # 箱体局部 +Y 朝上，桌面与箱体不含保护量的底面贴合。
        # 按实物箱底和桌面贴合的条件，计算两个中心的局部 Y 间距。
        table_center_y = -(BOX_SIZE_M[1] + BOX_TABLE_SIZE_M[1]) / 2
        # 将局部偏移旋转到场景系，再从箱体中心移到桌子中心。
        table.pose = shifted_pose(box_pose, pose_rotation(box_pose).apply((0.0, table_center_y, 0.0)))
        # 为桌子填入预设的长方体尺寸。
        table.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(BOX_TABLE_SIZE_M))]
        table.primitive_poses = [primitive_pose]  # 让桌子几何体与桌子对象本身的坐标系对齐。

        if not self.apply_scene(collision, table):  # 一次提交箱体和桌子的碰撞场景差量。
            return False  # 提交失败时返回失败，后续不登记新的抓取 TF。
        self.box_collision = collision  # 确认提交成功后，缓存供抱箱阶段使用的箱体对象。
        self.grasp_boxes = grasp_boxes  # 保存各臂自己的箱体估计，供生成抓取点和预抓点。
        self.frame_poses = {self.tag_frame: marker_pose}  # 首先登记标签坐标系，后面再加入左右抓取坐标系。
        # 按抓取点名称取出它相对箱体的局部位置和旋转。
        for frame, (position, rotation) in self.grasps_in_box.items():
            center = position_xyz(grasp_boxes[frame])  # 取该侧估计出的箱体中心。
            box_rotation = pose_rotation(grasp_boxes[frame])  # 取该侧估计出的场景系箱体旋转。
            self.frame_poses[frame] = make_pose(  # 将抓取点的局部位姿转换为场景系并放进 TF 缓存。
                # 位置先旋转局部偏移再加中心，姿态按箱体旋转乘局部旋转。
                center + box_rotation.apply(position), box_rotation * rotation
            )  # 完成当前抓取点位姿的写入。
        self.publish_tfs()  # 识别后立即发一次 TF，之后由定时器重发。
        return True  # 向调用者确认碰撞模型和抓取 TF 已准备好。

    def publish_tfs(self):  # 将目前缓存的标签和抓取点作为动态 TF 发送。
        if not self.frame_poses:  # 尚未识别到有效箱体时，缓存可能为空。
            return  # 空缓存直接返回，避免发送空变换列表。
        stamp = self.get_clock().now().to_msg()  # 用 ROS 时钟取当前时间，供这批 TF 共用。
        transforms = []  # 准备收集所有即将广播的坐标变换。
        for frame, pose in self.frame_poses.items():  # 遍历缓存里的子坐标系及各自位姿。
            position = pose.position  # 取出子坐标系原点在场景系下的位置。
            # 建立 TransformStamped，并设置子坐标系名称。
            transform = TransformStamped(child_frame_id=frame)
            transform.header.frame_id = SCENE_FRAME  # 将父坐标系设置为 moveit_base_link。
            transform.header.stamp = stamp  # 给当前变换加上整批共用的时间戳。
            # 将 Pose 的位置复制到 TF 的平移字段。
            transform.transform.translation = Vector3(x=position.x, y=position.y, z=position.z)
            transform.transform.rotation = pose.orientation  # 将 Pose 的四元数复制到 TF 的旋转字段。
            transforms.append(transform)  # 将这一对父子坐标系关系加入待发布列表。
        self.tf_broadcaster.sendTransform(transforms)  # 将标签、左抓取点和右抓取点一起发给 TF 订阅者。

    def wait_result(self, future, label, timeout):  # 等待异步 ROS 请求完成，并在失败时打印原因。
        # 等待期间继续处理节点事件，直到收到结果或达到超时。
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():  # 到等待结束时检查请求是否已有结果。
            self.get_logger().error(f"{label}超时")  # 尚未完成时记录超时原因。
        elif future.exception() is not None:  # 已完成但 Future 带有异常时，检查错误分支。
            self.get_logger().error(f"{label}失败：{future.exception()}")  # 将请求标签和具体异常写入日志。
        else:  # 请求已完成且没有异常时取出结果。
            return future.result()  # 将响应交还给发起请求的函数。
        return None  # 请求超时或失败时统一返回 None。

    # 加载客户端后，用这个方法发送服务请求并等待。
    def call_service(self, client, request, timeout=TIMEOUT_SEC):
        if not client.wait_for_service(timeout_sec=TIMEOUT_SEC):  # 检查对应的服务是否已注册并可连接。
            self.get_logger().error(f"服务 {client.srv_name} 不可用")  # 在日志里打印不可用服务的名称。
            return None  # 服务缺失时不发送请求，直接交回失败。
        future = client.call_async(request)  # 异步提交请求，得到用来等待响应的 Future。
        # 调用上面的等待工具获得响应或失败结果。
        result = self.wait_result(future, client.srv_name, timeout)
        if not future.done():  # 超时返回时，异步请求可能还没有结束。
            future.cancel()  # 取消本地 Future，结束此次等待。
        return result  # 将服务响应或 None 转给调用者。

    def _spin_until(self, future, timeout):  # 将等待结果转换为是否成功的标记，供 MoveIt 动作调用。
        # 处理 Future 直至完成或到达传入的超时时间。
        result = self.wait_result(future, "MoveIt 服务响应", timeout)
        if not future.done():  # 检查本次等待返回后，Future 是否仍未完成。
            future.cancel()  # 取消本地还未完成的等待。
        return result is not None  # 有可用结果时返回 True。

    def read_joints(self):  # 临时订阅汇总关节反馈并读取一份完整的当前状态。
        required = ARM_JOINTS + BODY_JOINTS  # 所需反馈包含双臂十二轴和底盘、躯干、头部。
        joints = None  # 初始还没拿到能供转换使用的状态。

        def on_joints(msg):  # 每收到一条 JointState 消息便尝试解包。
            nonlocal joints  # 允许订阅回调将合格结果写到外层 joints 变量。
            # 将并行的关节名称与位置数组组成按名称查找的字典。
            positions = dict(zip(msg.name, msg.position))
            # 所有必需的关节值都必须存在且是有限数。
            if all(name in positions and isfinite(positions[name]) for name in required):
                joints = {name: positions[name] for name in required}  # 只保留本脚本要求的关节字段。

        subscription = self.create_subscription(  # 创建本次读取专用的临时订阅。
            # 指定关节反馈话题、回调及适合传感器数据的 QoS。
            JointState, JOINT_STATES_TOPIC, on_joints, qos_profile_sensor_data
        )  # 完成订阅注册，后面可以用此对象注销订阅。
        try:  # 保证读取结束时清理订阅。
            deadline = monotonic() + TIMEOUT_SEC  # 用单调时钟计算本次读取的截止时间。
            # 仍缺完整反馈且 ROS 未退出时，在剩余时间内等待。
            while joints is None and rclpy.ok() and (remaining := deadline - monotonic()) > 0:
                rclpy.spin_once(self, timeout_sec=remaining)  # 处理 ROS 事件，让 on_joints 有机会接收反馈。
        finally:  # 无论有没有收到状态，都执行订阅清理。
            self.destroy_subscription(subscription)  # 注销本次临时开的关节状态订阅。
        if joints is None:  # 超时或退出后仍缺一份完整状态时记录错误。
            # 给出缺少完整关节反馈的话题名称。
            self.get_logger().error(f"{JOINT_STATES_TOPIC} 没有完整的 G01 关节状态")
        return joints  # 返回完整关节字典或 None，供调用者判断。

    def _solve_ik(
        self,
        group: str,
        link: str,
        pose: Pose,
        seed: dict,
        avoid_collisions: bool = True,
        timeout: float = IK_TIMEOUT_SEC,
        return_code: bool = False,
        plan_frame: str = PLAN_FRAME,
    ):
        """调 /compute_ik 服务，求单个 IK 解。

        seed: RobotState 种子关节字典（至少覆盖 group 内所有关节）。
        默认返回 {joint_name: value} 或 None；
        return_code=True 时返回 (dict_or_None, error_code_int)，
            error_code_int 为 MoveItErrorCodes 数值（-31=NO_IK_SOLUTION，
            -12=GOAL_IN_COLLISION，等等）；服务超时/不可用时返回 None。
        """
        if not self.ik_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(f"服务 {SVC_COMPUTE_IK} 不可用")
            return (None, None) if return_code else None

        req = GetPositionIK.Request()
        req.ik_request.group_name = group
        req.ik_request.ik_link_name = link
        req.ik_request.avoid_collisions = avoid_collisions
        req.ik_request.pose_stamped = PoseStamped()
        req.ik_request.pose_stamped.header.frame_id = plan_frame
        req.ik_request.pose_stamped.pose = pose
        req.ik_request.robot_state = RobotState()
        req.ik_request.robot_state.joint_state.name = list(seed.keys())
        req.ik_request.robot_state.joint_state.position = list(seed.values())
        req.ik_request.robot_state.is_diff = True
        secs = int(timeout)
        nsecs = int((timeout - secs) * 1e9)
        req.ik_request.timeout = Duration(sec=secs, nanosec=nsecs)

        fut = self.ik_client.call_async(req)
        if not self._spin_until(fut, 5.0):
            return (None, None) if return_code else None

        res = fut.result()
        code = int(res.error_code.val)
        if code != MoveItErrorCodes.SUCCESS:
            return (None, code) if return_code else None

        js = res.solution.joint_state
        sol = {n: p for n, p in zip(js.name, js.position)}
        return (sol, code) if return_code else sol

    def _solve_ik_candidates_from_seed(
        self,
        group: str,
        link: str,
        pose: Pose,
        joint_names: Sequence[str],
        seed_state: dict[str, float],
        *,
        plan_frame: str,
        n_attempts: int,
        max_solutions: int,
        random_seed: int,
        perturb_joint_names: Sequence[str] | None = None,
        avoid_collisions: bool = False,
        perturb: float = UNLOAD_PLACE_IK_PERTURB,
        dedup_tol: float = 1e-2,
    ) -> list[dict[str, float]]:
        """从显式完整种子枚举多组 IK；允许固定额外关节参与 RobotState。

        joint_names 是需要从 IK 结果提取的规划组关节。seed_state 可以额外包含
        body_joint1/2 和另一只手臂，使 IK 服务在指定身体构型下求解。已知的
        双臂、升降和腰部关节按 URDF 完整限位采样，其他关节使用 perturb 扰动。
        """
        log = self.get_logger()
        joint_names = list(joint_names)
        perturb_joint_names = list(
            joint_names if perturb_joint_names is None else perturb_joint_names
        )
        missing_seed = [name for name in joint_names if name not in seed_state]
        if missing_seed:
            log.error(
                f"[unload-ik] group={group} 种子缺少关节: {missing_seed}"
            )
            return []

        rng = random.Random(int(random_seed))
        solutions: list[dict[str, float]] = []
        failure_codes: dict[int, int] = {}

        for attempt in range(max(1, int(n_attempts))):
            seed = dict(seed_state)
            if attempt > 0:
                for name in perturb_joint_names:
                    if name not in seed:
                        continue
                    if name == "body_joint1":
                        seed[name] = rng.uniform(*BODY_JOINT1_LIMITS)
                    elif name == "body_joint2":
                        seed[name] = rng.uniform(*BODY_JOINT2_LIMITS)
                    else:
                        arm_match = re.fullmatch(
                            r"[lr]_arm_joint([1-6])",
                            name,
                        )
                        if arm_match:
                            joint_index = int(arm_match.group(1))
                            seed[name] = rng.uniform(
                                *ARM_JOINT_LIMITS_BY_INDEX[joint_index]
                            )
                        else:
                            perturbed = (
                                seed[name] + rng.uniform(-perturb, perturb)
                            )
                            seed[name] = math.atan2(
                                math.sin(perturbed),
                                math.cos(perturbed),
                            )

            solution, code = self._solve_ik(
                group,
                link,
                pose,
                seed,
                avoid_collisions=avoid_collisions,
                return_code=True,
                plan_frame=plan_frame,
            )
            if solution is None:
                if code is not None:
                    failure_codes[int(code)] = (
                        failure_codes.get(int(code), 0) + 1
                    )
                continue

            candidate = {
                name: solution[name]
                for name in joint_names
                if name in solution
            }
            if len(candidate) != len(joint_names):
                continue
            duplicate = any(
                all(
                    abs(candidate[name] - old[name]) < dedup_tol
                    for name in joint_names
                )
                for old in solutions
            )
            if duplicate:
                continue
            solutions.append(candidate)
            if len(solutions) >= max(1, int(max_solutions)):
                break

        solutions.sort(
            key=lambda item: joint_distance_squared(
                item,
                seed_state,
                joint_names,
            )
        )
        failure_text = ""
        if failure_codes:
            failure_text = ", failures=" + ", ".join(
                f"{_moveit_error_name(code)}:{count}"
                for code, count in sorted(failure_codes.items())
            )
        log.info(
            f"[unload-ik] group={group}, frame={plan_frame}, "
            f"solutions={len(solutions)}/{n_attempts}, "
            f"avoid_collisions={avoid_collisions}{failure_text}"
        )
        return solutions

    # 关节空间规划入口，识别准备阶段用它规划到指定躯干关节位置。
    def plan_pregrasp(self, current, target, group, names):
        # The plan-only branch of grasp_actor._move_once.
        log = self.get_logger()  # 取得节点日志对象，供规划失败时打印原因。
        if not self.plan_client.wait_for_server(timeout_sec=10.0):  # 等待 MoveGroup 的动作服务器上线。
            log.error("动作 move_action 不可用")  # 指明缺少的是 move_action 接口。
            return None  # 规划服务器未就绪时返回失败。
        goal = MoveGroup.Goal()  # 构造一条 MoveGroup 动作目标。
        goal.planning_options.plan_only = True  # 这次请求只生成轨迹，是否执行由调用者决定。
        plan = goal.request  # 取出目标中的运动规划请求字段。
        plan.group_name = group  # 识别位使用 body 组，其他动作可传入自己的规划组。
        plan.planner_id = PLANNER_ID  # 指定当前脚本选择的关节空间规划器。
        plan.start_state = robot_state(current)  # 以调用者传入的实测或预计关节状态为起点。
        # 只对这一规划组需要控制的关节构造目标约束。
        plan.goal_constraints = [make_joint_constraints(group, {name: target[name] for name in names})]
        plan.num_planning_attempts = 50  # 设置 MoveIt 规划尝试次数。
        plan.allowed_planning_time = PLAN_TIME_SEC  # 设置规划服务器内允许规划的时长。
        plan.max_velocity_scaling_factor = UNLOAD_PLACE_JOINT_SPEED  # 为轨迹设置最大速度缩放比例。
        plan.max_acceleration_scaling_factor = UNLOAD_PLACE_JOINT_SPEED  # 为轨迹设置最大加速度缩放比例。
        send_future = self.plan_client.send_goal_async(goal)  # 异步发送规划目标，先等待目标是否被接受。
        # 超时或目标被拒绝时进入失败分支。
        if not self._spin_until(send_future, 15.0) or not send_future.result().accepted:
            log.error("move_action 目标被拒绝或超时")  # 打印无法接受该规划目标的提示。
            return None  # 没有可用规划结果可返回。
        result_future = send_future.result().get_result_async()  # 目标被接受后，获取异步规划结果的 Future。
        # 在允许的规划时间外留出额外的通信和处理时间。
        if not self._spin_until(result_future, PLAN_TIME_SEC + 30.0):
            log.error("move_action 结果超时")  # 记录规划结果没有按时返回。
            return None  # 等待结果失败时返回 None。
        result = result_future.result()  # 取出动作服务器返回的结果对象。
        # 提取 MoveIt 错误码，用来判断规划是否成功。
        code = result.result.error_code.val if result.result else None
        if result.status != GoalStatus.STATUS_SUCCEEDED:  # 先检查 ROS 动作层有没有正常执行完这个规划目标。
            # 查找可读的 MoveIt 错误名，便于定位问题。
            error_name = _moveit_error_name(code) if code is not None else "None"
            # 在日志第一段记录动作错误状态。
            log.error(f"move_action 状态失败: {result.status} (GoalStatus)，"
                      f" MoveItErrorCodes={code}({error_name})")  # 再附上 MoveIt 的错误值和名称。
            return None  # 动作本身未成功，就不给调用者返回轨迹。
        if code != MoveItErrorCodes.SUCCESS:  # 动作已完成时再检查 MoveIt 的规划结果码。
            # 将规划错误码转换成可读的名称。
            error_name = _moveit_error_name(code) if code is not None else "None"
            log.error(f"MoveIt 错误码: {code} ({error_name})")  # 记录具体的 MoveIt 规划失败原因。
            return None  # 规划失败时停止，不进入轨迹检查。
        trajectory = result.result.planned_trajectory  # 从成功的动作结果里取出计划轨迹。
        # 核对关节、位置和时间字段符合预期后才返回轨迹。
        return trajectory if self.valid_trajectory(trajectory, names) else None

    def valid_trajectory(self, trajectory, names):  # 检查 MoveIt 返回的关节轨迹能否被后续流程正确使用。
        joints = trajectory.joint_trajectory  # 取出 RobotTrajectory 中的关节轨迹部分。
        valid = (  # 从关节集合、轨迹点和时间三个方面检查格式。
            sorted(joints.joint_names) == sorted(names)  # 关节列表可以顺序不同，但成员必须正好和预期一致。
            and len(joints.points) >= 2  # 至少需要两个轨迹点才能表示一段运动。
            and point_time_ns(joints.points[0]) >= 0  # 第一个点的时间应从零或之后开始。
            # 每个轨迹点的位置数量必须对齐关节名，位置必须有限。
            and all(len(p.positions) == len(names) and all(map(isfinite, p.positions))
                    for p in joints.points)  # 对轨迹中的每个点都做位置字段检查。
            # 限制相邻点时间严格递增，避免出现零时长或倒序。
            and all(point_time_ns(b) > point_time_ns(a) for a, b in zip(joints.points, joints.points[1:]))
        )  # 以上条件全部成立时轨迹格式才有效。
        if not valid:  # 轨迹格式不合格时写日志。
            self.get_logger().error("MoveIt 返回了无效轨迹")  # 告知当前规划虽然返回了内容，但轨迹无法使用。
        return valid  # 将检查结果交给规划入口。

    def plan_cartesian_line(
        self,
        group: str,
        link: str,
        end_pose: Pose,
        *,
        speed_scale: float = 0.2,
        avoid_collisions: bool = True,
        eef_step: float = CART_EEF_STEP,
        min_fraction: float = CART_MIN_FRACTION,
        start_joints: Mapping[str, float] | None = None,
        joint_names: Sequence[str] | None = None,
        plan_frame: str = PLAN_FRAME,
        num_attempts: int = 1,
        verbose: bool = True,
    ) -> RobotTrajectory | None:
        """规划一条从指定关节起点到末端目标位姿的笛卡尔直线。

        参数：
            group:
                SRDF 规划组，例如 ``left_arm``、``right_body``。
            link:
                沿直线运动的末端 link，例如 ``l_tool`` 或 ``r_tool``。
            end_pose:
                直线终点位姿，必须在 ``plan_frame`` 中表达。
            speed_scale:
                轨迹速度缩放。Humble 的 GetCartesianPath 没有速度字段，因此
                本函数统一缩放时间戳、速度和加速度后再返回轨迹。
            avoid_collisions:
                是否在 Cartesian 离散 IK 求解过程中检查规划场景碰撞。
            eef_step:
                末端直线的最大离散步长，单位 m；必须大于 0。
            min_fraction:
                可接受的最小完成比例，范围 0~1；低于该值视为失败。
            start_joints:
                起点关节 ``{name: pos}``。省略时读取 ``joint_names`` 对应的最新
                joint_states。服务会先对该起点做 FK，因此无需另传 start_pose。
                显式传入时可在不移动机器人的情况下预演任意起点。
            joint_names:
                未指定 ``start_joints`` 时要读取的关节名；省略则使用
                ``POSE_START_JOINTS``。
            plan_frame:
                ``end_pose`` 所属的参考坐标系。
            num_attempts:
                compute_cartesian_path 的最大调用次数，至少为 1。任意一次达到
                ``min_fraction`` 即返回。
            verbose:
                是否打印详细日志。批量 IK 候选预检时可关闭，避免刷屏。

        返回：
            成功时返回已按 ``speed_scale`` 缩放的 ``RobotTrajectory``；所有
            尝试均失败时返回 None。轨迹可直接执行、缓存或反向播放。

        关闭碰撞检查只影响本次服务请求，不会修改全局规划场景。
        """
        log = self.get_logger()
        total_t0 = time.monotonic()

        if eef_step <= 0.0:
            log.error(f"[{group}] eef_step 必须大于 0，当前={eef_step}")
            return None
        if not 0.0 <= min_fraction <= 1.0:
            log.error(f"[{group}] min_fraction 必须在 0~1，当前={min_fraction}")
            return None
        attempts = max(1, int(num_attempts))

        if not self.cartesian_client.wait_for_service(timeout_sec=10.0):
            log.error(f"服务 {SVC_CARTESIAN_PATH} 不可用")
            return None

        start = dict(start_joints) if start_joints is not None else self.read_joints()
        if start is None:
            return None

        req = GetCartesianPath.Request()
        req.header.frame_id = plan_frame
        req.start_state.is_diff = True
        req.start_state.joint_state.name = list(start.keys())
        req.start_state.joint_state.position = list(start.values())
        req.group_name = group
        req.link_name = link
        req.waypoints = [end_pose]
        req.max_step = eef_step
        req.jump_threshold = CART_JUMP_THRESHOLD
        req.revolute_jump_threshold = CART_REVOLUTE_JUMP_THRESHOLD
        req.prismatic_jump_threshold = CART_PRISMATIC_JUMP_THRESHOLD
        req.avoid_collisions = avoid_collisions

        p = end_pose.position
        if verbose:
            log.info(
                f"[{group}] 笛卡尔直线 {link} @ {plan_frame}: "
                f"end pos({p.x:.3f}, {p.y:.3f}, {p.z:.3f}), "
                f"max_step={eef_step:.4f}, avoid_collisions={avoid_collisions}, "
                f"jump={CART_JUMP_THRESHOLD:.1f}/"
                f"{CART_REVOLUTE_JUMP_THRESHOLD:.2f}rad, "
                f"speed_scale={_clamp01(speed_scale):.2f}, attempts={attempts}"
            )

        trajectory: RobotTrajectory | None = None
        last_fraction = 0.0
        last_code: int | None = None
        for attempt in range(1, attempts + 1):
            attempt_t0 = time.monotonic()
            fut = self.cartesian_client.call_async(req)
            if not self._spin_until(fut, 15.0):
                if verbose:
                    log.warning(
                        f"[{group}] compute_cartesian_path "
                        f"第 {attempt}/{attempts} 次超时"
                    )
                continue

            res = fut.result()
            last_fraction = res.fraction
            last_code = res.error_code.val
            if verbose:
                log.info(
                    f"[{group}] cartesian planning {attempt}/{attempts}: "
                    f"{(time.monotonic() - attempt_t0) * 1000.0:.3f} ms, "
                    f"fraction={last_fraction:.3f}, "
                    f"error_code={last_code}({_moveit_error_name(last_code)})"
                )
            if (
                last_fraction >= min_fraction
                and last_code == MoveItErrorCodes.SUCCESS
            ):
                trajectory = res.solution
                break

        if trajectory is None:
            if verbose:
                error_name = (
                    _moveit_error_name(last_code)
                    if last_code is not None
                    else "timeout"
                )
                log.error(
                    f"[{group}] 笛卡尔直线 {attempts} 次规划均未达标："
                    f"fraction={last_fraction:.3f} < {min_fraction}, "
                    f"error_code={last_code}({error_name}), "
                    f"total={(time.monotonic() - total_t0) * 1000.0:.3f} ms"
                )
            return None

        scale = _clamp01(speed_scale)
        if scale > 0.0 and abs(scale - 1.0) > 1e-6:
            scale_joint_trajectory_speed(trajectory, scale)

        return trajectory

    def plan_cartesian(self, start, targets, cache=None, *, speed_scale=UNLOAD_PLACE_CARTESIAN_SPEED):
        paths = []
        for group, link, frame, _ in ARMS:
            names = [name for name in ARM_JOINTS if name.startswith(link[0] + "_")]
            key = (group, speed_scale, tuple(start[name] for name in (*names, *BODY_JOINTS)))
            if cache is not None and key in cache:
                path = cache[key]
            else:
                path = self.plan_cartesian_line(
                    group, link, targets[frame], speed_scale=speed_scale,
                    avoid_collisions=False, start_joints=start, plan_frame=SCENE_FRAME, verbose=False,
                )
                if path is not None and not self.valid_trajectory(path, names):
                    path = None
                if cache is not None:
                    cache[key] = path
            if path is None:
                return None
            paths.append(path)
        try:
            return merge_dual_arm_cartesian_trajectories(*paths)
        except ValueError as exc:
            self.get_logger().error(str(exc))
            return None

    def forward_poses(self, state, links):  # 用指定关节状态查询若干连杆的正运动学位姿。
        request = GetPositionFK.Request()  # 构建 MoveIt 的 GetPositionFK 请求。
        request.header.frame_id = SCENE_FRAME  # 要求以 moveit_base_link 场景坐标系表达响应。
        request.fk_link_names = links  # 告诉服务要计算哪些连杆。
        request.robot_state = robot_state(state)  # 填入实测状态或把头部替换为标定角度后的状态。
        response = self.call_service(self.fk_client, request)  # 调用 compute_fk 并等待响应。
        # 请求超时或 MoveIt 返回失败码时丢弃结果。
        if response is None or response.error_code.val != MoveItErrorCodes.SUCCESS:
            return None  # 向坐标换算流程返回查询失败。
        poses = {  # 把响应整理成按连杆名索引的位姿字典。
            # 将响应中的连杆名称和位姿逐项配对。
            link: stamped.pose for link, stamped in zip(response.fk_link_names, response.pose_stamped)
            if stamped.header.frame_id == SCENE_FRAME  # 只接收采用所请求场景坐标系的位姿。
        }  # 完成符合坐标系要求的结果收集。
        return poses if all(link in poses for link in links) else None  # 每个请求的连杆都齐全时才返回字典。

    def plan_shared_body_line(self, start, starts, targets, lead, follow, *, speed_scale):
        lead_group, lead_link, lead_frame, _ = lead
        follow_group, follow_link, follow_frame, _ = follow
        lead_group = f"{lead_group.removesuffix('_arm')}_body"
        lead_names = TORSO_JOINTS + tuple(name for name in ARM_JOINTS if name[0] == lead_link[0])
        path = self.plan_cartesian_line(
            lead_group, lead_link, targets[lead_frame], speed_scale=speed_scale,
            start_joints=start, plan_frame=SCENE_FRAME, verbose=False,
        )
        if path is None or not self.valid_trajectory(path, lead_names):
            return None

        joints = path.joint_trajectory
        names = joints.joint_names
        follow_names = tuple(name for name in ARM_JOINTS if name[0] == follow_link[0])
        output_names = TORSO_JOINTS + ARM_JOINTS
        lead_origin = position_xyz(starts[lead_frame])
        lead_line = position_xyz(targets[lead_frame]) - lead_origin
        follow_origin = position_xyz(starts[follow_frame])
        follow_line = position_xyz(targets[follow_frame]) - follow_origin
        origin_ns = point_time_ns(joints.points[0])
        steps = collision_step_sizes(names)
        if np.any(np.abs(np.array(joints.points[0].positions) - [start[name] for name in names]) > steps):
            return None
        state = dict(start)
        times = [0.0]
        positions = [[state[name] for name in output_names]]
        progress = 0.0

        for index, (before, after) in enumerate(zip(joints.points, joints.points[1:]), 1):
            a = np.array(before.positions)
            delta = np.array(after.positions) - a
            samples = max(1, ceil(np.max(np.abs(delta) / steps)))
            start_ns = point_time_ns(before) - origin_ns
            delta_ns = point_time_ns(after) - point_time_ns(before)
            for sample in range(1, samples + 1):
                fraction = sample / samples
                state.update(zip(names, (a + delta * fraction).tolist()))
                fk = self.forward_poses(state, [lead_link])
                if fk is None:
                    return None
                distance = position_xyz(fk[lead_link]) - lead_origin
                phase = float(np.clip(distance @ lead_line / (lead_line @ lead_line), 0.0, 1.0))
                if np.linalg.norm(distance - phase * lead_line) > CARTESIAN_STEP_M:
                    return None
                if phase + 0.02 < progress:
                    return None
                progress = max(progress, phase)
                if index == len(joints.points) - 1 and sample == samples:
                    progress = 1.0
                follower_pose = make_pose(
                    follow_origin + progress * follow_line, pose_rotation(targets[follow_frame])
                )
                solution = self._solve_ik(follow_group, follow_link, follower_pose, state, plan_frame=SCENE_FRAME)
                if solution is None:
                    return None
                if not all(name in solution and isfinite(solution[name])
                           and abs(solution[name] - state[name]) <= FOLLOWER_JOINT_STEP_RAD
                           for name in follow_names):
                    return None
                state.update({name: solution[name] for name in follow_names})
                times.append((start_ns + delta_ns * fraction) * 1e-9)
                positions.append([state[name] for name in output_names])
        return time_shared_body_path(times, positions, speed_scale)

    def cartesian_candidates(self, start, starts, targets, synchronized=False, cache=None,
                             *, speed_scale=UNLOAD_PLACE_CARTESIAN_SPEED):
        path = self.plan_cartesian(start, targets, cache, speed_scale=speed_scale)
        if path is not None and self.validate_path(path, start, (starts, targets), synchronized):
            yield path
        for lead, follow in (ARMS, ARMS[::-1]):
            path = self.plan_shared_body_line(start, starts, targets, lead, follow, speed_scale=speed_scale)
            if path is not None and self.validate_path(path, start, (starts, targets), synchronized):
                yield path

    def check_cartesian_pair(self, state, starts, targets, synchronized, endpoint):
        poses = self.forward_poses(state, [link for _, link, _, _ in ARMS])
        if poses is None:
            return False
        distances = []
        for _, link, frame, _ in ARMS:
            actual = poses[link]
            start = position_xyz(starts[frame])
            end = position_xyz(targets[frame])
            line = end - start
            progress = endpoint
            if progress is None:
                progress = np.clip((position_xyz(actual) - start) @ line / (line @ line), 0.0, 1.0)
            nearest = start + progress * line
            if (np.linalg.norm(position_xyz(actual) - nearest) > CARTESIAN_STEP_M
                    or (pose_rotation(actual).inv() * pose_rotation(targets[frame])).magnitude() > 0.03):
                return False
            distances.append((position_xyz(actual) - start) @ line / np.linalg.norm(line))
        return not synchronized or abs(distances[0] - distances[1]) <= SYNC_TRANSLATION_TOLERANCE_M

    # 对轨迹加密采样并逐点向 MoveIt 验证场景状态。
    def validate_path(self, trajectory, start, cartesian=None, synchronized=False):
        joints = trajectory.joint_trajectory  # 提取这一段运动的关节轨迹。
        names = joints.joint_names  # 记录轨迹中参与运动的关节及其顺序。
        points = joints.points  # 取出原始轨迹的路径点。
        if cartesian is not None:  # 双臂直线任务带有额外的笛卡尔约束时走此分支。
            # 根据目标检查间隔和同步轨迹采样周期算抽取步长。
            stride = round(UNLOAD_PLACE_SELF_COLLISION_SAMPLE_PERIOD / UNLOAD_SYNC_SAMPLE_PERIOD)
            points = [*points[:-1:stride], points[-1]]  # 先抽取待验证的原轨迹点，并明确保留最后一点。
        points = [np.array(p.positions) for p in points]  # 将每个点的关节位置转成可做向量插值的数组。
        request = GetStateValidity.Request()  # 创建用于向 MoveIt 验证关节状态的请求。
        # Leaving group_name empty checks collisions for the whole robot.
        step_sizes = collision_step_sizes(names)  # 根据移动、旋转关节分别获取采样步长。
        samples = [points[0]]  # 将第一个轨迹点作为第一个待检查状态。
        for a, b in zip(points, points[1:]):  # 遍历相邻原轨迹点之间的所有线段。
            # 用各关节的变化量与步长之比来确定这段需要分成多少份。
            count = max(1, ceil(np.max(np.abs(b - a) / step_sizes)))
            # 在线段内等比例插入样本，确保变化量较大时也能检查中间状态。
            samples.extend(a + (b - a) * (j / count) for j in range(1, count + 1))
        for index, point in enumerate(samples):  # 按顺序验证生成的所有状态。
            # 将变动关节覆盖到完整起始状态，其他关节仍保留原位置。
            state = {**start, **dict(zip(names, point.tolist()))}
            request.robot_state = robot_state(state)  # 把本次要检查的完整关节状态装入请求。
            # 调用 check_state_validity，请 MoveIt 检查状态有效性。
            result = self.call_service(self.validity_client, request)
            if result is None or not result.valid:  # 服务失败或状态无效时，这条轨迹不通过。
                # 日志使用双臂措辞，这个检查也适用于移动到识别位的躯干轨迹。
                self.get_logger().error(f"双臂合并轨迹状态 {index} 未通过场景碰撞检查")
                return False  # 提前退出，后续不执行这条轨迹。
            if cartesian is not None:  # 带笛卡尔要求的调用还会检查末端直线和双臂同步。
                # 标出样本是否为轨迹起点或终点，供末端校验使用。
                endpoint = 0.0 if index == 0 else 1.0 if index == len(samples) - 1 else None
                # 检查当前样本中的末端位置是否符合直线路径及同步要求。
                if not self.check_cartesian_pair(state, *cartesian, synchronized, endpoint):
                    # 记录哪一个样本偏离直线或出现不同步。
                    self.get_logger().error(f"双臂笛卡尔状态 {index} 偏离直线或双臂不同步")
                    return False  # 标记整条路径失败。
        return True  # 所有样本都通过后，调用者才可执行轨迹。

    def restore_box_collision(self, collision):
        if self.apply_scene(collision):
            return True
        self.box_collision = None
        self.get_logger().error("箱体碰撞体恢复失败，请输入 1 重新识别")
        return False

    def pregrasp_candidates(self, current, pregrasp):
        log = self.get_logger()
        left_names, right_names = ARM_JOINTS[:6], ARM_JOINTS[6:]
        left_pose, right_pose = (pregrasp[frame] for _, _, frame, _ in ARMS)
        left_point, right_point = 1, 2
        log.info(f"[unload] 左右纯臂 IK 使用 {SCENE_FRAME} 目标和完整预计关节状态")
        left_solutions = self._solve_ik_candidates_from_seed(
            "left_arm", "l_tool", left_pose, left_names, current, plan_frame=SCENE_FRAME,
            n_attempts=UNLOAD_PLACE_ARM_IK_ATTEMPTS, max_solutions=UNLOAD_PLACE_ARM_IK_MAX_SOLUTIONS,
            random_seed=UNLOAD_PLACE_IK_RANDOM_SEED + left_point * 100 + 1,
            perturb_joint_names=left_names, avoid_collisions=True,
        )
        right_solutions = self._solve_ik_candidates_from_seed(
            "right_arm", "r_tool", right_pose, right_names, current, plan_frame=SCENE_FRAME,
            n_attempts=UNLOAD_PLACE_ARM_IK_ATTEMPTS, max_solutions=UNLOAD_PLACE_ARM_IK_MAX_SOLUTIONS,
            random_seed=UNLOAD_PLACE_IK_RANDOM_SEED + right_point * 100 + 2,
            perturb_joint_names=right_names, avoid_collisions=True,
        )
        log.info(f"[unload] 纯臂多构型：左点{left_point}={len(left_solutions)} 解，"
                 f"右点{right_point}={len(right_solutions)} 解")
        missing_sides = [side for side, solutions in (("左臂", left_solutions), ("右臂", right_solutions))
                         if not solutions]
        if missing_sides:
            log.warning(f"[unload] {'、'.join(missing_sides)}纯臂无 IK，"
                        "纯臂组合无法成立，将加入腰部和升降")
        pairs = [{**left, **right} for left in left_solutions for right in right_solutions]
        pairs.sort(key=lambda pair: joint_distance_squared(pair, current, ARM_JOINTS))
        selected = spread_sorted_candidates(pairs, UNLOAD_PLACE_MAX_PAIR_PLANS)
        log.info(f"[unload] 纯臂共生成 {len(pairs)} 个左右组合，"
                 f"按关节距离全范围分布验证 {len(selected)} 组")
        for index, target in enumerate(selected, start=1):
            yield "dual_arm", ARM_JOINTS, target, f"dual_arm 纯臂构型 {index}/{len(selected)}"

        log.warning("[unload] 纯臂候选均未通过验证，加入腰部和升降，开始求 left_body 构型")
        lead_names = TORSO_JOINTS + left_names
        left_body_solutions = self._solve_ik_candidates_from_seed(
            "left_body", "l_tool", left_pose, lead_names, current, plan_frame=SCENE_FRAME,
            n_attempts=UNLOAD_PLACE_BODY_IK_ATTEMPTS, max_solutions=UNLOAD_PLACE_BODY_IK_MAX_SOLUTIONS,
            random_seed=UNLOAD_PLACE_IK_RANDOM_SEED + left_point * 1000 + 3,
            perturb_joint_names=lead_names, avoid_collisions=True,
        )
        if not left_body_solutions:
            log.error(f"[unload] 左点{left_point} 即使加入腰部和升降仍无 IK")
            return
        body_plan_count = 0
        for body_index, left in enumerate(left_body_solutions, start=1):
            state = {**current, **left}
            log.info(f"[unload] 左侧 body 构型 {body_index}/{len(left_body_solutions)}："
                     f"body_joint1={state['body_joint1']:.4f} m，body_joint2={state['body_joint2']:.4f} rad")
            right_solutions = self._solve_ik_candidates_from_seed(
                "right_arm", "r_tool", right_pose, right_names, state, plan_frame=SCENE_FRAME,
                n_attempts=UNLOAD_PLACE_RIGHT_IK_ATTEMPTS_PER_BODY,
                max_solutions=UNLOAD_PLACE_RIGHT_IK_MAX_SOLUTIONS_PER_BODY,
                random_seed=UNLOAD_PLACE_IK_RANDOM_SEED + right_point * 1000 + body_index + 100,
                perturb_joint_names=right_names, avoid_collisions=True,
            )
            if not right_solutions:
                log.info(f"[unload] body 构型 {body_index} 下右点{right_point}"
                         "无纯臂 IK，切换下一组腰部/升降")
            for right_index, right in enumerate(right_solutions, start=1):
                label = (f"dual_arm_body 左侧构型{body_index}/{len(left_body_solutions)}，"
                         f"右候选解{right_index}/{len(right_solutions)}")
                yield "dual_arm_body", TORSO_JOINTS + ARM_JOINTS, {**left, **right}, label
                body_plan_count += 1
                if body_plan_count >= UNLOAD_PLACE_MAX_PAIR_PLANS:
                    return

    def check_pregrasp_endpoint(self, endpoint, targets, label):
        actual = self.forward_poses(endpoint, [link for _, link, _, _ in ARMS])
        if actual is None:
            self.get_logger().error(f"[unload] {label} 规划阶段记录抱箱预备点 FK 失败")
            return False
        for (_, link, frame, _), side in zip(ARMS, ("左臂", "右臂")):
            pose, expected = actual[link], targets[frame]
            position_error = np.linalg.norm(position_xyz(pose) - position_xyz(expected))
            orientation_error = (pose_rotation(pose).inv() * pose_rotation(expected)).magnitude()
            self.get_logger().info(f"[unload] {label} {side}规划终点 FK 误差："
                                   f"位置={position_error * 1000.0:.3f} mm，"
                                   f"姿态={math.degrees(orientation_error):.4f}°")
            if (not isfinite(position_error) or not isfinite(orientation_error)
                    or position_error > UNLOAD_PLACE_POSITION_TOLERANCE
                    or orientation_error > UNLOAD_PLACE_ORIENTATION_TOLERANCE):
                self.get_logger().warning(f"[unload] {label} {side}规划终点位姿误差超限，拒绝该候选")
                return False
        return True

    def box_transfer_moves(self, box_pose):
        tag_x, _, tag_z = position_xyz(box_pose) - pose_rotation(box_pose).apply(
            TRANSFER_REFERENCE_MARKER_TO_CENTER_M
        )
        reference_x, reference_z = TRANSFER_REFERENCE_TAG_XZ_M
        retract = REFERENCE_RETRACT_M + (tag_x - reference_x)
        lower = REFERENCE_LOWER_M + (tag_z - reference_z)
        if not all(isfinite(value) and value > 0 for value in (retract, lower)):
            self.get_logger().error("根据箱体位置计算的后退或下降距离无效")
            return None
        self.get_logger().info(
            f"旧贴标等效位置 X={tag_x:.4f} m、Z={tag_z:.4f} m，"
            f"抱箱后退 {retract:.3f} m、下降 {lower:.3f} m"
        )
        return (
            ("双臂抬升 15 cm", ((0.0, 0.0, LIFT_M),) * len(ARMS)),
            (f"{RETREAT_LABEL} {retract * 100:.1f} cm", ((-retract, 0.0, 0.0),) * len(ARMS)),
            (f"{LOWER_LABEL} {lower * 100:.1f} cm", ((0.0, 0.0, -lower),) * len(ARMS)),
            (f"双臂再下降 {POST_RELEASE_LOWER_M * 100:g} cm",
             ((0.0, 0.0, -POST_RELEASE_LOWER_M),) * len(ARMS)),
            ("双臂张开 10 cm", ((0.0, SPREAD_M, 0.0), (0.0, -SPREAD_M, 0.0))),
        )

    def plan_box_transfers(self, start, starts, moves):
        if not moves:
            return []
        label, offsets = moves[0]
        targets = {
            frame: shifted_pose(starts[frame], offset)
            for (_, _, frame, _), offset in zip(ARMS, offsets)
        }
        stage_label = label.split(" ", 1)[0]
        speed_scale = BOX_TRANSFER_CARTESIAN_SPEEDS.get(stage_label, UNLOAD_PLACE_CARTESIAN_SPEED)
        for trajectory in self.cartesian_candidates(start, starts, targets, synchronized=True, speed_scale=speed_scale):
            endpoint = trajectory_state(start, trajectory, -1)
            rest = self.plan_box_transfers(endpoint, targets, moves[1:])
            if rest is not None:
                return [(label, trajectory, start, (starts, targets)), *rest]
        return None

    def plan_box_pick(self, current, collision):
        log = self.get_logger()
        moves = self.box_transfer_moves(collision.pose)
        if moves is None:
            return None
        grasp = {frame: self.frame_poses[frame] for _, _, frame, _ in ARMS}
        pregrasp = {
            frame: shifted_pose(grasp[frame], pose_rotation(self.grasp_boxes[frame]).apply(
                (side * PREGRASP_OUTSIDE_M, 0.0, 0.0)))
            for _, _, frame, side in ARMS
        }
        cache = {}
        for group, names, target, label in self.pregrasp_candidates(current, pregrasp):
            candidate = {**current, **target}
            lines = self.plan_box_lines(candidate, collision, pregrasp, grasp, moves, cache)
            if self.box_collision is None:
                return None
            if lines is None:
                log.info(f"[unload] {label}：至少一段双臂直线不可行，换下一构型")
                continue
            log.info(f"[unload] {label}：左右直线和同步碰撞检查均通过，已缓存同步轨迹")
            started = monotonic()
            preparation = self.plan_pregrasp(current, target, group, names)
            used_ms = (monotonic() - started) * 1000
            log.info(f"[unload] {label}: {used_ms:.1f} ms "
                     f"({'planned' if preparation is not None else 'failed'})")
            if preparation is None or not self.validate_path(preparation, current):
                continue
            endpoint = trajectory_state(current, preparation, -1)
            endpoint_delta = max(abs(endpoint[name] - candidate[name]) for name in names)
            if endpoint_delta > 1e-4:
                log.info(f"[unload] {label}：OMPL 末点与 IK 目标最大偏差 "
                         f"{endpoint_delta:.6f}，按实际末点更新直线缓存")
                lines = self.plan_box_lines(endpoint, collision, pregrasp, grasp, moves, cache)
                if self.box_collision is None:
                    return None
                if lines is None:
                    continue
            if not self.check_pregrasp_endpoint(endpoint, pregrasp, label):
                continue
            log.info(f"[unload] {label}：IK、左右 Cartesian、OMPL 均通过，已缓存 {len(lines) + 1} 段抱箱轨迹")
            return [
                ("移动到预备位", preparation, current, None),
                *lines,
            ]
        log.error("[unload] 左点1/右点2 的纯臂及 dual_arm_body 多构型全部失败")
        return None

    def plan_box_lines(self, start, collision, pregrasp, grasp, moves, cache):
        lines = None
        # Cartesian services read the live scene. Restore the box before any execution.
        try:
            if not self.apply_scene(CollisionObject(id=BOX_ID, operation=CollisionObject.REMOVE)):
                return None
            for approach in self.cartesian_candidates(start, pregrasp, grasp, cache=cache):
                at_grasp = trajectory_state(start, approach, -1)
                transfers = self.plan_box_transfers(at_grasp, grasp, moves)
                if transfers is not None:
                    lines = [("双臂直线接近", approach, start, (pregrasp, grasp)), *transfers]
                    break
        finally:
            restored = self.restore_box_collision(collision)
        return lines if restored else None

    def execute_trajectory(self, trajectory):  # 把已规划并验证的关节轨迹提交给 MoveIt 执行。
        # 发送 ExecuteTrajectory 动作目标，并先拿到发送 Future。
        send = self.execution_client.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory))
        goal = self.wait_result(send, "发送轨迹", TIMEOUT_SEC)  # 等待动作服务器的目标接收结果。
        if goal is None:  # 没有及时得到接收结果时，按失败处理。
            # If acceptance arrives late, request cancellation without starting another stage.
            def cancel_late_goal(future):  # 注册供迟到响应使用的回调，防止超时后目标才被接受。
                # 只有上下文还有效且发送 Future 正常完成时才处理。
                if rclpy.ok() and not future.cancelled() and future.exception() is None:
                    late_goal = future.result()  # 从迟到响应里取出目标句柄。
                    if late_goal is not None and late_goal.accepted:  # 确认这个目标实际上被服务器接受。
                        late_goal.cancel_goal_async()  # 请求取消迟到的轨迹目标。

            send.add_done_callback(cancel_late_goal)  # 发送响应稍后回来时，由这个回调负责处理。
            return False  # 先返回执行失败，阻止调用方开始下一步。
        if not goal.accepted:  # 已按时收到句柄时，再判断服务器是否接受了目标。
            self.get_logger().error("MoveIt 拒绝轨迹执行")  # 明确报告轨迹被拒绝。
            return False  # 轨迹未获接受时停止执行流程。
        # 用最后一个轨迹点的相对时间估算执行时长，转成秒。
        duration = point_time_ns(trajectory.joint_trajectory.points[-1]) * 1e-9
        try:  # 保护等待过程，以便在退出时取消动作。
            # 等待执行完成，超时设为两倍轨迹时长再加 10 秒。
            result = self.wait_result(goal.get_result_async(), "执行轨迹", 2 * duration + 10.0)
        except (KeyboardInterrupt, ExternalShutdownException):  # 捕获终端中断或 ROS 上下文关闭。
            if rclpy.ok():  # ROS 还可用时才尝试发出取消请求。
                goal.cancel_goal_async()  # 异步取消已经被接受的轨迹。
            raise  # 继续抛出中断，让外层退出逻辑回收资源。
        if result is None:  # 如果始终没有执行结果，则进入超时处理。
            # 请求取消这个动作，并短暂等待取消响应。
            self.wait_result(goal.cancel_goal_async(), "取消轨迹", TIMEOUT_SEC)
            return False  # 将本次执行报告为失败。
        if (result.status != GoalStatus.STATUS_SUCCEEDED  # 检查动作层状态是否为成功。
                # 同时检查 MoveIt 自己的执行结果是否为成功。
                or result.result.error_code.val != MoveItErrorCodes.SUCCESS):
            self.get_logger().error(  # 任一失败都记录可供诊断的日志。
                # 打印动作状态和 MoveIt 错误码。
                f"轨迹执行失败，状态 {result.status}，错误码 {result.result.error_code.val}"
            )  # 输出完整的执行失败提示。
            return False  # 让调用者停止后续动作。
        return True  # 动作和 MoveIt 结果均成功时才确认本段执行完成。

    def prepare_transfer_for_execution(self, stages, actual):
        label, trajectory, start, cartesian = stages[0]
        expected = trajectory_state(start, trajectory, 0)

        def start_error(path, measured):
            joints = path.joint_trajectory
            return max(
                (abs(measured[name] - position), name)
                for name, position in zip(joints.joint_names, joints.points[0].positions)
            )

        error, joint = start_error(trajectory, actual)
        if error <= MOVEIT_START_TOLERANCE:
            # 规划阶段已验证整段轨迹，执行前只确认实测起点。
            return stages
        if any(abs(actual[name] - value) > (0.005 if name in LINEAR_JOINTS else 0.02)
               for name, value in expected.items()):
            self.get_logger().error(f"{label}前实测关节状态已偏离规划起点，停止执行")
            return None

        self.get_logger().info(
            f"{label}起点关节 {joint} 偏差 {error:.5f} 超过 MoveIt 容差 "
            f"{MOVEIT_START_TOLERANCE:.3f}，从当前实测姿态重新规划剩余直线"
        )
        poses = self.forward_poses(actual, [link for _, link, _, _ in ARMS])
        if poses is None:
            self.get_logger().error(f"无法计算{label}起点实测末端位姿")
            return None
        starts = {frame: poses[link] for _, link, frame, _ in ARMS}
        moves = [
            (step_label, tuple(position_xyz(to_poses[frame]) - position_xyz(from_poses[frame])
                               for _, _, frame, _ in ARMS))
            for step_label, _, _, (from_poses, to_poses) in stages
        ]
        refreshed = self.plan_box_transfers(actual, starts, moves)
        if refreshed is None:
            self.get_logger().error("从实测姿态重新规划剩余直线失败")
            return None
        latest = self.read_joints()
        if latest is None:
            return None
        error, joint = start_error(refreshed[0][1], latest)
        if error > MOVEIT_START_TOLERANCE:
            self.get_logger().error(f"重规划后关节 {joint} 起点仍偏差 {error:.5f}，停止执行")
            return None
        return refreshed

    def prepare_box_recognition(self, confirm):  # 菜单 1 识别前让实机升降和腰部到达指定构型。
        if self.sim:  # 仿真模式的箱体采用与真实关节姿态无关的固定视觉数据。
            return True  # 仿真直接允许后续添加箱体。
        # 取实际用于比较和规划的识别位目标，当前在配置常量中是 0 m、0°。
        target = BOX_RECOGNITION_TORSO_TARGET

        def torso_at_target(state):  # 定义用于运动前后复用的到位判定。
            return state is not None and all(  # 必须有反馈，并且两个躯干关节都满足各自容差。
                # 线性关节允许 0.005 米误差，旋转关节使用 MOVEIT_START_TOLERANCE。
                abs(state[name] - value) <= (0.005 if name in LINEAR_JOINTS else MOVEIT_START_TOLERANCE)
                for name, value in target.items()  # 对目标字典中的升降和腰部逐项检查。
            )  # 返回这一整组躯干是否已经到位。

        current = self.read_joints()  # 先读取一条当前机器人的关节反馈。
        if current is None:  # 缺少当前反馈时无法判断位置或构造规划起点。
            return False  # 让 main 停止本次识别。
        if not torso_at_target(current):  # 当前升降或腰部未到位时才需要规划并执行移动。
            # 先确认后面实际执行轨迹时能找到 MoveIt 动作服务。
            if not self.execution_client.wait_for_server(timeout_sec=TIMEOUT_SEC):
                # 动作服务缺失时输出其名称，便于排查启动状态。
                self.get_logger().error("execute_trajectory 动作服务不可用")
                return False  # 无法执行移动就取消本次识别。
            # 以实测状态为起点，只对 body 规划组的升降和腰部规划。
            trajectory = self.plan_pregrasp(current, target, "body", TORSO_JOINTS)
            if trajectory is None:  # MoveIt 未返回可执行轨迹时进入失败分支。
                # 这里的日志沿用旧的 10° 提示，实际规划用的是上面的 target。
                self.get_logger().error("无法规划到箱体识别位（升降 0 m、腰部 10°）")
                return False  # 轨迹规划失败时返回菜单。
            # 交互模式会在运动前等待确认，这里的目标描述也是旧提示。
            if confirm is not None and not confirm("按回车移动到箱体识别位（升降 0 m、腰部 10°），输入 q 退出："):
                return False  # 用户未确认运动时，不继续识别。
            actual = self.read_joints()  # 执行前重新读取状态，覆盖等待确认期间可能的运动变化。
            # 取轨迹第一个点作为预计的执行起点，其他关节沿用规划起始状态。
            expected = trajectory_state(current, trajectory, 0)
            # 反馈缺失或实际位置相对预计起点的偏差过大时停止。
            if actual is None or any(abs(actual[name] - expected[name]) > MOVEIT_START_TOLERANCE
                                     for name in TORSO_JOINTS):  # 本处共同检查升降和腰部两个躯干关节。
                # 报告真实轨迹执行起点与规划起点不一致。
                self.get_logger().error("识别位轨迹起点与实测躯干位置不一致")
                return False  # 放弃这条可能已不适用的轨迹。
            # 先检查整条路径的状态，再交给 MoveIt 执行，任一步失败都停止。
            if not self.validate_path(trajectory, actual) or not self.execute_trajectory(trajectory):
                return False  # 识别准备失败，不采集当前姿态下的标签数据。

        # 到位或原本就在目标位时，都短暂等待机构和相机稳定。
        if not self.spin_for(BOX_RECOGNITION_SETTLE_SEC):
            return False  # ROS 在等待过程中关闭时停止本次识别。
        if not torso_at_target(self.read_joints()):  # 再读一条新的关节反馈，确认躯干实际到达目标。
            # 用日志说明轨迹返回后实测位置仍未到位。
            self.get_logger().error("实测升降或腰部未到达箱体识别位")
            return False  # 让菜单跳过 add_box。
        return True  # 确认识别位准备完成，允许采集并添加箱体。

    def spin_for(self, seconds):  # 等待指定时长，同时保持 ROS 回调继续工作。
        deadline = monotonic() + seconds  # 以单调时钟计算本次等待的截止时间。
        # ROS 仍运行且等待时间未用完就继续处理事件。
        while rclpy.ok() and (remaining := deadline - monotonic()) > 0:
            # 单次等待不超过 TF 周期，定时器和话题回调仍有机会执行。
            rclpy.spin_once(self, timeout_sec=min(TF_PUBLISH_PERIOD_SEC, remaining))
        return rclpy.ok()  # 返回 ROS 是否仍在运行，告诉调用者能否继续。

    def command_claw(self, value):
        self.claw_publisher.publish(Float32(data=value))
        self.get_logger().info(f"已向 {CLAW_TOPIC} 发布夹爪指令 {value:g}")

    def move_mobile_after_placement(self):
        speed = Twist(linear=Vector3(y=MOBILE_SPEED_Y_MPS))
        period = 1.0 / MOBILE_SPEED_RATE_HZ
        start = monotonic()
        try:
            for index in range(MOBILE_SPEED_DURATION_SEC * MOBILE_SPEED_RATE_HZ):
                send_at = start + index * period
                if not self.spin_for(send_at - monotonic()):
                    return False
                if monotonic() < send_at + period:
                    self.mobile_speed_publisher.publish(speed)
            return self.spin_for(start + MOBILE_SPEED_DURATION_SEC - monotonic())
        finally:
            if rclpy.ok():
                self.mobile_speed_publisher.publish(Twist())

    def return_box(self, stages, confirm):
        # 倒放实际执行的六段直线，最后停在取箱预备位。
        return_steps = (
            ("双臂合拢", None),
            (f"双臂向上抬 {POST_RELEASE_LOWER_M * 100:g} cm", ("闭合夹爪", CLAW_CLOSED)),
            ("双臂向上抬至搬运高度", None),
            ("双臂向前", ("松开夹爪", CLAW_OPEN)),
            (f"双臂向下 {LIFT_M * 100:g} cm", None),
            ("双臂张开至取箱预备位", None),
        )
        for (_, forward, start, _), (label, claw_step) in zip(reversed(stages[1:]), return_steps, strict=True):
            if all(name in forward.joint_trajectory.joint_names for name in TORSO_JOINTS):
                label += "（含腰部和升降）"
            if confirm is not None and not confirm(f"按回车{label}，输入 q 退出："):
                return
            actual = self.read_joints()
            expected = trajectory_state(start, forward, -1)
            if actual is None or any(
                abs(actual[name] - value) > (0.005 if name in LINEAR_JOINTS else MOVEIT_START_TOLERANCE)
                for name, value in expected.items()
            ):
                self.get_logger().error(f"{label}的实际关节状态与缓存轨迹起点不一致，停止返程")
                return
            if not self.execute_trajectory(reverse_joint_trajectory(forward)):
                return
            print(f"{GREEN}已完成{label}{RESET}")
            if claw_step is not None:
                claw_label, value = claw_step
                if confirm is not None and not confirm(f"按回车{claw_label}，输入 q 退出："):
                    return
                self.command_claw(value)
                if not self.spin_for(CLAW_SETTLE_SEC):
                    return

    def pick_box(self, confirm=None):
        collision = self.box_collision
        if collision is None:
            self.get_logger().error("请先输入 1 识别并添加箱体")
            return
        self.command_claw(CLAW_OPEN)
        current = self.read_joints()
        if current is None:
            return
        stages = self.plan_box_pick(current, collision)
        if stages is None:
            self.get_logger().error("抱箱和放箱路径未全部通过规划检查")
            return
        print(f"{GREEN}预备、接近、抬升、后退、下降、再下降、张开共 {len(stages)} 段路径均已通过规划检查{RESET}")
        if not self.execution_client.wait_for_server(timeout_sec=TIMEOUT_SEC):
            self.get_logger().error("execute_trajectory 动作服务不可用")
            return

        for index in range(len(stages)):
            label, trajectory, start, cartesian = stages[index]
            if cartesian is not None and all(name in trajectory.joint_trajectory.joint_names for name in TORSO_JOINTS):
                label += "（含腰部和升降）"
            if confirm is not None and not confirm(f"按回车{label}，输入 q 退出："):
                return
            actual = self.read_joints()
            expected = trajectory_state(start, trajectory, 0)
            if actual is None or any(
                abs(actual[name] - value) > (0.005 if name in LINEAR_JOINTS else 0.02)
                for name, value in expected.items()
            ):
                self.get_logger().error(f"{label}的实际关节状态与规划起点不一致")
                return
            if index == 1 and not self.apply_scene(CollisionObject(id=BOX_ID, operation=CollisionObject.REMOVE)):
                self.restore_box_collision(collision)
                return
            if index >= 2:
                remaining_stages = self.prepare_transfer_for_execution(stages[index:], actual)
                if remaining_stages is None:
                    return
                stages[index:] = remaining_stages
                trajectory = stages[index][1]
            if index == 1:
                # The box is out of the scene after contact; require a fresh detection for a new pick.
                self.box_collision = None
                self.grasp_boxes.clear()
            if index == 2:
                # Stop publishing the original grasp locations as the box starts moving.
                self.frame_poses.clear()
            if not self.execute_trajectory(trajectory):
                return
            print(f"{GREEN}已完成{label}{RESET}")
            if index == 2:
                # 抬升成功后合爪，再后退。
                self.command_claw(CLAW_CLOSED)
            elif index == 4:
                # 到达放箱高度后松爪，再下降并张开双臂。
                self.command_claw(CLAW_OPEN)
            if index in (2, 4) and not self.spin_for(CLAW_SETTLE_SEC):
                return

        if confirm is not None and not confirm(f"按回车移动底盘 {MOBILE_SPEED_DURATION_SEC:g} 秒，输入 q 退出："):
            return
        if self.move_mobile_after_placement():
            self.return_box(stages, confirm)

    def add_rear_wall(self):
        if not self.scene_client.wait_for_service(timeout_sec=TIMEOUT_SEC):
            self.get_logger().error("MoveIt 的 apply_planning_scene 服务不可用")
            return

        thickness, width, height = REAR_WALL_SIZE_M
        wall = CollisionObject(id=REAR_WALL_ID, operation=CollisionObject.ADD)
        wall.header.frame_id = SCENE_FRAME
        wall.pose = make_pose(
            (-REAR_WALL_CLEARANCE_M - thickness / 2, 0.0, height / 2), Rotation.identity()
        )
        wall.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[thickness, width, height])]
        wall.primitive_poses = [Pose(orientation=Quaternion(w=1.0))]
        if self.apply_scene(wall):
            print(f"{GREEN}已添加后墙 {REAR_WALL_ID}，近面位于 {SCENE_FRAME} "
                  f"的 X={-REAR_WALL_CLEARANCE_M:.2f} m{RESET}")

    def clear_scene(self):
        if not self.scene_client.wait_for_service(timeout_sec=TIMEOUT_SEC):
            self.get_logger().error("MoveIt 的 apply_planning_scene 服务不可用")
            return

        # MoveIt interprets REMOVE with an empty ID as clearing all world collision objects.
        if self.apply_scene(CollisionObject(operation=CollisionObject.REMOVE)):
            frames = ", ".join(self.frame_poses)
            self.frame_poses.clear()
            self.box_collision = None
            self.grasp_boxes.clear()
            print(f"{GREEN}已清除世界碰撞物体，停止发布箱体相关 TF {frames}{RESET}")

    def apply_scene(self, *collisions):  # 将一组碰撞物体的添加或删除操作提交给 MoveIt。
        scene = PlanningScene(is_diff=True)  # 构建规划场景差量消息，按对象更新已有场景。
        scene.robot_state.is_diff = True  # 机器人状态也按差量解释，沿用 MoveIt 已有状态。
        scene.world.collision_objects = list(collisions)  # 把传入的对象逐项放进场景更新消息。
        # 向 apply_planning_scene 发送更新请求。
        future = self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene))
        # 一边处理 ROS 回调一边等待 MoveIt 应答。
        rclpy.spin_until_future_complete(self, future, timeout_sec=TIMEOUT_SEC)
        if not future.done():  # 到达超时后检查 Future 是否还没有完成。
            future.cancel()  # 停止本地等待这个 Future。
            self.get_logger().error("等待 MoveIt 确认场景更新超时")  # 记下 MoveIt 没有及时确认更新。
        # 已收到结果时，检查 ROS 异常或 MoveIt 拒绝更新的标记。
        elif future.exception() is not None or not future.result().success:
            self.get_logger().error("MoveIt 场景更新失败")  # 打印场景更新失败，供操作人员排查。
        else:  # Future 没有异常且 MoveIt 确认成功时进入此分支。
            return True  # 允许调用者保存箱体或更新 TF。
        return False  # 所有失败情况统一返回 False。


def main():  # 直接运行 box.py 后，从这里进入交互菜单。
    parser = argparse.ArgumentParser(description=__doc__)  # 创建脚本参数解析器，并在帮助里显示模块说明。
    # --sim 使用固定的标签和箱体数据，跳过真机识别定位。
    parser.add_argument("--sim", action="store_true", help="使用固定仿真视觉数据，跳过识别定位；需启动 MoveIt 仿真环境")
    # --interactive 在可能运动的步骤开始前启用人工确认。
    parser.add_argument("--interactive", action="store_true", help="抱箱、底盘移动和返程动作开始前等待回车确认")
    # 先移除 ROS 参数和脚本名，再解析本程序的参数。
    options = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()  # 初始化 ROS 2，ROS 参数仍可由 rclpy 处理。
    node = BoxNode(sim=options.sim)  # 创建 BoxNode，并传入是否采用仿真数据。
    commands = SimpleQueue()  # 创建线程安全的输入队列，把终端读入与 ROS 处理解耦。

    def read_commands():  # 后台线程通过这个函数读取一行行的键盘输入。
        for line in sys.stdin:  # 在终端等待输入或标准输入结束。
            commands.put(line.strip().lower())  # 去掉两端空白并转小写，直接按回车会得到空串。
        commands.put("q")  # 标准输入结束时也放入退出指令，避免主循环一直等。

    def read_command():  # 主线程从队列取命令，等待期间继续处理 ROS 事件。
        while rclpy.ok():  # ROS 仍运行时继续取下一条输入。
            try:  # 尝试立即从队列读取，不让 ROS 循环阻塞在终端上。
                return commands.get_nowait()  # 有命令就立即交给菜单或确认逻辑。
            except Empty:  # 队列暂时为空时走事件处理分支。
                # 等待并处理一次 ROS 事件，使 TF 等回调仍能运行。
                rclpy.spin_once(node, timeout_sec=TF_PUBLISH_PERIOD_SEC)
        return "q"  # ROS 已关闭时，让上层按退出命令处理。

    def confirm(message):  # 交互式运动需要人工同意时调用这个函数。
        # Discard keystrokes queued before this stage was ready.
        while True:  # 不断清理提示出现前已进入队列的输入。
            try:  # 尝试取出一条已经预先输入的命令。
                if commands.get_nowait() == "q":  # 预先收到 q 时保留退出意图。
                    commands.put("q")  # 把 q 放回队列，让外层菜单也能知道应退出。
                    return False  # 立即返回拒绝运动。
            except Empty:  # 队列已经清空时走此分支。
                break  # 结束清理，开始提示并等待新输入。
        while rclpy.ok():  # 只在 ROS 仍运行期间继续等待确认。
            print(message, end="", flush=True)  # 不换行地显示确认文字，并立即刷新终端。
            command = read_command()  # 等待操作者这一次的输入，同时允许 ROS 处理回调。
            if command == "":  # 空串表示操作者直接按了回车。
                return True  # 返回 True，调用者可以继续本步运动。
            if command == "q":  # 操作者也可以输入 q，要求取消并退出菜单。
                commands.put("q")  # 保留退出命令供主菜单接收。
                break  # 离开确认等待循环。
        return False  # ROS 已结束或收到退出指令时，返回未确认。

    # Keep the executor running while the terminal is waiting for the next command.
    # 用守护线程读取终端，主线程继续负责节点回调和命令分发。
    Thread(target=read_commands, daemon=True).start()
    # 只有交互参数开启时才向动作流程传入人工确认回调。
    confirm_motion = confirm if options.interactive else None
    try:  # 保护整个菜单循环，退出时统一清理节点。
        while rclpy.ok():  # ROS 上下文运行期间反复显示菜单。
            # 输出可选命令，并等待用户在当前行键入。
            print("输入 1 定位并识别箱体，2 规划抱箱，3 添加后墙，0 清除，q 退出：", end="", flush=True)
            command = read_command()  # 读取一条输入，空闲期间仍处理 ROS 事件。
            if command == "1":  # 菜单 1 对应定位并识别箱体。
                # 先判断初始状态，必要时移动躯干并验证到位。
                if node.prepare_box_recognition(confirm_motion):
                    node.add_box()  # 识别位准备完成后，才采集视觉并向场景添加箱体。
            elif command == "2":  # 菜单 2 进入已经识别箱体后的搬运任务。
                node.pick_box(confirm_motion)  # 启动抱箱规划和后续执行流程。
            elif command == "3":  # 菜单 3 对应手动增加后方障碍物。
                node.add_rear_wall()  # 将预设的后墙写入 MoveIt 规划场景。
            elif command == "0":  # 菜单 0 对应清除场景。
                node.clear_scene()  # 清除世界碰撞物体并停止广播已缓存的箱体 TF。
            elif command == "q":  # 菜单 q 对应程序退出。
                break  # 跳出菜单循环，进入资源回收。
    except (KeyboardInterrupt, ExternalShutdownException):  # 也允许 Ctrl+C 或外部关闭 ROS 结束菜单。
        pass  # 正常的中断直接进入统一清理。
    finally:  # 无论如何结束循环，都释放 ROS 资源。
        node.destroy_node()  # 销毁 BoxNode 及其发布者、客户端和定时器。
        rclpy.try_shutdown()  # 尝试关闭 ROS 上下文，兼容上下文已经关闭的情况。


if __name__ == "__main__":  # 文件被直接执行时才启动终端菜单。
    main()  # 调用上面定义的程序入口。
