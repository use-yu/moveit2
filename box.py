#!/usr/bin/env python3
"""根据标签定位箱体，发布抓取 TF，并通过 MoveIt 规划和执行双臂抱箱动作。

抓取和放置
桌子：
3,5,6,1,14,15,21,16,21

绿色：
3,5,6,1,14,17,21,18,21

蓝色：
3,1,6,1,14,19,21,20,21

全流程：
8,3,5,6,1,14,23,9,27,19,21,20,21,1,6,1,14,24,9,26,17,21,18,21, 5,6,1,14,25,9,27,19,21,20,21,1,6,1,14,23,8,3,15,21,16,21

启动前先运行 MoveIt，并在当前终端加载 ROS 2 和工作空间环境：
  source /opt/ros/humble/setup.bash
  source /home/ws_moveit/install/setup.bash
  cd /home/ws_moveit/src

实际识别（需有 /tag36h11_poses 数据，默认识别 0、1，每个采满 10 条的标签建立一个障碍物，抓取 moveit_base_link 下标签中心最高的箱体）：
  python3 box.py --interactive
仅使用标签 1 的贴标位置和角度：
  python3 box.py --interactive --ros-args -p marker_id:=1
仿真（请先启动 MoveIt 仿真环境，--sim 仅替换视觉数据，仍会执行运动）：
  python3 box.py --sim --interactive

菜单：1 头部 0.785 rad、腰部和升降归零后识别，5 头部 0.785 rad、腰部归零、升降到 0.15 m 后识别。
21 仅腰部和升降归零，不调整头部，不识别箱体。
2 规划并执行抱箱，3 添加 76 cm 桌板，26 添加 72 cm 桌板，27 添加 60 cm 桌板，4 按高位松爪高度规划并执行抱箱，0 清除障碍物，q 退出。
28 模型抱箱（低位松爪）。先输入 1 或 5 识别，模型按箱中心 XYZ 分类，固定初值去噪 20 步生成一组预备位初值。
按六位编码逐段规划（0 纯双臂，1 躯干联动），失败即停。
6、14 用固定 IK 初值抱箱，分别低位、高位松爪。2、4、6、14、28 放箱后双臂张开即结束，不移动底盘或返程。
7 单次底盘相对移动，输入方向和正数（平移默认米，可写 cm，旋转用度），回车直接发送。
8、9 先确认头部到达 0.285 rad，再读取标签。8 以 AprilTag 的 -Y 轴对齐，9 以 /aruco_poses 中 22、23 号 ArUco 的 -X 轴对齐。
两者均在旋转、横移、前后移动前分别识别同一标签，按最新基坐标计算本段动作。9 始终订阅实际话题，--sim 也会发布速度。
8、9 首轮横移后若标签 X 超过 1.6 m，先靠近至 1.6 m，再完整对齐一次。
22 单次识别 ArUco，同步发送前后、横移和旋转速度，无转轮等待，目标与 9 相同。
23、24、25 直接后退 35 cm，再分别旋转 +90°、-90°、+180°。25 转完后向车身右侧平移 60 cm。
10、11 按基坐标系固定点向前搬箱，起始高度分别为 0.983 m 和 0.688 m，无需视觉识别。
15/16、17/18、19/20 分别沿用 10、11 的动作，预备位直接使用固定的 14 关节初值求解 dual_arm_body。
12、13 只添加输入 10、11 对应的双层、单层侧板。切换时替换原侧板，输入 0 清除所有障碍物。
--interactive 会在识别位运动、抱箱、底盘移动和返程动作前等待回车确认。

输入 1 或 5 后，在另一终端查看标签坐标（仿真使用 aruco_1）：
  ros2 run tf2_ros tf2_echo moveit_base_link aruco_0

胸板节点启动命令：
  ros2 run pkg_driver_control_v2 chest_board_node
  ros2 run pkg_driver_control_v2 servo_motor_claw_node
不行
标签 0 AprilTag 原始位姿（相机光学坐标系）XYZ (m) [0.040267, -0.116207, 0.437674]，旋转向量 (rad) [0.666588, 0.635021, -1.475643]，板面倾角 47.71°，重投影 RMSE 0.207 px
可以：
标签 0 AprilTag 原始位姿（相机光学坐标系）XYZ (m) [0.040122, -0.067038, 0.490076]，旋转向量 (rad) [0.669092, 0.651232, -1.472273]，板面倾角 48.40°，重投影 RMSE 0.123 px

抓取构型：
l_arm_joint1: 32°
l_arm_joint2: -51°
l_arm_joint3: -52°
l_arm_joint4: -78°
l_arm_joint5: -57°
l_arm_joint6: -136°
r_arm_joint1: -33°
r_arm_joint2: 47°
r_arm_joint3: 46°
r_arm_joint4: 86°
r_arm_joint5: 57°
r_arm_joint6: -45°

"""
import argparse
import bisect
from collections.abc import Mapping, Sequence
from copy import deepcopy
from functools import lru_cache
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
import yaml
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, TransformStamped, Twist, Vector3
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    CollisionObject, Constraints, JointConstraint, MoveItErrorCodes, ObjectColor, PlanningScene,
    RobotState, RobotTrajectory,
)
from moveit_msgs.srv import (
    ApplyPlanningScene, GetCartesianPath, GetPositionFK, GetPositionIK,
    GetStateValidity,
)
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from scipy.special import expit
from scipy.interpolate import CubicHermiteSpline, PchipInterpolator
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA, Float32, Float64MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import JointTrajectoryPoint


CAMERA_FRAME = "camera_color_optical_frame"
CALIBRATION_FILE = Path(__file__).resolve().parent / "camera" / "g01_accuracy_calibration.json"
HEAD_LINK = "head"
HEAD_JOINT = "head_joint"
HEAD_COMMAND_TOPIC = "/camera_motor_control/position"
HEAD_FEEDBACK_TOPIC = "/driver_report/camera_motor_info"
RECOGNITION_HEAD_RAD = 0.785  # 输入 1 和 5 的头部目标角
ALIGN_HEAD_RAD = 0.485  # 输入 8 和 9 读取标签前的头部目标角（rad）
HEAD_TOLERANCE_RAD = 0.005
HEAD_WAIT_SEC = 10.0  # 等待头部到达目标角度的最长时间
SCENE_FRAME = "moveit_base_link"
TARGET_FRAMES = (SCENE_FRAME, "SJ", "YB")
BOX_ID = "aruco_box"
BOX_MARKER_TOPIC = "/g01_box_regions"
TABLE_ID = "box_table"
TABLE_SIZE_M = (0.70, 2.0, 0.07)  # X 进深、Y 长度、Z 厚度，沿 Y 居中
TABLE_NEAR_X_M = 0.40  # 桌板近边在基坐标系中的 X 坐标
TABLE_TOP_Z_M = 0.76   # 默认桌板上表面高度，基坐标系 Z=0 为地面
TABLE_HEIGHTS_M = {"3": TABLE_TOP_Z_M, "26": 0.72, "27": 0.60}  # 共用同一桌板 ID，切换时替换
TF_PUBLISH_PERIOD_SEC = 0.1
# ===== 箱体与二维码配置（长度单位 m，角度单位 °）=====
# 箱体局部坐标系的 X、Y、Z 尺寸和单侧保护量。
BOX_SIZE_M = (0.311, 0.592, 0.395)
BOX_MIN_X_LIMIT_M = 0.5  # 任一原始箱体的最小 X 低于此值时终止轴的旋转（度）本次识别
PADDING_PER_SIDE_M = (0.08, 0.02, 0.02)
# RViz 统一不透明度，箱体黄色，所有扩展区域浅灰色。
BOX_ALPHA = 0.80
BOX_RGB = (1.0, 1.0, 0.0)
PADDING_RGB = (0.85, 0.85, 0.85)

# 实际识别。启动时可用 ROS 参数 marker_id 覆盖默认编号。
MARKER_TOPIC = "/tag36h11_poses"
ARUCO_TOPIC = "/aruco_poses"
ARUCO_IDS = (22, 23)
DEFAULT_MARKER_IDS = (0, 1)  # 新增 ID 时同步添加下方标定和 tag36h11.py 的 TAG_IDS
MARKER_SAMPLE_COUNT = 10

# 按标签 ID 独立标定。MARKER_FROM_POS_M 依次从箱体 +X、+Y、+Z 面向内量到标签中心（米）。
# BOX_RPY_DEG 为箱体相对标签绕局部 X、Y、Z 轴的旋转（度）
# 根据实际末端到抓取点的距离调整。
# 夹爪距离上方1.5cm,前后在中间，左右正好夹住
MARKER_CALIBRATIONS = {
    0: {
        "MARKER_FROM_POS_M": (0.0615, 0.296, 0.393),
        "BOX_RPY_DEG": (0.2, -1.5, -0.5),
    },
    1: {  
        "MARKER_FROM_POS_M": (0.0605, 0.295, 0.393),
        "BOX_RPY_DEG": (0.4, -3.0, -0.1),
        
    },
}

# 左右臂抓取点分别从箱体 +X、+Y、+Z 面向内量，单位 m。抓取姿态与箱体一致。
GRASP_FROM_POS_M = {
    "l_box_grasp": (0.015, 0.562, 0.1975),   # 左臂
    "r_box_grasp": (0.015, 0.030, 0.1975),  # 右臂
}
PREGRASP_OUTSIDE_M = 0.08  # 从抓取点沿箱体局部 Y 轴偏移，左臂 −Y，右臂 +Y
# 从箱体中心指向抓取点，方向与上面的二维码到箱体中心相反。
GRASP_OFFSETS = {
    frame: np.asarray(BOX_SIZE_M) / 2 - distances
    for frame, distances in GRASP_FROM_POS_M.items()
}

# 输入 2、4、6、14、28 后退终点：两 TCP 中点位于基坐标系 (RETREAT_X_M, 0, 较低的抬升后高度)。
RETREAT_X_M = 0.277
# 各列分别是 TCP 的 +X、+Y、+Z 在 moveit_base_link 下的方向。
LEVEL_ROTATION = Rotation.from_matrix([[0, 0, 1], [0, -1, 0], [1, 0, 0]])

# --sim：固定视觉结果，标签在 camera_color_optical_frame 下的原始位姿。
SIM_MARKER_ID = 1
SIM_MARKER_XYZ_M = (0.06834, 0.00735, 0.75)
SIM_MARKER_ROTVEC_RAD = (0.656389, 0.670438, -1.472261)

# 规划组、抱箱 TCP、目标抓取坐标系、预抓取偏移方向。
ARMS = (
    ("left_arm", "l_box", "l_box_grasp", -1),
    ("right_arm", "r_box", "r_box_grasp", 1),
)
GRASP_BASE_FRAMES = {frame: f"{link[0]}_base_link" for _, link, frame, _ in ARMS}
ARM_JOINTS = tuple(f"{side}_arm_joint{i}" for side in "lr" for i in range(1, 7))
TORSO_JOINTS = ("body_joint1", "body_joint2")

# 输入 6、14 的预备位 IK 初值。纯双臂只取后 12 轴，躯干联动使用全部 14 轴。
FIXED_SEED = (
    0.15, 0.708996826,  # 升降（m）、腰部（rad）
    *map(math.radians, (4, -22, -85, -68, -42, -140)),  # 左臂 1～6（度）
    *map(math.radians, (0, 35, 81, 69, 46, 42)),        # 右臂 1～6（度）
)
PREGRASP_TORSO_SEED = dict(zip(TORSO_JOINTS, FIXED_SEED[:2], strict=True))
FIXED_ARM_SEED = dict(zip(ARM_JOINTS, FIXED_SEED[2:], strict=True))

# 输入 28 的模型去噪初值，独立于输入 6、14 的 IK 初值。
# MODEL_FIXED_SEED = (
#     0.15, 0.708996826,
#     0.366519, -1.378810, 0.0174533, 1.448623, 1.221730, 0.802851,
#     -0.226893, 1.291544, 0.0174533, -1.291544, -1.343904, -2.513274,
# )
MODEL_FIXED_SEED = (
    0.1, 0.708996826,  # 升降（m）、腰部（rad）
    *map(math.radians, (19, -36, -81, -64, -29, -136)),  # 左臂 1～6（度）
    *map(math.radians, (-20, 31, 76, 74, 29, -45)),     # 右臂 1～6（度）
)
FIXED_ARM_SEED = dict(zip(ARM_JOINTS, map(math.radians, (  # 输入 6、14 的双臂 IK 初值（度）
    # 32, -51, -52, -78, -57, -136,
    # -33, 47, 46, 86, 57, -45,
    19, -36, -81, -64, -29, -136,
    -20, 31, 76, 74, 29, -45,
)), strict=True))
FORWARD_ARM_SEED = dict(zip(ARM_JOINTS, map(math.radians, (  # 输入 10、11 的双臂 IK 初值（度）
    11, -27, -88, -64, -37, -136,
    -11, 28, 88, 65, 36, -45,
)), strict=True))
# 输入 15～20 专用预备位 IK 初值。升降为米，腰部和双臂角度转为弧度。
FORWARD_BODY_SEED = {
    "body_joint1": 0.0,
    "body_joint2": math.radians(-10.0),
    **dict(zip(ARM_JOINTS, map(math.radians, (
        89, -48, -50, -79, -12, -138,
        -90, 50, 47, 84, 11, -47,
    )), strict=True)),
}
RECOGNITION_LIFT_M = {"1": 0.0, "5": 0.15}  # 升降绝对位置，腰部均为 0 rad
BODY_JOINTS = ("base_joint1", "base_joint2", "body_joint1", "body_joint2", "head_joint")
LINEAR_JOINTS = ("base_joint1", "body_joint1")
# Shared parameters copied from grasp_actor.py input 7.
PLAN_FRAME = "r_base_link"
PLANNER_ID = "RRTConnect"
PLAN_TIME_SEC = 10.0
#ik
IK_TIMEOUT_SEC = 0.005  # 所有 /compute_ik 请求的单次逆解超时（秒）
FIXED_PICK_IK_ROUNDS = 10  # 输入 6、14 每轮依次尝试纯双臂和左臂主导
SVC_COMPUTE_IK = "compute_ik"
SVC_CARTESIAN_PATH = "compute_cartesian_path"
ARM_SPEED_SCALE = 0.7  # 抱箱和返程共用，后退速度和加速度上限均按此比例缩放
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
UNLOAD_SYNC_SAMPLE_PERIOD = 0.01
UNLOAD_PLACE_SELF_COLLISION_SAMPLE_PERIOD = 0.02
CART_EEF_STEP = 0.005
CART_MIN_FRACTION = 0.99
CART_JUMP_THRESHOLD = 2.0
CART_REVOLUTE_JUMP_THRESHOLD = 0.2
CART_PRISMATIC_JUMP_THRESHOLD = 0.02
JOINT_STATES_TOPIC = "/g01/joint_states"
LIFT_M = 0.05
CLAW_TOPIC = "/driver_control/claw"
CLAW_OPEN = 45.0
CLAW_CLOSED = -20.0
CLAW_SETTLE_SEC = 1.0
MOBILE_SPEED_TOPIC = "/mobile_set_speed"
MANUAL_MOVE_TOPIC = "/maincontrol/seer/relative_navigation/manual_move"
MANUAL_MOVE_RESULT_TOPIC = MANUAL_MOVE_TOPIC + "_result"
MANUAL_MOVE_TIMEOUT_SEC = 120.0
MOBILE_SPEED_Y_MPS = -0.05
MOBILE_SPEED_DURATION_SEC = 6
MOBILE_SPEED_RATE_HZ = 10  # 底盘速度指令发布频率（Hz）
BACKUP_DISTANCE_M = 0.35  # 输入 23～25 直接后退的距离（m）
BACKUP_TURN_DEG = {"23": 90, "24": -90, "25": 180}  # 逆时针为正
POST_TURN_RIGHT_M = 0.60  # 输入 25 转向后，沿车身右侧（-Y）移动的距离

# 输入 8、9、22～25 共用速度参数。23～25 在旋转及后续横移前发送转轮预指令。
ALIGN_DISTANCE_M = 0.60     # 对齐后标签在底盘基坐标系中的目标 X（m）
ALIGN_INTERMEDIATE_X_M = 1.60  # 输入 8、9 首轮横移后超过此距离，先靠近再对齐一次
ALIGN_SPEED_MPS = 0.2      # 前后、左右平移速度上限（m/s）
ALIGN_YAW_RADPS = 0.5      # 底盘旋转角速度上限（rad/s）
ALIGN_LINEAR_ACCEL = 0.50   # 平移加速度上限（m/s²）
ALIGN_LINEAR_JERK = 1.0     # 平移加加速度上限（m/s³）
ALIGN_YAW_ACCEL = 0.80      # 旋转角加速度上限（rad/s²）
ALIGN_YAW_JERK = 4.0        # 旋转角加加速度上限（rad/s³）
ALIGN_STEER_SPEED = 0.001   # 每段运动前发送一次转轮预指令（平移 m/s，旋转 rad/s）
ALIGN_STEER_WAIT_SEC = 2.5  # 预指令发出后等待车轮转向的时间（s）

# 较低 TCP 的松爪目标高度，松爪后的动作固定。
RELEASE_Z_M = 0.738       # 输入 2、6、28 低位松爪高度（m）
HIGH_RELEASE_Z_M = 1.033  # 输入 4、14 高位松爪高度（m）
POST_RELEASE_LOWER_M = 0.050  # 松爪后双臂再下降 5 cm
SPREAD_M = 0.08

FORWARD_HEIGHT_M = 0.747  # 输入 10/11、15/16 的高度参数（m）
FORWARD_BODY_PRESETS = {  # 输入 15～20 的预备位只规划 dual_arm_body，沿用对应的起始位和侧板
    "15": "10", "16": "11",
    "17": "10", "18": "11",
    "19": "10", "20": "11",
}
FORWARD_HEIGHT_OVERRIDES_M = {
    "17": 0.719, "18": 0.719,
    "19": 0.599, "20": 0.599,
}
FORWARD_Z_PRESETS = {  # 起始 Z、参数为 0.747 m 时的抬升终点 Z（m）
    "10": (0.983, 1.105),
    "11": (0.688, 1.398),
}
FORWARD_START_X_M = RETREAT_X_M  # 向前搬箱的预备位及左右侧板与放箱位置一致
FORWARD_END_X_M = 0.766
FORWARD_OPEN_Y_M = 0.346  # 左臂取正，右臂取负
FORWARD_CLOSE_M = 0.080   # 每臂内收、外张距离
FORWARD_PRELIFT_M = 0.050  # 向前搬箱内收后先抬高 5 cm 再合爪
FORWARD_DROP_M = 0.050
FORWARD_STACK_BOTTOM_Z_M = 0.429  # 第一层箱底高度（m），不随松爪高度调整
FORWARD_PANEL_THICKNESS_M = 0.040  # 预备位规划时模拟左右箱壁的板厚（m）
FORWARD_STACK_LAYERS = {"10": 2, "11": 1}
PANEL_COMMANDS = {"12": "10", "13": "11"}

CARTESIAN_STEP_M = CART_EEF_STEP
COLLISION_CHECK_STEP_RAD = 0.025
COLLISION_CHECK_STEP_M = 0.005
SYNC_TRANSLATION_TOLERANCE_M = 0.01
MOVEIT_START_TOLERANCE = 0.01
FOLLOWER_JOINT_STEP_RAD = 0.12
CONTROLLER_PERIOD_SEC = 0.01
JOINT_LIMITS_FILE = Path(__file__).resolve().parent / "g01_moveit_config/config/joint_limits.yaml"
SHARED_PATH_JOINTS = TORSO_JOINTS + ARM_JOINTS
MODEL_DIR = Path(__file__).resolve().parent / "arm_dataset/runs/xyz_joint_gru/checkpoints"
TIMEOUT_SEC = 3.0
GREEN = "\033[32m"
RESET = "\033[0m"


@lru_cache(maxsize=1)
def load_pick_model():
    """仅菜单 28 首次使用时加载，其他菜单无需安装 ONNX Runtime。"""
    import onnxruntime as ort

    meta = json.loads((MODEL_DIR / "normalization.json").read_text(encoding="utf-8"))
    if (meta["frame"] != SCENE_FRAME or meta["units"] != "m,rad"
            or tuple(meta["joints"]) != SHARED_PATH_JOINTS):
        raise ValueError("模型坐标系、单位或关节顺序不匹配")
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    nets = [ort.InferenceSession(str(MODEL_DIR / name), options, providers=["CPUExecutionProvider"])
            for name in ("classifier.onnx", "diffusion.onnx", "waist_gru.onnx")]
    if any(net.get_modelmeta().custom_metadata_map.get("run_id") != meta["run_id"] for net in nets):
        raise ValueError("模型与归一化参数的训练批次不一致")
    return meta, *nets


def predict_pick(pose):
    """箱中心 → 分类 → 固定起点 DDIM → 一组 14 轴 IK 初值和概率最高的六位编码。"""
    meta, classifier, diffusion, waist = load_pick_model()
    xyz = position_xyz(pose)
    if not np.isfinite(xyz).all() or box_min_x(pose) < max(BOX_MIN_X_LIMIT_M, meta["min_x"]):
        raise ValueError("箱体坐标无效或最小 X 超限")
    x = ((xyz - meta["mean"]) / meta["std"]).astype(np.float32)[None]
    prob = expit(classifier.run(["logits"], {"xyz": x})[0]).item()
    if not isfinite(prob) or prob < meta["threshold"]:
        raise ValueError(f"分类未通过，成功概率 {prob:.3f}")

    # 菜单 28 使用完整的 14 轴固定构型作为去噪初值。
    lo, hi = np.asarray(meta["bounds"]).T
    initial = np.array(MODEL_FIXED_SEED)
    q = (2 * (initial - lo) / (hi - lo) - 1).astype(np.float32)[None]
    t = np.linspace(0, 1, 1001)
    alpha = np.cos((t + 0.008) / 1.008 * np.pi / 2) ** 2
    alpha = np.maximum(alpha / alpha[0], 1e-6).astype(np.float32)
    for step in range(1000, 0, -50):
        a, prev = alpha[step], alpha[step - 50]
        noise = diffusion.run(["noise"], {"noisy": q, "xyz": x, "t": np.array([step], np.int64)})[0]
        clean = np.clip((q - np.sqrt(1 - a) * noise) / np.sqrt(a), -1, 1)
        q = np.sqrt(prev) * clean + np.sqrt(1 - prev) * noise
    joints = lo + (q[0].astype(float) + 1) * 0.5 * (hi - lo)
    probs = waist.run(["code_probs"], {"xyz_q": np.concatenate((x, q), axis=1)})[0]
    if probs.shape != (1, 64) or not np.isfinite(probs).all() or not np.isfinite(joints).all():
        raise ValueError("模型输出无效")
    return dict(zip(SHARED_PATH_JOINTS, joints.tolist(), strict=True)), f"{np.argmax(probs):06b}"


def box_transform_in_tag(marker_id):
    config = MARKER_CALIBRATIONS[marker_id]
    rotation = Rotation.from_euler("XYZ", config["BOX_RPY_DEG"], degrees=True)
    # 从标签中心指向箱体中心的向量，先在箱体坐标系计算，再转到标签坐标系。
    offset = np.asarray(config["MARKER_FROM_POS_M"]) - np.asarray(BOX_SIZE_M) / 2
    return rotation, rotation.apply(offset)


def make_pose(position, rotation):
    x, y, z = map(float, position)
    qx, qy, qz, qw = rotation.as_quat().tolist()
    return Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(x=qx, y=qy, z=qz, w=qw))


def position_xyz(pose):
    p = pose.position
    return np.array((p.x, p.y, p.z))


def pose_rotation(pose):
    q = pose.orientation
    return Rotation.from_quat((q.x, q.y, q.z, q.w))


def pose_matrix(pose):
    matrix = np.eye(4)
    matrix[:3, :3] = pose_rotation(pose).as_matrix()
    matrix[:3, 3] = position_xyz(pose)
    return matrix


def pick_transfer_moves(prelift_z, release_z):
    """识别后直接算出全部升降距离。调平后两臂高度等于后退前较低的 TCP 高度。"""
    delta = release_z - prelift_z
    moves = [(f"双臂抬升 {LIFT_M * 100:g} cm 后合爪", ((0.0, 0.0, LIFT_M),) * len(ARMS))]
    if delta > 1e-9:
        moves.append((f"双臂补抬 {delta * 100:.2f} cm 至 Z={release_z:.3f} m",
                      ((0.0, 0.0, delta),) * len(ARMS)))
    moves.append(("双臂约束后退并调平", None))
    if delta < -1e-9:
        moves.append((f"双臂下降 {-delta * 100:.2f} cm 至 Z={release_z:.3f} m",
                      ((0.0, 0.0, delta),) * len(ARMS)))
    label, offsets = moves[-1]
    moves[-1] = (label + "后松爪", offsets)
    moves.extend((
        (f"双臂再下降 {POST_RELEASE_LOWER_M * 100:g} cm",
         ((0.0, 0.0, -POST_RELEASE_LOWER_M),) * len(ARMS)),
        (f"双臂各张开 {SPREAD_M * 100:g} cm", ((0.0, SPREAD_M, 0.0), (0.0, -SPREAD_M, 0.0))),
    ))
    return tuple(moves)


class RigidRetreat:
    """以两 TCP 的中点为原点，沿同一刚体路径搬运并调平箱体。"""

    def __init__(self, starts):
        pair = [starts[frame] for _, _, frame, _ in ARMS]
        xyz = np.array([position_xyz(pose) for pose in pair])
        self.origin = xyz.mean(axis=0)
        self.end = np.array([RETREAT_X_M, 0.0, xyz[:, 2].min()])
        left, right = map(pose_rotation, pair)
        baseline = xyz[1] - xyz[0]
        self.span = np.linalg.norm(baseline)
        if not np.isfinite(xyz).all() or self.span < 1e-8:
            raise ValueError("左右 TCP 坐标无效或重合，无法建立搬运坐标系")

        # 保存抬升起点的完整相对变换 T_left^-1 T_right，不预设两臂同向或固定间距。
        self.relative_xyz = left.inv().apply(baseline)
        self.relative_rotation = left.inv() * right

        # 搬运坐标系的 +Y 从左 TCP 指向右 TCP，+X 由两 TCP 的平均 X 方向投影得到。
        y = baseline / self.span
        x_hint = left.as_matrix()[:, 0] + right.as_matrix()[:, 0]
        z = np.cross(x_hint, y)
        if np.linalg.norm(z) < 1e-8:
            raise ValueError("无法从两侧 TCP 的 X 方向和连线确定调平姿态")
        z /= np.linalg.norm(z)
        self.rotation = Rotation.from_matrix(np.column_stack((np.cross(y, z), y, z)))
        self.local_rotations = [self.rotation.inv() * r for r in (left, right)]
        self.rotvec = (self.rotation.inv() * LEVEL_ROTATION).as_rotvec()
        # 平移距离加上旋转弧长是任一 TCP 路程的上界。平滑进度最大斜率为 1.5。
        length = np.linalg.norm(self.end - self.origin) + self.span / 2 * np.linalg.norm(self.rotvec)
        self.steps = max(2, ceil(1.5 * length / CARTESIAN_STEP_M))

    def poses(self, fraction):
        phase = fraction ** 2 * (3 - 2 * fraction)
        center = self.origin + phase * (self.end - self.origin)
        rotation = self.rotation * Rotation.from_rotvec(phase * self.rotvec)
        offset = rotation.apply([0, self.span / 2, 0])
        return {
            frame: make_pose(center + side * offset, rotation * local)
            for (_, _, frame, side), local in zip(ARMS, self.local_rotations)
        }

    def matches(self, actual, fraction):
        desired = self.poses(fraction)
        for frame, target in desired.items():
            pose = actual[frame]
            if not (np.linalg.norm(position_xyz(pose) - position_xyz(target)) <= UNLOAD_PLACE_POSITION_TOLERANCE
                    and (pose_rotation(pose).inv() * pose_rotation(target)).magnitude()
                    <= UNLOAD_PLACE_ORIENTATION_TOLERANCE):
                return False
        # 单独约束右 TCP 在左 TCP 坐标系中的位置和姿态，防止两臂挤压或拉开箱体。
        left, right = (actual[frame] for _, _, frame, _ in ARMS)
        inverse = pose_rotation(left).inv()
        delta = inverse.apply(position_xyz(right) - position_xyz(left))
        rotation_error = self.relative_rotation.inv() * (inverse * pose_rotation(right))
        return (np.linalg.norm(delta - self.relative_xyz) <= UNLOAD_PLACE_POSITION_TOLERANCE
                and rotation_error.magnitude() <= UNLOAD_PLACE_ORIENTATION_TOLERANCE)


def load_extrinsics(arm, base_frame):
    """读取标定头部角度下相机光学坐标系到对应臂基座的变换。"""
    if arm not in ("left", "right") or base_frame != f"{arm[0]}_base_link":
        raise RuntimeError(f"手臂 {arm} 与基座坐标系 {base_frame} 不匹配。")
    try:
        data = json.loads(CALIBRATION_FILE.read_text(encoding="utf-8"))["extrinsics"][arm]
        translation = np.asarray(data["translation_m"], dtype=float)
        quaternion = np.asarray(data["quaternion_xyzw"], dtype=float)
        head_angle = float(data["head_joint_rad"])
        if (translation.shape != (3,) or not np.isfinite(translation).all()
                or quaternion.shape != (4,) or not np.isfinite(quaternion).all()
                or not isfinite(head_angle)):
            raise ValueError("平移、四元数或头部关节角度无效")
        transform = np.eye(4)
        transform[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
        transform[:3, 3] = translation
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise RuntimeError(f"无法从 {CALIBRATION_FILE} 读取 {arm} 臂外参：{error}") from error
    return transform, head_angle


def shifted_pose(pose, offset):
    shifted = deepcopy(pose)
    x, y, z = (position_xyz(pose) + offset).tolist()
    shifted.position = Point(x=x, y=y, z=z)
    return shifted


def robot_state(joints):
    return RobotState(
        is_diff=True,
        joint_state=JointState(name=list(joints), position=list(joints.values())),
    )


def point_time_ns(point):
    return point.time_from_start.sec * 1_000_000_000 + point.time_from_start.nanosec


def forward_box_targets(command):
    """返回预备位和各段绝对 TCP 目标，重规划时仍以基坐标系固定点为准。"""
    start_z, nominal_z = FORWARD_Z_PRESETS[FORWARD_BODY_PRESETS.get(command, command)]
    height = FORWARD_HEIGHT_OVERRIDES_M.get(command, FORWARD_HEIGHT_M)
    release_z = nominal_z + (height - 0.747)
    prelift_z = start_z + FORWARD_PRELIFT_M
    if not isfinite(release_z):
        raise ValueError(f"输入 {command} 的动态高度无效")
    # 高度相等时跳过零距离段，避免浮点误差触发额外的直线规划。
    if math.isclose(release_z, prelift_z, abs_tol=1e-9):
        release_z = prelift_z

    def pair(x, y, z):
        return {frame: make_pose((x, -side * y, z), LEVEL_ROTATION)
                for _, _, frame, side in ARMS}

    x0, x1 = FORWARD_START_X_M, FORWARD_END_X_M
    opened = FORWARD_OPEN_Y_M
    closed = opened - FORWARD_CLOSE_M
    end_z = release_z - FORWARD_DROP_M
    moves = [
        (f"双臂各内收 {FORWARD_CLOSE_M*100:g} cm", pair(x0, closed, start_z)),
        (f"双臂抬高 {FORWARD_PRELIFT_M*100:g} cm 后合爪", pair(x0, closed, prelift_z)),
    ]
    # 持箱时只在较高处前移，低位放箱先前移再下降。
    if release_z > prelift_z:
        moves.append((f"双臂抬升至 Z={release_z:.3f} m", pair(x0, closed, release_z)))
    forward_label = f"双臂前移至 X={x1:.3f} m"
    if release_z < prelift_z:
        moves.append((forward_label, pair(x1, closed, prelift_z)))
        moves.append((f"双臂下降至 Z={release_z:.3f} m 后松爪", pair(x1, closed, release_z)))
    else:
        moves.append((forward_label + " 后松爪", pair(x1, closed, release_z)))
    moves.extend((
        (f"双臂下降 {FORWARD_DROP_M*100:g} cm", pair(x1, closed, end_z)),
        (f"双臂各张开 {FORWARD_CLOSE_M*100:g} cm", pair(x1, opened, end_z)),
    ))
    return pair(x0, opened, start_z), tuple(moves)


def trajectory_state(start, trajectory, point_index):
    joints = trajectory.joint_trajectory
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


def collision_step_sizes(names):
    return np.array([
        COLLISION_CHECK_STEP_M if name in LINEAR_JOINTS else COLLISION_CHECK_STEP_RAD
        for name in names
    ])


def load_path_limits(path):
    """按联动轨迹的关节顺序读取 MoveIt 速度和加速度上限。"""
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    joints = config.get("joint_limits") if isinstance(config, Mapping) else None
    if not isinstance(joints, Mapping):
        raise ValueError(f"{path} 缺少有效的 joint_limits 配置")

    def limits_for(kind):
        values = []
        for name in SHARED_PATH_JOINTS:
            joint = joints.get(name)
            if not isinstance(joint, Mapping) or joint.get(f"has_{kind}_limits") is not True:
                raise ValueError(f"{path} 未配置或未启用 {name} 的 {kind} 限制")
            value = joint.get(f"max_{kind}")
            if type(value) not in (int, float) or not isfinite(value) or value <= 0:
                raise ValueError(f"{path} 中 {name}.max_{kind} 必须为有限正数")
            values.append(value)
        return np.array(values, dtype=float)

    return limits_for("velocity"), limits_for("acceleration")


PATH_VELOCITY_LIMITS, PATH_ACCELERATION_LIMITS = load_path_limits(JOINT_LIMITS_FILE)


def joint_path(times, positions):
    """返回起止斜率为零的关节曲线及各区间的一阶、二阶导数绝对值上界。"""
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
    return path, velocity, acceleration


def time_shared_body_path(times, positions, speed_scale=ARM_SPEED_SCALE):
    """普通联动直线保留原有时间缩放。"""
    path, velocity, acceleration = joint_path(times, positions)
    velocity_limits = speed_scale * PATH_VELOCITY_LIMITS
    acceleration_limits = speed_scale * PATH_ACCELERATION_LIMITS
    scale = max(1.0, float(np.max(velocity / velocity_limits)),
                float(np.sqrt(np.max(acceleration / acceleration_limits))))
    sample_count = ceil(times[-1] * scale / CONTROLLER_PERIOD_SEC)
    return sampled_joint_trajectory(path(np.linspace(0.0, times[-1], sample_count + 1)))


def time_retreat_path(positions):
    """对全部关节统一定时，返回 10 ms 轨迹及各采样点对应的原始路径进度。"""
    if not 0 < ARM_SPEED_SCALE <= 1:
        raise ValueError("ARM_SPEED_SCALE 须在 (0, 1] 内")
    n = len(positions) - 1
    path, d1, d2 = joint_path(np.arange(n + 1), positions)
    vmax = ARM_SPEED_SCALE * PATH_VELOCITY_LIMITS
    amax = ARM_SPEED_SCALE * PATH_ACCELERATION_LIMITS

    # s 为 IK 点序号。每段内 x=(ds/dt)^2 随 s 线性变化，路径加速度为 (x1-x0)/2。
    # 对整段约束 d1*sqrt(x) <= vmax 和 d2*max(x0,x1) + d1*abs(x1-x0)/2 <= amax。
    with np.errstate(divide="ignore"):
        caps = np.minimum((vmax / d1) ** 2, amax / d2).min(axis=1)
    # 即使整段静止，每个区间也至少分配一个控制周期。
    x = np.full(n + 1, 1.0 / CONTROLLER_PERIOD_SEC ** 2)
    x[:-1] = np.minimum(x[:-1], caps)
    x[1:] = np.minimum(x[1:], caps)

    def reachable(i, neighbor):
        # 给定较慢一端的速度平方，求同一区间另一端的允许上限。
        with np.errstate(divide="ignore"):
            return np.min((amax + 0.5 * d1[i] * neighbor) / (d2[i] + 0.5 * d1[i]))

    for i in range(n):
        x[i + 1] = min(x[i + 1], reachable(i, x[i]))
    for i in reversed(range(n)):
        x[i] = min(x[i], reachable(i, x[i + 1]))

    # 按各段恒定路径加速度积分，总时长向上对齐控制周期。
    rates = np.sqrt(x)
    durations = 2 / (rates[:-1] + rates[1:])
    knots = np.r_[0., np.cumsum(durations)]
    count = ceil(knots[-1] / CONTROLLER_PERIOD_SEC)
    t = np.linspace(0., knots[-1], count + 1)
    idx = np.searchsorted(knots[1:], t, side="right").clip(max=n - 1)
    dt = t - knots[idx]
    s = idx + rates[idx] * dt + 0.25 * (x[idx + 1] - x[idx]) * dt ** 2
    s[0], s[-1] = 0., n
    return sampled_joint_trajectory(path(s)), s / n


def sampled_joint_trajectory(samples):
    trajectory = RobotTrajectory()
    trajectory.joint_trajectory.header.frame_id = SCENE_FRAME
    trajectory.joint_trajectory.joint_names = list(SHARED_PATH_JOINTS)
    period_ns = round(CONTROLLER_PERIOD_SEC * 1_000_000_000)
    for index, values in enumerate(samples):
        sec, nanosec = divmod(index * period_ns, 1_000_000_000)
        trajectory.joint_trajectory.points.append(JointTrajectoryPoint(
            positions=values.tolist(), time_from_start=Duration(sec=sec, nanosec=nanosec)
        ))
    return trajectory


def retreat_peaks(trajectory):
    """按下发位置序列差分，返回各关节规划速度、加速度峰值占 YAML 上限的比例。"""
    joints = trajectory.joint_trajectory
    indices = [SHARED_PATH_JOINTS.index(name) for name in joints.joint_names]
    positions = np.asarray([point.positions for point in joints.points])
    velocities = np.diff(positions, axis=0) / CONTROLLER_PERIOD_SEC
    accelerations = np.diff(velocities, axis=0, prepend=0., append=0.) / CONTROLLER_PERIOD_SEC
    v = np.max(np.abs(velocities), axis=0) / PATH_VELOCITY_LIMITS[indices]
    a = np.max(np.abs(accelerations), axis=0) / PATH_ACCELERATION_LIMITS[indices]
    return v, a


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


def make_joint_constraints(group: str, joints: dict[str, float]) -> Constraints:
    """关节目标（dict）→ MoveIt goal_constraints（每个关节一个 JointConstraint）。"""
    c = Constraints()
    c.name = f"{group}_joint_goal"
    for name, pos in joints.items():
        jc = JointConstraint()
        jc.joint_name = name
        jc.position = pos
        jc.tolerance_above = jc.tolerance_below = 1e-5
        jc.weight = 1.0
        c.joint_constraints.append(jc)
    return c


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


def read_marker_pose(node, target_id, topic):
    result = read_marker_poses(node, (target_id,), topic)
    return result.get(target_id)


def read_marker_poses(node, target_ids, topic):
    """按 ID 分开采样，返回所有采满样本的标签位姿。"""
    samples = {i: [] for i in target_ids}
    mismatched_frame = None

    def on_poses(msg):
        nonlocal mismatched_frame
        if len(msg.data) % 8:
            return
        source_frame = msg.layout.dim[0].label if msg.layout.dim else ""
        if source_frame != CAMERA_FRAME:
            mismatched_frame = source_frame or "未标记"
            return
        # Both marker topics pack [x, y, z, qx, qy, qz, qw, id] for each tag.
        seen = set()
        for start in range(0, len(msg.data), 8):
            *pose, marker_id = msg.data[start:start + 8]
            if marker_id not in samples or marker_id in seen or not all(map(isfinite, pose)):
                continue
            try:
                rotation = Rotation.from_quat(pose[3:])
            except ValueError:
                continue
            samples[marker_id].append((pose[:3], rotation))
            seen.add(marker_id)

    subscription = node.create_subscription(Float64MultiArray, topic, on_poses, 1)
    try:
        deadline = monotonic() + TIMEOUT_SEC
        while rclpy.ok():
            remaining = deadline - monotonic()
            if remaining <= 0:
                break
            rclpy.spin_once(node, timeout_sec=remaining)
            # 只等待实际出现过的标签，避免单标签场景每次都等到超时。
            if any(samples.values()) and all(not rows or len(rows) >= MARKER_SAMPLE_COUNT for rows in samples.values()):
                break
    finally:
        node.destroy_subscription(subscription)

    poses = {}
    for marker_id, records in samples.items():
        if len(records) < MARKER_SAMPLE_COUNT:
            if records:
                node.get_logger().warning(f"标签 {marker_id} 样本不足 {len(records)}/{MARKER_SAMPLE_COUNT}，跳过")
            continue
        positions, rotations = zip(*records)
        position = np.median(positions, axis=0)
        rotation = Rotation.concatenate(rotations).mean()
        poses[marker_id] = make_pose(position, rotation)
        node.get_logger().info(f"已从 {topic} 汇总标签 {marker_id} 的 {len(records)} 条有效位姿")
    if not poses:
        if mismatched_frame is not None:
            node.get_logger().error(f"{topic} 的坐标系为 {mismatched_frame}，要求 {CAMERA_FRAME}。")
        node.get_logger().error(f"{topic} 中没有目标标签采满 {MARKER_SAMPLE_COUNT} 条有效位姿")
    return poses


def marker_and_box_poses(transform, rotation_in_tag, center_in_tag):
    tag_xyz = transform[:3, 3]
    tag_rotation = Rotation.from_matrix(transform[:3, :3])
    center = tag_xyz + tag_rotation.apply(center_in_tag)
    return make_pose(tag_xyz, tag_rotation), make_pose(center, tag_rotation * rotation_in_tag)


def box_min_x(pose):
    """原始箱体三个局部半轴在基坐标系 X 轴上的投影长度之和即为 X 半宽。"""
    half_width = np.abs(pose_rotation(pose).as_matrix()[0]) @ np.asarray(BOX_SIZE_M) / 2
    return pose.position.x - half_width


def box_collision_object(object_id, pose):
    collision = CollisionObject(id=object_id, operation=CollisionObject.ADD)
    collision.header.frame_id = SCENE_FRAME
    collision.pose = pose
    dimensions = [round(size + 2 * padding, 3) for size, padding in zip(BOX_SIZE_M, PADDING_PER_SIDE_M)]
    collision.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=dimensions)]
    collision.primitive_poses = [make_pose((0.0, 0.0, 0.0), Rotation.identity())]
    return collision


def forward_side_panels(command):
    """按输入 2 放置第一层时的箱底高度，在取箱位置生成左右侧板。"""
    # 调平后箱体局部 X、Y、Z 分别对应基座的高度、宽度、进深。
    box_height, width, depth = BOX_SIZE_M
    height = box_height * FORWARD_STACK_LAYERS[FORWARD_BODY_PRESETS.get(command, command)]
    panels = []
    for name, sign in (("left", 1), ("right", -1)):
        panel = CollisionObject(id=f"forward_box_side_{name}", operation=CollisionObject.ADD)
        panel.header.frame_id = SCENE_FRAME
        center = (FORWARD_START_X_M, sign * width / 2, FORWARD_STACK_BOTTOM_Z_M + height / 2)
        panel.pose = make_pose(center, Rotation.identity())
        panel.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,
                                           dimensions=[depth, FORWARD_PANEL_THICKNESS_M, height])]
        panel.primitive_poses = [Pose(orientation=Quaternion(w=1.0))]
        panels.append(panel)
    return panels


def box_markers(collision):
    """拆分显示箱体和六个扩展区，MoveIt 仍按一个完整长方体检查碰撞。"""
    markers = MarkerArray()
    if collision is None:
        markers.markers.append(Marker(action=Marker.DELETEALL))
        return markers

    rotation = pose_rotation(collision.pose)
    size = list(BOX_SIZE_M)

    def add_region(name, index, offset, rgb):
        marker = Marker(ns=f"{collision.id}/{name}", id=index, type=Marker.CUBE, action=Marker.ADD)
        marker.header = collision.header
        marker.pose = shifted_pose(collision.pose, rotation.apply(offset))
        marker.scale = Vector3(x=size[0], y=size[1], z=size[2])
        marker.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=BOX_ALPHA)
        markers.markers.append(marker)

    add_region("box", 0, (0.0, 0.0, 0.0), BOX_RGB)
    # 逐轴扩展，后续方向覆盖前面已加宽的边长，棱角处不重复填充。
    for axis, outer in enumerate(collision.primitives[0].dimensions):
        inner = size[axis]
        padding = (outer - inner) / 2
        if padding <= 0:
            continue
        size[axis] = padding
        for side in (-1, 1):
            offset = [0.0, 0.0, 0.0]
            offset[axis] = side * (inner + padding) / 2
            add_region("padding_" + "xyz"[axis], int(side > 0), offset, PADDING_RGB)
        size[axis] = outer
    return markers


def alignment_offsets(marker, *, aruco=False):
    """返回本次观测在当前基坐标系下的 yaw、横移和纵移偏差。"""
    x, y, _ = position_xyz(marker)
    axis = [-1., 0., 0.] if aruco else [0., -1., 0.]
    dx, dy, _ = pose_rotation(marker).apply(axis)
    if not all(map(isfinite, (x, y, dx, dy))) or math.hypot(dx, dy) < 1e-6:
        raise ValueError("标签位置无效或对齐轴在基座 XY 平面上的投影过短")
    yaw = math.atan2(-dx, dy)  # 从基座 +Y 转向标签对齐轴的投影，逆时针为正
    return yaw, y, x - ALIGN_DISTANCE_M


def alignment_profile(distance, speed, accel, jerk):
    """离散余弦加减速，含匀速段。每条指令保持一个周期，积分等于指定距离或角度。"""
    if not isfinite(distance) or not all(isfinite(v) and v > 0 for v in (speed, accel, jerk)):
        raise ValueError("对齐距离或速度参数无效")
    if abs(distance) < 1e-9:
        return []
    dt = 1.0 / MOBILE_SPEED_RATE_HZ
    # 两侧斜坡的面积之和等效于一段等长的匀速运动。短距离自动降低峰值。
    length = abs(distance)
    duration = max(length / speed, math.sqrt(math.pi * length / (2 * accel)),
                   (math.pi**2 * length / (2 * jerk)) ** (1 / 3))
    ticks = ceil(duration / dt)
    peak = distance / (ticks * dt)
    ramp_time = max(math.pi * abs(peak) / (2 * accel),
                    math.pi * math.sqrt(abs(peak) / (2 * jerk)))
    count = min(ticks, ceil(ramp_time / dt))
    ramp = [peak * (1 - math.cos(math.pi * (i + 0.5) / count)) / 2 for i in range(count)]
    return ramp + [peak] * (ticks - count) + ramp[::-1]


def combined_alignment_profile(marker, yaw):
    """按车身坐标系的恒定速度比例同步平移、旋转，共用一条平滑进度曲线。"""
    x, y, _ = position_xyz(marker)
    # 目标底盘原点在初始坐标系中的位置。最终朝向为 yaw，标签应在正前方。
    dx = x - ALIGN_DISTANCE_M * math.cos(yaw)
    dy = y - ALIGN_DISTANCE_M * math.sin(yaw)
    # 车身随旋转改变方向。对平面刚体运动积分取逆，求车身系速度的积分。
    half = yaw / 2
    scale = half / math.sin(half) if half else 1.0
    vx = scale * (math.cos(half) * dx + math.sin(half) * dy)
    vy = scale * (-math.sin(half) * dx + math.cos(half) * dy)
    length = math.hypot(vx, vy)
    limits = []
    if length >= 1e-9:
        limits.append((ALIGN_SPEED_MPS / length, ALIGN_LINEAR_ACCEL / length, ALIGN_LINEAR_JERK / length))
    if abs(yaw) >= 1e-9:
        limits.append((ALIGN_YAW_RADPS / abs(yaw), ALIGN_YAW_ACCEL / abs(yaw), ALIGN_YAW_JERK / abs(yaw)))
    if not limits:
        return []
    rates = alignment_profile(1., *(min(column) for column in zip(*limits)))
    # 与分段对齐一致，底盘平移指令反向，旋转同向。
    return [Twist(linear=Vector3(x=float(-vx * r), y=float(-vy * r)),
                  angular=Vector3(z=float(yaw * r))) for r in rates]


def alignment_twist(axis, speed):
    # 旋转保持原方向，前后和左右平移取反，转轮预指令也遵循此规则。
    msg = Twist()
    if axis == "yaw":
        msg.angular.z = float(speed)
    else:
        setattr(msg.linear, axis, -float(speed))
    return msg


def manual_move_payload(command):
    """每条指令只允许一个方向，正负号由方向决定。"""
    directions = {
        "前": ("x", 1), "前进": ("x", 1), "w": ("x", 1),
        "后": ("x", -1), "后退": ("x", -1), "s": ("x", -1),
        "左": ("y", 1), "左移": ("y", 1), "a": ("y", 1),
        "右": ("y", -1), "右移": ("y", -1), "d": ("y", -1),
        "逆时针": ("angle", 1), "左转": ("angle", 1), "q": ("angle", 1),
        "顺时针": ("angle", -1), "右转": ("angle", -1), "e": ("angle", -1),
    }
    match = re.fullmatch(r"([^\d.\s]+)\s*([0-9]+(?:\.[0-9]*)?|\.[0-9]+)\s*(cm|厘米|m|米|°|度)?",
                         command.strip().lower())
    if not match or match[1] not in directions:
        raise ValueError("方向或数值无效，例如 前 0.1、左移 10cm、顺时针 90")
    key, sign = directions[match[1]]
    value, unit = float(match[2]), match[3]
    if key == "angle":
        if unit not in (None, "°", "度"):
            raise ValueError("旋转角度请用度")
    elif unit in ("cm", "厘米"):
        value /= 100
    elif unit not in (None, "m", "米"):
        raise ValueError("平移距离请用米或厘米")
    if not isfinite(value) or value <= 0:
        raise ValueError("请输入有限正数")
    return {key: sign * value}


def manual_move_state(raw):
    """只识别明确的状态词，不把受理、数字状态码或未知回执当成成功。"""
    try:
        data = json.loads(raw)
    except json.JSONDecodeError:
        data = raw
    if isinstance(data, dict):
        if data.get("running") is True or data.get("finished") is False or data.get("done") is False:
            return "running"
        data = next((data[k] for k in ("status", "state", "phase", "result") if k in data), None)
    if not isinstance(data, str):
        return None
    status = data.strip().lower()
    if status in ("running", "executing", "in_progress", "moving", "执行中", "移动中"):
        return "running"
    if status in ("failed", "failure", "error", "aborted", "rejected", "canceled", "cancelled",
                  "失败", "执行失败", "已取消"):
        return "failed"
    if status in ("success", "succeeded", "成功", "执行成功"):
        return "success"
    if status in ("finished", "done", "completed", "完成", "已完成", "执行结束"):
        return "finished"
    return None


class BoxNode(Node):
    use_model = False

    def __init__(self, sim=False):
        super().__init__("aruco_box_obstacle")
        self.sim = sim
        self.fixed_seed = False
        requested = self.declare_parameter("marker_id", -1).value
        if self.sim:
            if requested not in (-1, SIM_MARKER_ID):
                self.get_logger().warning(f"--sim 固定使用标签 {SIM_MARKER_ID}，忽略 marker_id={requested}")
            requested = SIM_MARKER_ID
        self.marker_ids = DEFAULT_MARKER_IDS if requested == -1 else (requested,)
        for marker_id in self.marker_ids:
            if marker_id not in MARKER_CALIBRATIONS:
                raise ValueError(f"标签 {marker_id} 未配置箱体标定参数")
        self.select_marker(self.marker_ids[0])
        if self.sim:
            self.get_logger().info(f"--sim：使用标签 {self.marker_id} 在 {CAMERA_FRAME} 下的固定位姿；运动仍由 MoveIt 执行")
        self.tf_broadcaster = TransformBroadcaster(self)
        self.box_marker_pub = self.create_publisher(
            MarkerArray, BOX_MARKER_TOPIC, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.scene_boxes = {}
        self.pick_obstacles = ()  # 识别时的箱体快照，仅供预备位规划使用
        self.box_regions = None
        self.region_timer = self.create_timer(1.0, self.refresh_box_regions)
        self.frame_poses = {}
        self.box_collision = None
        self.pick_moves = {}
        self.grasp_boxes = {}
        self.tf_timer = self.create_timer(TF_PUBLISH_PERIOD_SEC, self.publish_tfs)
        self.scene_client = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        self.ik_client = self.create_client(GetPositionIK, "compute_ik")
        self.plan_client = ActionClient(self, MoveGroup, "move_action")
        self.cartesian_client = self.create_client(GetCartesianPath, "compute_cartesian_path")
        self.validity_client = self.create_client(GetStateValidity, "check_state_validity")
        self.fk_client = self.create_client(GetPositionFK, "compute_fk")
        self.execution_client = ActionClient(self, ExecuteTrajectory, "execute_trajectory")
        self.head_publisher = self.create_publisher(Float32, HEAD_COMMAND_TOPIC, 10)
        self.claw_publisher = self.create_publisher(Float32, CLAW_TOPIC, 10)
        self.mobile_speed_publisher = self.create_publisher(Twist, MOBILE_SPEED_TOPIC, 10)
        self.manual_move_publisher = self.create_publisher(String, MANUAL_MOVE_TOPIC, 1)
        self.manual_move_results = None
        self.manual_move_subscription = self.create_subscription(
            String, MANUAL_MOVE_RESULT_TOPIC, self.on_manual_move_result, 10)

    def select_marker(self, marker_id):
        self.marker_id = marker_id
        self.tag_frame = f"aruco_{marker_id}"
        self.box_rotation_in_tag, self.box_center_in_tag = box_transform_in_tag(marker_id)

    def marker_and_box(self, transform):
        return marker_and_box_poses(transform, self.box_rotation_in_tag, self.box_center_in_tag)

    def marker_transforms(self, camera_markers, joints):
        log = self.get_logger()
        links = [HEAD_LINK, *GRASP_BASE_FRAMES.values(), *TARGET_FRAMES[1:]]
        current = self.forward_poses(joints, links)
        if current is None:
            log.error("无法使用实测关节状态计算头部和双臂基座的 FK。")
            return None

        scene_from_head = pose_matrix(current[HEAD_LINK])
        base_from_camera = {}
        for base_frame in GRASP_BASE_FRAMES.values():
            arm = "left" if base_frame == "l_base_link" else "right"
            try:
                calibrated_base_from_camera, calibrated_angle = load_extrinsics(arm, base_frame)
            except RuntimeError as error:
                log.error(str(error))
                return None
            calibrated = self.forward_poses({**joints, HEAD_JOINT: calibrated_angle}, [HEAD_LINK, base_frame])
            if calibrated is None:
                log.error(f"无法计算 {base_frame} 在标定头部角度 {calibrated_angle:.6f} rad 时的 FK。")
                return None

            scene_from_base = pose_matrix(current[base_frame])
            base_from_head = np.linalg.solve(scene_from_base, scene_from_head)
            calibrated_base_from_head = np.linalg.solve(pose_matrix(calibrated[base_frame]),
                                                        pose_matrix(calibrated[HEAD_LINK]))
            head_delta = Rotation.from_matrix(calibrated_base_from_head[:3, :3].T @ base_from_head[:3, :3]).magnitude()
            if abs(head_delta - abs(joints[HEAD_JOINT] - calibrated_angle)) > 1e-3:
                log.error(f"{base_frame} 的 FK 头部转角与实测关节角不一致，请检查 MoveIt 的 head_joint 模型。")
                return None

            head_from_camera = np.linalg.solve(calibrated_base_from_head, calibrated_base_from_camera)
            base_from_camera[base_frame] = base_from_head @ head_from_camera
            log.info(f"{base_frame} 使用头部标定角 {calibrated_angle:.6f} rad，实测角 {joints[HEAD_JOINT]:.6f} rad。")

        # 与场景碰撞箱和标签 TF 一致，用右臂标定将所有标签中心转换到机器人基坐标系。
        scene_from_camera = pose_matrix(current["r_base_link"]) @ base_from_camera["r_base_link"]
        transforms = {i: scene_from_camera @ pose_matrix(pose) for i, pose in camera_markers.items()}
        heights = {i: transform[2, 3] for i, transform in transforms.items()}
        marker_id = max(heights, key=heights.get)
        summary = "，".join(f"标签 {i} Z={z:.4f} m" for i, z in heights.items())
        log.info(f"[{SCENE_FRAME}] {summary}，选择标签 {marker_id}")

        return marker_id, transforms, current, base_from_camera

    def box_poses(self, camera_markers, joints):
        result = self.marker_transforms(camera_markers, joints)
        if result is None:
            return None
        marker_id, transforms, current, base_from_camera = result
        scene_poses = {}
        too_close = False
        for tag_id, transform in transforms.items():
            pair = marker_and_box_poses(transform, *box_transform_in_tag(tag_id))
            scene_poses[tag_id] = pair
            min_x = box_min_x(pair[1])
            print(f"[{SCENE_FRAME}] 标签 {tag_id} 原始箱体最小 X = {min_x:.6f} m（不含保护层）")
            if min_x < BOX_MIN_X_LIMIT_M:
                self.get_logger().error(
                    f"标签 {tag_id} 箱体最小 X={min_x:.6f} m，小于 {BOX_MIN_X_LIMIT_M:g} m，"
                    "本次所有箱体均不添加，停止识别")
                too_close = True
        if too_close:
            return None

        self.select_marker(marker_id)
        camera_from_marker = pose_matrix(camera_markers[marker_id])
        scene_from_marker = transforms[marker_id]
        other_boxes = {i: pair[1] for i, pair in scene_poses.items() if i != marker_id}
        arm_poses = {}
        grasp_boxes = {}
        for grasp_frame, base_frame in GRASP_BASE_FRAMES.items():
            base_from_marker = base_from_camera[base_frame] @ camera_from_marker
            arm_poses[base_frame] = self.marker_and_box(base_from_marker)
            grasp_boxes[grasp_frame] = self.marker_and_box(pose_matrix(current[base_frame]) @ base_from_marker)[1]
        poses = {SCENE_FRAME: scene_poses[marker_id], **arm_poses}
        for frame in TARGET_FRAMES[1:]:
            poses[frame] = self.marker_and_box(np.linalg.solve(pose_matrix(current[frame]), scene_from_marker))
        return poses, grasp_boxes, other_boxes

    def move_to_recognition(self, lift_m, confirm):
        target = {"body_joint1": lift_m, "body_joint2": 0.0}
        label = "腰部和升降归零" if lift_m == 0 else f"移动到识别位（腰部 0°，升降 {lift_m:g} m）"
        log = self.get_logger()

        def arrived(state):
            return (abs(state["body_joint1"] - lift_m) <= 0.001
                    and abs(state["body_joint2"]) <= math.radians(0.1))

        current = self.read_joints()
        if current is None:
            return False
        if arrived(current):
            return True
        if confirm is not None:
            if not confirm(f"按回车{label}，输入 q 退出："):
                return False
            current = self.read_joints()
            if current is None:
                return False
            if arrived(current):
                return True
        trajectory = self.plan_joint_motion(current, target, "body", TORSO_JOINTS)
        if trajectory is None or not self.validate_path(trajectory, current):
            log.error(f"{label}规划或碰撞检查失败，停止执行")
            return False
        if not self.execution_client.wait_for_server(timeout_sec=TIMEOUT_SEC):
            log.error("execute_trajectory 动作服务不可用")
            return False
        if not self.execute_trajectory(trajectory, label, current):
            return False
        measured = self.read_joints()
        if measured is None or not arrived(measured):
            log.error("升降或腰部未到达目标位置，停止执行")
            return False
        return True

    def detect_box_poses(self, *, target_id=None):
        if self.sim:
            detections = {SIM_MARKER_ID: make_pose(SIM_MARKER_XYZ_M, Rotation.from_rotvec(SIM_MARKER_ROTVEC_RAD))}
        else:
            ids = self.marker_ids if target_id is None else (target_id,)
            detections = read_marker_poses(self, ids, MARKER_TOPIC)
        if not detections:
            return
        joints = self.read_joints()
        if joints is None:
            return
        return self.box_poses(detections, joints)

    def read_head_position(self, target=None):
        """读取新的电机反馈，指定目标时等待实测角度进入容差范围。"""
        from pkg_msg_define.msg import MotorRuntimeInfo

        position = None

        def on_head(msg):
            nonlocal position
            position = msg.position

        subscription = self.create_subscription(
            MotorRuntimeInfo, HEAD_FEEDBACK_TOPIC, on_head, qos_profile_sensor_data)
        try:
            deadline = monotonic() + (TIMEOUT_SEC if target is None else HEAD_WAIT_SEC)
            while rclpy.ok() and (remaining := deadline - monotonic()) > 0:
                rclpy.spin_once(self, timeout_sec=remaining)
                if position is None or not isfinite(position):
                    continue
                if target is None or abs(position - target) <= HEAD_TOLERANCE_RAD:
                    return position
            if target is None:
                self.get_logger().error("未收到有效头部位置反馈，不发送头部指令，停止识别")
            else:
                self.get_logger().error(f"头部未到位，目标 {target:.3f} rad，最后反馈 {position}，停止识别")
            return None
        finally:
            self.destroy_subscription(subscription)

    def add_box(self, lift_m=0.0, confirm=None, *, head_target=None):
        if not self.scene_client.wait_for_service(timeout_sec=TIMEOUT_SEC):
            self.get_logger().error("MoveIt 的 apply_planning_scene 服务不可用")
            return

        if head_target is not None and not self.sim:
            if confirm is not None and not confirm(
                    f"按回车检查并调整头部至 {head_target:.3f} rad、腰部归零、升降至 {lift_m:g} m，输入 q 取消："):
                return
            confirm = None  # 已一起确认头部和躯干运动
            position = self.read_head_position()
            if position is None:
                return
            if abs(position - head_target) <= HEAD_TOLERANCE_RAD:
                self.get_logger().info(f"头部已到位，实测 {position:.6f} rad，跳过发送")
            else:
                self.head_publisher.publish(Float32(data=head_target))
                self.get_logger().info(f"已向 {HEAD_COMMAND_TOPIC} 发送头部目标 {head_target:.3f} rad")

        if not self.move_to_recognition(lift_m, confirm):
            return
        if head_target is not None and not self.sim:
            position = self.read_head_position(head_target)
            if position is None:
                return
            self.get_logger().info(f"识别前确认头部到位，实测 {position:.6f} rad")

        result = self.detect_box_poses()
        if result is None:
            return
        poses, grasp_boxes, other_boxes = result
        for frame, (marker_pose, pose) in poses.items():
            tag = marker_pose.position
            p = pose.position
            q = pose.orientation
            print(
                f"{GREEN}[{frame}] 标签 {self.marker_id} xyz (m) "
                f"({tag.x:.4f}, {tag.y:.4f}, {tag.z:.4f})，"
                f"箱中心 xyz (m) ({p.x:.4f}, {p.y:.4f}, {p.z:.4f})，"
                f"箱体四元数 xyzw ({q.x:.4f}, {q.y:.4f}, {q.z:.4f}, {q.w:.4f}){RESET}"
            )

        # 旋转矩阵的每一列是二维码对应正轴在基坐标系中的单位向量。
        marker_pose = poses[SCENE_FRAME][0]
        axes = pose_rotation(marker_pose).as_matrix()
        print(f"[{SCENE_FRAME}] {self.tag_frame} 二维码各轴实际指向")
        print("二维码坐标轴 | 接近基坐标系方向 | 偏差")
        for axis, direction in zip("XYZ", axes.T):
            index = np.argmax(np.abs(direction))
            component = direction[index]
            nearest = ("+" if component >= 0 else "-") + "XYZ"[index]
            angle = math.degrees(math.acos(min(1.0, abs(component))))
            print(f"     +{axis}      |        {nearest}        | {angle:.2f}°")

        if self.apply_box(*poses[SCENE_FRAME], grasp_boxes, other_boxes):
            if self.box_marker_pub.get_subscription_count() == 0:
                self.get_logger().warning(
                    f"未检测到分区显示订阅，请在 RViz 添加 MarkerArray，话题选择 {BOX_MARKER_TOPIC}。")
            print(f"{GREEN}已更新 {len(self.scene_boxes)} 个箱体障碍物，抓取标签 {self.marker_id}，发布 TF {SCENE_FRAME} → "
                  f"{', '.join(self.frame_poses)}{RESET}")
            return True

    def apply_box(self, marker_pose, box_pose, grasp_boxes, other_boxes):
        # 目标箱和其余识别箱分别保留 ID，接近时按 ID 批量移除。
        collision = box_collision_object(BOX_ID, box_pose)
        boxes = {BOX_ID: collision}
        for marker_id, pose in other_boxes.items():
            object_id = f"{BOX_ID}_{marker_id}"
            boxes[object_id] = box_collision_object(object_id, pose)
        frames = {self.tag_frame: marker_pose}
        for frame, offset in GRASP_OFFSETS.items():
            box = grasp_boxes[frame]
            frames[frame] = shifted_pose(box, pose_rotation(box).apply(offset))
        heights = [frames[frame].position.z for _, _, frame, _ in ARMS]
        if not all(map(isfinite, heights)):
            self.get_logger().error("抓取高度无效，停止识别")
            return False
        prelift_z = min(heights) + LIFT_M
        stale = [CollisionObject(id=key, operation=CollisionObject.REMOVE)
                 for key in self.scene_boxes if key not in boxes]
        if not self.apply_scene(*stale, *boxes.values()):
            self.box_collision = None
            self.grasp_boxes.clear()
            self.frame_poses.clear()
            return False
        self.box_collision = collision
        self.pick_obstacles = tuple(boxes.values())
        self.grasp_boxes = grasp_boxes
        self.frame_poses = frames
        self.pick_moves = {}
        for commands, z in (("2、6、28", RELEASE_Z_M), ("4、14", HIGH_RELEASE_Z_M)):
            moves = pick_transfer_moves(prelift_z, z)
            self.pick_moves[z] = moves
            self.get_logger().info(f"识别后确定输入 {commands} 的动作，预抬后较低 TCP Z={prelift_z:.4f} m，"
                                   f"松爪 Z={z:.4f} m，{' → '.join(label for label, _ in moves)}")
        self.publish_tfs()
        return True

    def refresh_box_regions(self):
        # 兼容识别后才打开 RViz 的普通订阅者，并在 TF 可用后补发。
        if self.box_regions is not None:
            self.box_marker_pub.publish(self.box_regions)

    def publish_tfs(self):
        if not self.frame_poses:
            return
        stamp = self.get_clock().now().to_msg()
        transforms = []
        for frame, pose in self.frame_poses.items():
            position = pose.position
            transform = TransformStamped(child_frame_id=frame)
            transform.header.frame_id = SCENE_FRAME
            transform.header.stamp = stamp
            transform.transform.translation = Vector3(x=position.x, y=position.y, z=position.z)
            transform.transform.rotation = pose.orientation
            transforms.append(transform)
        self.tf_broadcaster.sendTransform(transforms)

    def wait_result(self, future, label, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            self.get_logger().error(f"{label}超时")
        elif future.exception() is not None:
            self.get_logger().error(f"{label}失败：{future.exception()}")
        else:
            return future.result()
        return None

    def call_service(self, client, request, timeout=TIMEOUT_SEC):
        if not client.wait_for_service(timeout_sec=TIMEOUT_SEC):
            self.get_logger().error(f"服务 {client.srv_name} 不可用")
            return None
        future = client.call_async(request)
        result = self.wait_result(future, client.srv_name, timeout)
        if not future.done():
            future.cancel()
        return result

    def _spin_until(self, future, timeout):
        result = self.wait_result(future, "MoveIt 服务响应", timeout)
        if not future.done():
            future.cancel()
        return result is not None

    def read_joints(self):
        required = ARM_JOINTS + BODY_JOINTS
        joints = None

        def on_joints(msg):
            nonlocal joints
            positions = dict(zip(msg.name, msg.position))
            if all(name in positions and isfinite(positions[name]) for name in required):
                joints = {name: positions[name] for name in required}

        subscription = self.create_subscription(
            JointState, JOINT_STATES_TOPIC, on_joints, qos_profile_sensor_data
        )
        try:
            deadline = monotonic() + TIMEOUT_SEC
            while joints is None and rclpy.ok() and (remaining := deadline - monotonic()) > 0:
                rclpy.spin_once(self, timeout_sec=remaining)
        finally:
            self.destroy_subscription(subscription)
        if joints is None:
            self.get_logger().error(f"{JOINT_STATES_TOPIC} 没有完整的 G01 关节状态")
        return joints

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

    def plan_joint_motion(self, current, target, group, names, *, obstacles=()):
        # The plan-only branch of grasp_actor._move_once.
        log = self.get_logger()
        if not self.plan_client.wait_for_server(timeout_sec=10.0):
            log.error("动作 move_action 不可用")
            return None
        goal = MoveGroup.Goal()
        goal.planning_options.plan_only = True
        if obstacles:
            # MoveGroup 在场景副本上规划，不向全局场景恢复已移除的箱体。
            diff = goal.planning_options.planning_scene_diff
            diff.is_diff = True
            diff.robot_state.is_diff = True
            diff.world.collision_objects = list(obstacles)
        plan = goal.request
        plan.group_name = group
        plan.planner_id = PLANNER_ID
        plan.start_state = robot_state(current)
        plan.goal_constraints = [make_joint_constraints(group, {name: target[name] for name in names})]
        plan.num_planning_attempts = 1 if self.use_model else 50
        plan.allowed_planning_time = PLAN_TIME_SEC
        plan.max_velocity_scaling_factor = ARM_SPEED_SCALE
        plan.max_acceleration_scaling_factor = ARM_SPEED_SCALE
        send_future = self.plan_client.send_goal_async(goal)
        if not self._spin_until(send_future, 15.0) or not send_future.result().accepted:
            log.error("move_action 目标被拒绝或超时")
            return None
        result_future = send_future.result().get_result_async()
        if not self._spin_until(result_future, PLAN_TIME_SEC + 30.0):
            log.error("move_action 结果超时")
            return None
        result = result_future.result()
        code = result.result.error_code.val if result.result else None
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            error_name = _moveit_error_name(code) if code is not None else "None"
            log.error(f"move_action 状态失败: {result.status} (GoalStatus)，"
                      f" MoveItErrorCodes={code}({error_name})")
            return None
        if code != MoveItErrorCodes.SUCCESS:
            error_name = _moveit_error_name(code) if code is not None else "None"
            log.error(f"MoveIt 错误码: {code} ({error_name})")
            return None
        trajectory = result.result.planned_trajectory
        return trajectory if self.valid_trajectory(trajectory, names) else None

    def valid_trajectory(self, trajectory, names):
        joints = trajectory.joint_trajectory
        valid = (
            sorted(joints.joint_names) == sorted(names)
            and len(joints.points) >= 2
            and point_time_ns(joints.points[0]) >= 0
            and all(len(p.positions) == len(names) and all(map(isfinite, p.positions))
                    for p in joints.points)
            and all(point_time_ns(b) > point_time_ns(a) for a, b in zip(joints.points, joints.points[1:]))
        )
        if not valid:
            self.get_logger().error("MoveIt 返回了无效轨迹")
        return valid

    def plan_cartesian_line(
        self,
        group: str,
        link: str,
        end_pose: Pose,
        *,
        speed_scale: float = ARM_SPEED_SCALE,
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
                SRDF 规划组，例如 ``left_arm``、``left_body``。
            link:
                沿直线运动的末端 link，例如 ``l_box`` 或 ``r_box``。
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
            if verbose or self.use_model:
                error_name = (
                    _moveit_error_name(last_code)
                    if last_code is not None
                    else "timeout"
                )
                log.error(
                    f"[{group}] 笛卡尔直线 {attempts} 次规划均未达标："
                    f"fraction={last_fraction:.3f}, 要求 ≥ {min_fraction}, "
                    f"error_code={last_code}({error_name}), "
                    f"total={(time.monotonic() - total_t0) * 1000.0:.3f} ms"
                )
            return None

        scale = _clamp01(speed_scale)
        if scale > 0.0 and abs(scale - 1.0) > 1e-6:
            scale_joint_trajectory_speed(trajectory, scale)

        return trajectory

    def plan_cartesian(self, start, targets, cache=None, *, speed_scale=ARM_SPEED_SCALE):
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

    def forward_poses(self, state, links):
        request = GetPositionFK.Request()
        request.header.frame_id = SCENE_FRAME
        request.fk_link_names = links
        request.robot_state = robot_state(state)
        response = self.call_service(self.fk_client, request)
        if response is None or response.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        poses = {
            link: stamped.pose for link, stamped in zip(response.fk_link_names, response.pose_stamped)
            if stamped.header.frame_id == SCENE_FRAME
        }
        return poses if all(link in poses for link in links) else None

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
                    if self.use_model:
                        self.get_logger().error(f"联动直线 {follow_group} 跟随 IK 失败，进度 {progress:.1%}")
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
                             *, speed_scale=ARM_SPEED_SCALE):
        for use_body in (next(self.model_modes),) if self.use_model else (False, True):
            if use_body:
                path = self.plan_shared_body_line(start, starts, targets, *ARMS, speed_scale=speed_scale)
            else:
                path = self.plan_cartesian(start, targets, cache, speed_scale=speed_scale)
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

    def tcp_poses(self, state):
        poses = self.forward_poses(state, [link for _, link, _, _ in ARMS])
        if poses is None:
            return None
        return {frame: poses[link] for _, link, frame, _ in ARMS}

    def retreat_candidates(self, start, retreat):
        # 优先固定躯干，联动时由左臂主导。
        for use_body in (next(self.model_modes),) if self.use_model else (False, True):
            result = self.plan_rigid_retreat(start, retreat, ARMS, use_body)
            if result is None:
                continue
            trajectory, progress = result
            v, a = retreat_peaks(trajectory)
            if not (np.all(v <= ARM_SPEED_SCALE + 1e-8) and np.all(a <= ARM_SPEED_SCALE + 1e-8)):
                self.get_logger().error("后退采样轨迹超过关节速度或加速度上限，放弃该候选")
                continue
            if self.validate_path(trajectory, start, retreat=retreat, progress=progress):
                yield trajectory

    def plan_rigid_retreat(self, start, retreat, order, use_body):
        state = dict(start)
        positions = [[state[name] for name in SHARED_PATH_JOINTS]]
        for i in range(1, retreat.steps + 1):
            pair = retreat.poses(i / retreat.steps)
            for index, (group, link, frame, _) in enumerate(order):
                names = tuple(name for name in ARM_JOINTS if name[0] == link[0])
                if use_body and index == 0:
                    group = group.removesuffix("_arm") + "_body"
                    names = TORSO_JOINTS + names
                solution = self._solve_ik(group, link, pair[frame], state, plan_frame=SCENE_FRAME)
                if solution is None:
                    if self.use_model:
                        self.get_logger().error(f"后退采样点 {i}/{retreat.steps}，{group} IK 失败")
                    return None
                for name in names:
                    limit = COLLISION_CHECK_STEP_M if name in LINEAR_JOINTS else FOLLOWER_JOINT_STEP_RAD
                    if (name not in solution or not isfinite(solution[name])
                            or abs(solution[name] - state[name]) > limit):
                        if self.use_model:
                            self.get_logger().error(f"后退采样点 {i}/{retreat.steps}，{name} 无效或关节步长超限")
                        return None
                    state[name] = solution[name]
            positions.append([state[name] for name in SHARED_PATH_JOINTS])
        trajectory, progress = time_retreat_path(positions)
        if not use_body:
            joints = trajectory.joint_trajectory
            joints.joint_names = list(ARM_JOINTS)
            for point in joints.points:
                point.positions = point.positions[len(TORSO_JOINTS):]
        return trajectory, progress

    def validate_path(self, trajectory, start, cartesian=None, synchronized=False, *, retreat=None, progress=None):
        joints = trajectory.joint_trajectory
        names = joints.joint_names
        points = joints.points
        if cartesian is not None:
            stride = round(UNLOAD_PLACE_SELF_COLLISION_SAMPLE_PERIOD / UNLOAD_SYNC_SAMPLE_PERIOD)
            points = [*points[:-1:stride], points[-1]]
        if retreat is not None:
            if (progress is None or len(progress) != len(points) or not np.isfinite(progress).all()
                    or progress[0] != 0 or progress[-1] != 1 or np.any(np.diff(progress) <= 0)):
                self.get_logger().error("后退轨迹与路径进度不匹配")
                return False
        else:
            progress = np.linspace(0., 1., len(points))
        points = [np.array(p.positions) for p in points]
        request = GetStateValidity.Request()
        # Leaving group_name empty checks collisions for the whole robot.
        step_sizes = collision_step_sizes(names)
        samples = [(0.0, points[0])]
        for i, (a, b) in enumerate(zip(points, points[1:])):
            count = max(1, ceil(np.max(np.abs(b - a) / step_sizes)))
            samples.extend((progress[i] + (progress[i + 1] - progress[i]) * (j / count), a + (b - a) * (j / count))
                           for j in range(1, count + 1))
        for index, (fraction, point) in enumerate(samples):
            state = {**start, **dict(zip(names, point.tolist()))}
            request.robot_state = robot_state(state)
            result = self.call_service(self.validity_client, request)
            if result is None or not result.valid:
                self.get_logger().error(f"轨迹状态 {index} 未通过场景碰撞检查")
                return False
            if retreat is not None:
                pair = self.tcp_poses(state)
                if pair is None or not retreat.matches(pair, fraction):
                    self.get_logger().error(f"后退轨迹采样点 {index} 未满足双臂刚体约束")
                    return False
            if cartesian is not None:
                endpoint = 0.0 if index == 0 else 1.0 if index == len(samples) - 1 else None
                if not self.check_cartesian_pair(state, *cartesian, synchronized, endpoint):
                    self.get_logger().error(f"双臂笛卡尔状态 {index} 偏离直线或双臂不同步")
                    return False
        return True

    def fixed_pregrasp_candidates(self, current, pregrasp, joint_seed, *, body_only=False,
                                  ik_timeout=IK_TIMEOUT_SEC):
        """每种模式只求一次。输入 15～20 跳过纯臂，直接使用完整的躯干和双臂初值。"""
        (left_group, left_link, left_frame, _), (right_group, right_link, right_frame, _) = ARMS
        for group, lead, names in (
            ("dual_arm", left_group, ARM_JOINTS),
            ("dual_arm_body", "left_body", SHARED_PATH_JOINTS),
        ):
            if body_only and group == "dual_arm":
                continue
            seed = current.copy()
            if lead == "left_body":
                seed.update(PREGRASP_TORSO_SEED)
            seed.update(joint_seed)
            left = self._solve_ik(lead, left_link, pregrasp[left_frame], seed,
                                  timeout=ik_timeout, plan_frame=SCENE_FRAME)
            if left is None or not all(name in left for name in names[:-6]):
                self.get_logger().warning(f"{group} 固定初值左臂 IK 失败")
                continue
            target = {name: left[name] for name in names[:-6]}
            # 右臂沿用指定初值，联动时跟随左臂求出的腰部和升降。
            right_seed = {**seed, **target} if lead == "left_body" else seed
            right = self._solve_ik(right_group, right_link, pregrasp[right_frame], right_seed,
                                   timeout=ik_timeout, plan_frame=SCENE_FRAME)
            if right is None or not all(name in right for name in ARM_JOINTS[6:]):
                self.get_logger().warning(f"{group} 固定初值右臂 IK 失败")
                continue
            target.update({name: right[name] for name in ARM_JOINTS[6:]})
            yield group, names, target, f"{group} 固定初值"

    def pregrasp_candidates(self, current, pregrasp):
        if self.fixed_seed:
            # 按需生成候选，完整路径通过后不再求解下一轮。
            for attempt in range(1, FIXED_PICK_IK_ROUNDS + 1):
                self.get_logger().info(f"固定初值抱箱逆解第 {attempt}/{FIXED_PICK_IK_ROUNDS} 轮")
                yield from self.fixed_pregrasp_candidates(current, pregrasp, FIXED_ARM_SEED)
            return
        log = self.get_logger()
        left_names, right_names = ARM_JOINTS[:6], ARM_JOINTS[6:]
        (left_group, left_link, left_frame, _), (right_group, right_link, right_frame, _) = ARMS
        left_pose, right_pose = pregrasp[left_frame], pregrasp[right_frame]
        left_point, right_point = 1, 2
        log.info(f"[unload] 左右纯臂 IK 使用 {SCENE_FRAME} 目标和完整预计关节状态")
        left_solutions = self._solve_ik_candidates_from_seed(
            left_group, left_link, left_pose, left_names, current, plan_frame=SCENE_FRAME,
            n_attempts=UNLOAD_PLACE_ARM_IK_ATTEMPTS, max_solutions=UNLOAD_PLACE_ARM_IK_MAX_SOLUTIONS,
            random_seed=UNLOAD_PLACE_IK_RANDOM_SEED + left_point * 100 + 1,
            perturb_joint_names=left_names, avoid_collisions=True,
        )
        right_solutions = self._solve_ik_candidates_from_seed(
            right_group, right_link, right_pose, right_names, current, plan_frame=SCENE_FRAME,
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
            "left_body", left_link, left_pose, lead_names, current, plan_frame=SCENE_FRAME,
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
                right_group, right_link, right_pose, right_names, state, plan_frame=SCENE_FRAME,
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

    def box_transfer_moves(self, release_z_m=RELEASE_Z_M):
        moves = self.pick_moves.get(release_z_m)
        if self.tag_frame not in self.frame_poses or moves is None:
            self.get_logger().error("缺少识别时生成的搬运动作，请重新输入 1 或 5 识别箱体")
            return None
        return moves

    def plan_box_transfers(self, start, starts, moves):
        if not moves:
            return []
        if self.use_model:
            # 剩余动作包含当前段，构造后退起点失败时也能定位。
            self.model_remaining = len(moves)
        label, offsets = moves[0]
        if offsets is None:
            try:
                retreat = RigidRetreat(starts)
            except ValueError as error:
                self.get_logger().error(f"后退起点无效：{error}")
                return None
            targets = retreat.poses(1.0)
            candidates = self.retreat_candidates(start, retreat)
        else:
            # 固定点搬箱直接给出两臂绝对目标，视觉抱箱使用相对位移。
            targets = offsets if isinstance(offsets, Mapping) else {
                frame: shifted_pose(starts[frame], offset)
                for (_, _, frame, _), offset in zip(ARMS, offsets)
            }
            candidates = self.cartesian_candidates(start, starts, targets, synchronized=True)
        for trajectory in candidates:
            endpoint = trajectory_state(start, trajectory, -1)
            rest = self.plan_box_transfers(endpoint, targets, moves[1:])
            if rest is not None:
                return [(label, trajectory, start, (starts, targets)), *rest]
        return None

    def plan_box_pick(self, current, moves):
        log = self.get_logger()
        grasp = {frame: self.frame_poses[frame] for _, _, frame, _ in ARMS}
        pregrasp = {
            frame: shifted_pose(grasp[frame], pose_rotation(self.grasp_boxes[frame]).apply(
                (0.0, side * PREGRASP_OUTSIDE_M, 0.0)))
            for _, _, frame, side in ARMS
        }
        # 输入 2、4、6、14、28 仅在预备位的 MoveGroup 请求中加入输入 12 的双层侧板。
        pregrasp_obstacles = (*self.pick_obstacles, *forward_side_panels(PANEL_COMMANDS["12"]))
        cache = {}
        if self.use_model:
            try:
                seed, code = predict_pick(self.box_collision.pose)
            except Exception as exc:
                log.error(f"抱箱模型推理失败，停止规划：{exc}")
                return None
            if len(code) != 1 + len(moves):
                log.error("模型编码长度与接近及搬运段数不一致")
                return None
            log.info(f"模型预备位初值（m, rad）{np.round(list(seed.values()), 6).tolist()}，编码 {code}")
            self.model_remaining = len(code)  # 首段为双臂直线接近
            self.model_modes = iter(bit == "1" for bit in code)
            candidates = self.fixed_pregrasp_candidates(current, pregrasp, seed, body_only=True)
        else:
            candidates = self.pregrasp_candidates(current, pregrasp)
        for group, names, target, label in candidates:
            # 首次开始直线规划时按 ID 批量移除，后续候选和实际执行沿用该场景。
            if self.scene_boxes:
                removals = [CollisionObject(id=key, operation=CollisionObject.REMOVE)
                            for key in self.scene_boxes]
                if not self.apply_scene(*removals):
                    log.error("移除识别箱体失败，停止抱箱规划")
                    return None
            candidate = {**current, **target}
            lines = self.plan_box_lines(candidate, pregrasp, grasp, moves, cache)
            if lines is None:
                if self.use_model:
                    i = len(code) - self.model_remaining
                    action = "双臂直线接近" if i == 0 else moves[i - 1][0]
                    mode = "躯干联动" if code[i] == "1" else "纯双臂"
                    log.error(f"模型抱箱规划失败，编码 {code} 第 {i + 1}/{len(code)} 段"
                              f"「{action}」（{code[i]}，{mode}），停止抱箱")
                    return None
                log.info(f"[unload] {label}：至少一段双臂直线不可行，换下一构型")
                continue
            log.info(f"[unload] {label}：左右直线和同步碰撞检查均通过，已缓存同步轨迹")
            started = monotonic()
            preparation = self.plan_joint_motion(current, target, group, names, obstacles=pregrasp_obstacles)
            used_ms = (monotonic() - started) * 1000
            log.info(f"[unload] {label}: {used_ms:.1f} ms "
                     f"({'planned' if preparation is not None else 'failed'})")
            if preparation is None or not self.validate_path(preparation, current):
                if self.use_model:
                    reason = "OMPL 规划失败" if preparation is None else "轨迹检查失败"
                    log.error(f"移动到预备位失败，{reason}，停止抱箱")
                    return None
                continue
            endpoint = trajectory_state(current, preparation, -1)
            endpoint_delta = max(abs(endpoint[name] - candidate[name]) for name in names)
            if endpoint_delta > 1e-4:
                if self.use_model:
                    log.error(f"OMPL 末点与 IK 目标偏差 {endpoint_delta:.6f}，停止抱箱")
                    return None
                log.info(f"[unload] {label}：OMPL 末点与 IK 目标最大偏差 "
                         f"{endpoint_delta:.6f}，按实际末点更新直线缓存")
                lines = self.plan_box_lines(endpoint, pregrasp, grasp, moves, cache)
                if lines is None:
                    continue
            if not self.check_pregrasp_endpoint(endpoint, pregrasp, label):
                if self.use_model:
                    log.error("预备位终点 FK 检查失败，停止抱箱")
                    return None
                continue
            log.info(f"[unload] {label}：IK、左右 Cartesian、OMPL 均通过，已缓存 {len(lines) + 1} 段抱箱轨迹")
            return [
                ("移动到预备位", preparation, current, None),
                *lines,
            ]
        log.error("模型预备位 IK 失败，停止抱箱" if self.use_model else
                  "[unload] 左点1/右点2 的纯臂及 dual_arm_body 候选全部失败")
        return None

    def plan_box_lines(self, start, pregrasp, grasp, moves, cache):
        for approach in self.cartesian_candidates(start, pregrasp, grasp, cache=cache):
            at_grasp = trajectory_state(start, approach, -1)
            transfers = self.plan_box_transfers(at_grasp, grasp, moves)
            if transfers is not None:
                return [("双臂直线接近", approach, start, (pregrasp, grasp)), *transfers]
        return None

    def log_arrival_error(self, label, endpoint):
        # 同一参考系下比较实测关节和本段轨迹末点的 FK，偏差方向为实测减目标。
        measured = self.read_joints()
        if measured is None:
            self.get_logger().warning(f"{label} 到位误差不可用：未收到完整关节反馈")
            return
        links = [link for _, link, _, _ in ARMS]
        actual = self.forward_poses(measured, links)
        target = self.forward_poses(endpoint, links)
        if actual is None or target is None:
            self.get_logger().warning(f"{label} 到位误差不可用：末端 FK 计算失败")
            return
        for link in links:
            delta = (position_xyz(actual[link]) - position_xyz(target[link])) * 1000
            rotation = pose_rotation(target[link]).inv() * pose_rotation(actual[link])
            self.get_logger().info(
                f"{label} {link} 到位误差（参考坐标系={SCENE_FRAME}，实测减目标）："
                f"位置={np.linalg.norm(delta):.3f} mm，"
                f"ΔXYZ=({delta[0]:+.3f}, {delta[1]:+.3f}, {delta[2]:+.3f}) mm，"
                f"姿态={math.degrees(rotation.magnitude()):.4f}°"
            )

    def execute_trajectory(self, trajectory, label, start):
        joints = trajectory.joint_trajectory
        duration = _trajectory_duration_seconds(joints.points[-1])
        # 按整段位置极差区分运动和保持关节，包含中途运动后回到起点的关节。
        spans = np.ptp([point.positions for point in joints.points], axis=0)
        moving, holding = [], []
        for name, span in zip(joints.joint_names, spans, strict=True):
            (moving if span > 1e-6 else holding).append(name)
        log = self.get_logger()
        log.info(f"[开始] {label}，计划时长 {duration:.3f} s，轨迹关节 {len(joints.joint_names)} 个，"
                 f"运动关节 {', '.join(moving) or '无'}，保持关节 {', '.join(holding) or '无'}")

        # 从发送目标到收到 MoveIt 结果，排除交互等待、规划及结束后的 FK 检查。
        started = monotonic()
        success = False
        try:
            success = self.run_trajectory_action(trajectory, duration)
        finally:
            elapsed = monotonic() - started
            status = "完成" if success else "未完成"
            log.info(f"[{status}] {label}，计划时长 {duration:.3f} s，执行耗时 {elapsed:.3f} s")
        if success:
            self.log_arrival_error(label, trajectory_state(start, trajectory, -1))
        return success

    def run_trajectory_action(self, trajectory, duration):
        send = self.execution_client.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory))
        goal = self.wait_result(send, "发送轨迹", TIMEOUT_SEC)
        if goal is None:
            # If acceptance arrives late, request cancellation without starting another stage.
            def cancel_late_goal(future):
                if rclpy.ok() and not future.cancelled() and future.exception() is None:
                    late_goal = future.result()
                    if late_goal is not None and late_goal.accepted:
                        late_goal.cancel_goal_async()

            send.add_done_callback(cancel_late_goal)
            return False
        if not goal.accepted:
            self.get_logger().error("MoveIt 拒绝轨迹执行")
            return False
        try:
            result = self.wait_result(goal.get_result_async(), "执行轨迹", 2 * duration + 10.0)
        except (KeyboardInterrupt, ExternalShutdownException):
            if rclpy.ok():
                goal.cancel_goal_async()
            raise
        if result is None:
            self.wait_result(goal.cancel_goal_async(), "取消轨迹", TIMEOUT_SEC)
            return False
        if (result.status != GoalStatus.STATUS_SUCCEEDED
                or result.result.error_code.val != MoveItErrorCodes.SUCCESS):
            self.get_logger().error(
                f"轨迹执行失败，状态 {result.status}，错误码 {result.result.error_code.val}"
            )
            return False
        return True

    def prepare_transfer_for_execution(self, stages, actual, moves, measured_poses=None):
        label, trajectory, start, _ = stages[0]
        expected = trajectory_state(start, trajectory, 0)

        def start_error(path, measured):
            joints = path.joint_trajectory
            return max(
                (abs(measured[name] - position), name)
                for name, position in zip(joints.joint_names, joints.points[0].positions)
            )

        error, joint = start_error(trajectory, actual)
        if any(abs(actual[name] - value) > (0.005 if name in LINEAR_JOINTS else 0.02)
               for name, value in expected.items()):
            self.get_logger().error(f"{label}前实测关节状态已偏离规划起点，停止执行")
            return None

        # 关节起点合格时，后退和下降也直接执行预规划轨迹。实测 TCP 偏差仅用于提示。
        if error <= MOVEIT_START_TOLERANCE:
            return stages

        self.get_logger().info(f"{label}起点关节 {joint} 偏差 {error:.5f}，从实测姿态重新规划")
        is_retreat = moves[0][1] is None
        starts = measured_poses if measured_poses is not None else self.tcp_poses(actual)
        if starts is None:
            self.get_logger().error(f"无法计算{label}起点实测末端位姿")
            return None
        if is_retreat:
            try:
                retreat = RigidRetreat(starts)
            except ValueError as error:
                self.get_logger().error(f"抬升后实测位姿无效：{error}")
                return None
            self.get_logger().info(
                f"抬升后实测 TCP 间距={retreat.span * 1000:.2f} mm，"
                f"相对姿态角={math.degrees(retreat.relative_rotation.magnitude()):.3f}°；"
                f"后退目标（{SCENE_FRAME}）：X={RETREAT_X_M:.4f}，"
                f"左右 Y=±{retreat.span / 2:.4f}，Z={retreat.end[2]:.4f} m"
            )
        refreshed = self.plan_box_transfers(actual, starts, moves)
        if refreshed is None:
            self.get_logger().error("从实测姿态重新规划剩余搬运轨迹失败")
            return None
        latest = self.read_joints()
        if latest is None:
            return None
        error, joint = start_error(refreshed[0][1], latest)
        if error > MOVEIT_START_TOLERANCE:
            self.get_logger().error(f"重规划后关节 {joint} 起点仍偏差 {error:.5f}，停止执行")
            return None
        if is_retreat:
            pair = self.tcp_poses(latest)
            if pair is None or not retreat.matches(pair, 0.0):
                self.get_logger().error("重规划期间双臂实测位姿已偏离后退起点，停止执行")
                return None
        return refreshed

    def spin_for(self, seconds):
        deadline = monotonic() + seconds
        while rclpy.ok() and (remaining := deadline - monotonic()) > 0:
            rclpy.spin_once(self, timeout_sec=min(TF_PUBLISH_PERIOD_SEC, remaining))
        return rclpy.ok()

    def command_claw(self, value):
        started = monotonic()
        self.claw_publisher.publish(Float32(data=value))
        self.get_logger().info(f"已向 {CLAW_TOPIC} 发布夹爪指令 {value:g}，"
                               f"发布耗时 {(monotonic() - started) * 1000:.3f} ms（无关节反馈）")

    def wait_for_claw(self, value):
        started = monotonic()
        self.command_claw(value)
        settled = self.spin_for(CLAW_SETTLE_SEC)
        action = "闭合夹爪" if value == CLAW_CLOSED else "松开夹爪"
        self.get_logger().info(f"{action}，指令及等待耗时 {monotonic() - started:.3f} s（无关节反馈）")
        return settled

    def on_manual_move_result(self, msg):
        self.get_logger().info(f"底盘移动回执原文：{msg.data}")
        if self.manual_move_results is not None:
            self.manual_move_results.put(msg.data)

    def manual_move(self, command):
        log = self.get_logger()
        try:
            payload = manual_move_payload(command)
        except ValueError as error:
            log.error(str(error))
            return
        deadline = monotonic() + 3.0
        while not (self.manual_move_publisher.get_subscription_count()
                   and self.count_publishers(MANUAL_MOVE_RESULT_TOPIC)):
            if not rclpy.ok() or monotonic() >= deadline:
                log.error("未连接到底盘指令订阅端或回执发布端，未发送")
                return
            rclpy.spin_once(self, timeout_sec=0.1)

        message = String(data=json.dumps(payload, allow_nan=False))
        self.manual_move_results = SimpleQueue()
        try:
            started = monotonic()
            self.manual_move_publisher.publish(message)
            log.info(f"已发送底盘相对移动 {message.data}，等待回执")
            while rclpy.ok() and monotonic() - started < MANUAL_MOVE_TIMEOUT_SEC:
                try:
                    state = manual_move_state(self.manual_move_results.get_nowait())
                except Empty:
                    rclpy.spin_once(self, timeout_sec=0.1)
                    continue
                if state in ("success", "finished", "failed"):
                    label = {"success": "执行成功", "finished": "执行结束", "failed": "失败或取消"}[state]
                    text = f"底盘移动{label}，耗时 {monotonic() - started:.2f} s"
                    (log.error if state == "failed" else log.info)(text)
                    return state != "failed"
                if state is None:
                    log.warning("未识别回执状态，继续等待明确结束消息")
            log.warning("未确认底盘移动结束，停止等待。未发送停车指令，请核实底盘状态")
        finally:
            self.manual_move_results = None

    def read_alignment_marker(self, aruco, target_id):
        """每段单独采样，首次选定标签后只跟踪该 ID。"""
        if aruco:
            ids = ARUCO_IDS if target_id is None else (target_id,)
            detections = read_marker_poses(self, ids, ARUCO_TOPIC)
            if not detections:
                return None
            joints = self.read_joints()
            if joints is None:
                return None
            result = self.marker_transforms(detections, joints)
            if result is None:
                return None
            detected_id, transforms, _, _ = result
            matrix = transforms[detected_id]
            return detected_id, make_pose(matrix[:3, 3], Rotation.from_matrix(matrix[:3, :3]))

        previous_id = self.marker_id
        try:
            result = self.detect_box_poses(target_id=target_id)
            if result is None:
                return None
            return self.marker_id, result[0][SCENE_FRAME][0]
        finally:
            self.select_marker(previous_id)

    def align_mobile(self, confirm=None, *, aruco=False, simultaneous=False):
        log = self.get_logger()
        # 仅输入 8、9 在首轮采样前调整头部。输入 22 保持原有同步对齐流程。
        if not simultaneous and not self.sim:
            position = self.read_head_position()
            if position is None:
                return False
            if abs(position - ALIGN_HEAD_RAD) > HEAD_TOLERANCE_RAD:
                if confirm is not None and not confirm(f"按回车调整头部至 {ALIGN_HEAD_RAD:.3f} rad，q 取消："):
                    return False
                self.head_publisher.publish(Float32(data=ALIGN_HEAD_RAD))
                log.info(f"已向 {HEAD_COMMAND_TOPIC} 发送头部目标 {ALIGN_HEAD_RAD:.3f} rad")
                position = self.read_head_position(ALIGN_HEAD_RAD)
                if position is None:
                    return False
            log.info(f"对齐前确认头部到位，实测 {position:.6f} rad")
        target_id = None
        started = False
        pending = ["xyyaw"] if simultaneous else ["yaw", "y", "x"]
        second_pass = False
        while pending:
            axis = pending.pop(0)
            observation = self.read_alignment_marker(aruco, target_id)
            if observation is None:
                log.error(f"底盘 {axis} 段前识别失败，取消剩余对齐动作")
                return False
            detected_id, marker = observation
            if target_id is not None and detected_id != target_id:
                log.error(f"目标标签 {target_id} 丢失，停止对齐")
                return False
            target_id = detected_id
            try:
                yaw, lateral, forward = alignment_offsets(marker, aruco=aruco)
                # 只用首轮横移后的最新观测判断。第二轮直接到最终目标，避免反复靠近。
                if axis == "x" and not second_pass and marker.position.x > ALIGN_INTERMEDIATE_X_M:
                    forward = marker.position.x - ALIGN_INTERMEDIATE_X_M
                    second_pass = True
                    pending.extend(("yaw", "y", "x"))
                    log.info(f"横移后标签 X={marker.position.x:.3f} m，先靠近至 "
                             f"{ALIGN_INTERMEDIATE_X_M:.2f} m，再重新识别并对齐一次")
                if simultaneous:
                    values = combined_alignment_profile(marker, yaw)
                elif axis == "yaw":
                    values = alignment_profile(yaw, ALIGN_YAW_RADPS, ALIGN_YAW_ACCEL, ALIGN_YAW_JERK)
                else:
                    distance = lateral if axis == "y" else forward
                    values = alignment_profile(distance, ALIGN_SPEED_MPS, ALIGN_LINEAR_ACCEL, ALIGN_LINEAR_JERK)
            except ValueError as error:
                log.error(str(error))
                return False
            log.info(f"[{SCENE_FRAME}] 标签 {detected_id} XYZ={position_xyz(marker).round(4)} m，"
                     f"偏移 X={forward:+.4f} m，Y={lateral:+.4f} m，Yaw={math.degrees(yaw):+.2f}°，"
                     f"本段 {axis}")
            if not values:
                continue
            mode = "同步" if simultaneous else "分段"
            if not started and confirm is not None and not confirm(f"按回车执行底盘{mode}对齐，q 取消："):
                return False
            if not self.mobile_speed_publisher.get_subscription_count():
                log.error(f"{MOBILE_SPEED_TOPIC} 无订阅端，停止对齐")
                return False
            if not started:
                # 底盘移动后，旧的抓取位姿不再适用。
                self.box_collision = None
                self.grasp_boxes.clear()
                self.frame_poses.clear()
                started = True
            if not self.run_alignment_segment(axis, values):
                return False
        log.info("对齐速度指令已发完，无位置反馈。抱箱前请重新输入 1 或 5 识别" if started else "无需移动")
        return True

    def backup_and_turn(self, command, confirm=None):
        log = self.get_logger()
        angle = BACKUP_TURN_DEG[command]
        try:
            backup = alignment_profile(-BACKUP_DISTANCE_M, ALIGN_SPEED_MPS, ALIGN_LINEAR_ACCEL, ALIGN_LINEAR_JERK)
            turn = alignment_profile(math.radians(angle), ALIGN_YAW_RADPS, ALIGN_YAW_ACCEL, ALIGN_YAW_JERK)
            right = []
            if command == "25":
                right = alignment_profile(-POST_TURN_RIGHT_M, ALIGN_SPEED_MPS, ALIGN_LINEAR_ACCEL, ALIGN_LINEAR_JERK)
        except ValueError as error:
            log.error(str(error))
            return False
        label = f"底盘后退 {BACKUP_DISTANCE_M*100:g} cm，再旋转 {angle:+g}°"
        if right:
            label += f"，转完后向右平移 {POST_TURN_RIGHT_M*100:g} cm"
        if confirm is not None and not confirm(f"按回车执行{label}，q 取消："):
            return False
        if not self.mobile_speed_publisher.get_subscription_count():
            log.error(f"{MOBILE_SPEED_TOPIC} 无订阅端，未移动")
            return False
        log.info(label)
        self.box_collision = None
        self.grasp_boxes.clear()
        self.frame_poses.clear()
        if not self.run_alignment_segment("x", backup, steer=False):
            return False
        if not self.run_alignment_segment("yaw", turn):
            return False
        if right and not self.run_alignment_segment("y", right):
            return False
        log.info(f"{label}，指令已发完，无位置反馈")
        return True

    def run_alignment_segment(self, axis, values, *, steer=True):
        pub = self.mobile_speed_publisher
        dt = 1.0 / MOBILE_SPEED_RATE_HZ
        combined = axis == "xyyaw"
        wait = ALIGN_STEER_WAIT_SEC if steer and not combined else 0.0
        self.get_logger().info(f"底盘 {axis} 转轮等待 {wait:g} s，"
                               f"运动时长 {len(values)*dt:.2f} s，含加减速")
        try:
            if wait:
                if not pub.get_subscription_count():
                    self.get_logger().error("底盘订阅端断开，取消转轮预指令")
                    return False
                pub.publish(alignment_twist(axis, math.copysign(ALIGN_STEER_SPEED, values[0])))
                if not self.spin_for(wait):
                    return False
            start = monotonic()
            for index, speed in enumerate(values):
                deadline = start + (index + 1) * dt
                if monotonic() >= deadline or not pub.get_subscription_count():
                    self.get_logger().error("底盘指令超时或订阅端断开，中止底盘运动")
                    return False
                pub.publish(speed if combined else alignment_twist(axis, speed))
                if not self.spin_for(deadline - monotonic()):
                    return False
            return True
        finally:
            if rclpy.ok():
                pub.publish(Twist())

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
            self.get_logger().info(f"底盘横移（速度指令，无关节轨迹），计划时长 {MOBILE_SPEED_DURATION_SEC:.3f} s，"
                                   f"指令耗时 {monotonic() - start:.3f} s")

    def return_box(self, stages, confirm):
        # 倒放实际执行的六段直线，最后停在取箱预备位。
        return_steps = (
            (f"双臂各合拢 {SPREAD_M * 100:g} cm", None),
            (f"双臂向上抬 {POST_RELEASE_LOWER_M * 100:g} cm", ("闭合夹爪", CLAW_CLOSED)),
            ("双臂向上抬至搬运高度", None),
            ("双臂向前并恢复取箱姿态", ("松开夹爪", CLAW_OPEN)),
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
            if not self.execute_trajectory(reverse_joint_trajectory(forward), label, expected):
                return
            print(f"{GREEN}已完成{label}{RESET}")
            if claw_step is not None:
                claw_label, value = claw_step
                if confirm is not None and not confirm(f"按回车{claw_label}，输入 q 退出："):
                    return
                if not self.wait_for_claw(value):
                    return

    def plan_forward_box(self, command, current, ready, moves):
        if not self.scene_client.wait_for_service(timeout_sec=TIMEOUT_SEC):
            self.get_logger().error("无法添加取箱侧板，MoveIt 场景服务不可用")
            return None
        panels = forward_side_panels(command)
        removals = [CollisionObject(id=p.id, operation=CollisionObject.REMOVE) for p in panels]
        body_only = command in FORWARD_BODY_PRESETS
        seed = FORWARD_BODY_SEED if body_only else FORWARD_ARM_SEED
        candidates = iter(self.fixed_pregrasp_candidates(current, ready, seed, body_only=body_only))
        # 候选生成器按需调用 IK。每次尝试下一构型前先恢复侧板。
        while True:
            try:
                if not self.apply_scene(*panels):
                    self.get_logger().error("添加取箱侧板失败，停止规划")
                    return None
                for group, names, target, label in candidates:
                    if (all(abs(current[name] - target[name]) <= 1e-4 for name in names)
                            and self.check_pregrasp_endpoint(current, ready, "当前位姿")):
                        preparation, endpoint = None, current
                        break
                    preparation = self.plan_joint_motion(current, target, group, names)
                    if preparation is None or not self.validate_path(preparation, current):
                        continue
                    endpoint = trajectory_state(current, preparation, -1)
                    if self.check_pregrasp_endpoint(endpoint, ready, label):
                        break
                else:
                    return None
            finally:
                # 后续双臂内收需要接触箱壁，只移除本次的两块板。
                removed = self.apply_scene(*removals)
                if not removed:
                    self.get_logger().error("取箱侧板移除失败，停止规划")
            if not removed:
                return None
            lines = self.plan_box_transfers(endpoint, ready, moves)
            if lines is not None:
                return preparation, lines

    def forward_box(self, command, confirm=None):
        log = self.get_logger()
        try:
            ready, moves = forward_box_targets(command)
        except ValueError as error:
            log.error(str(error))
            return
        # 预抬后合爪，到达动态高度后松爪，最后两段始终为下降和外张。
        claw_after = {1: CLAW_CLOSED, len(moves) - 3: CLAW_OPEN}
        log.info(f"输入 {command} 规划前确定动作，{' → '.join(label for label, _ in moves)}")
        current = self.read_joints()
        if current is None:
            return
        started = monotonic()
        plan = self.plan_forward_box(command, current, ready, moves)
        log.info(f"输入 {command} 向前搬箱求解时间 {monotonic() - started:.3f} s")
        if plan is None:
            log.error("向前搬箱未找到通过碰撞和同步检查的完整路径，停止执行")
            return
        if not self.execution_client.wait_for_server(timeout_sec=TIMEOUT_SEC):
            log.error("execute_trajectory 动作服务不可用")
            return
        preparation, stages = plan
        if preparation is not None:
            label = f"移动到输入 {command} 的双臂预备位"
            if confirm is not None and not confirm(f"按回车{label}，输入 q 退出："):
                return
            actual = self.read_joints()
            expected = trajectory_state(current, preparation, 0)
            if actual is None or any(abs(actual[name] - value) > (0.005 if name in LINEAR_JOINTS else 0.02)
                                     for name, value in expected.items()):
                log.error("实际关节状态与预备位轨迹起点不一致")
                return
            if not self.execute_trajectory(preparation, label, current):
                return

        for index, (label, _) in enumerate(moves):
            if confirm is not None and not confirm(f"按回车{label}，输入 q 退出："):
                return
            actual = self.read_joints()
            if actual is None:
                return
            stages = self.prepare_transfer_for_execution(stages, actual, moves[index:])
            if stages is None:
                return
            _, trajectory, start, _ = stages[0]
            if not self.execute_trajectory(trajectory, label, start):
                return
            if index in claw_after and not self.wait_for_claw(claw_after[index]):
                return
            stages = stages[1:]
        log.info("向前搬箱完成，双臂已张开")
        return True

    def pick_box(self, confirm=None, release_z_m=RELEASE_Z_M, *, fixed_seed=False, return_after=False,
                 use_model=False):
        self.fixed_seed = fixed_seed
        self.use_model = use_model
        try:
            stages = self._pick_box(confirm, release_z_m)
            if stages is None or not return_after:
                return stages is not None
            if confirm is not None and not confirm(f"按回车移动底盘 {MOBILE_SPEED_DURATION_SEC:g} 秒，输入 q 退出："):
                return
            if self.move_mobile_after_placement():
                self.return_box(stages, confirm)
        finally:
            self.fixed_seed = False
            self.use_model = False
            self.model_modes = None

    def _pick_box(self, confirm, release_z_m):
        if self.box_collision is None:
            self.get_logger().error("请先输入 1 或 5 识别并添加箱体")
            return
        moves = self.box_transfer_moves(release_z_m)
        if moves is None:
            return
        # 前两段为预备和接近，最后两段为松爪后的下降和张开。
        retreat_index = 2 + next(i for i, (_, offset) in enumerate(moves) if offset is None)
        release_index = 2 + len(moves) - 3
        self.get_logger().info(f"规划前选用松爪 Z={release_z_m:.3f} m 的动作，"
                               f"{' → '.join(label for label, _ in moves)}")
        current = self.read_joints()
        if current is None:
            return
        started = monotonic()
        stages = self.plan_box_pick(current, moves)
        elapsed = monotonic() - started
        result = "成功" if stages is not None else "失败"
        print(f"抱箱规划{result}，总求解时间 {elapsed:.3f} s", flush=True)
        if stages is None:
            self.get_logger().error("抱箱和放箱路径未全部通过规划检查")
            return
        planned_z = min(p.position.z for p in stages[retreat_index][3][1].values())
        self.get_logger().info(f"规划后退终点 Z={planned_z:.4f} m，松爪高度 Z={release_z_m:.4f} m")
        print(f"{GREEN}共 {len(stages)} 段路径均已通过规划检查："
              f"{' → '.join(stage[0] for stage in stages)}{RESET}")
        if not self.execution_client.wait_for_server(timeout_sec=TIMEOUT_SEC):
            self.get_logger().error("execute_trajectory 动作服务不可用")
            return

        self.command_claw(CLAW_OPEN)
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
            # 所有搬运段均已在开始前规划。实测偏差过大时停止，不在持箱时改道。
            if index >= 2 and any(abs(actual[name] - expected[name]) > MOVEIT_START_TOLERANCE
                                  for name in trajectory.joint_trajectory.joint_names):
                self.get_logger().error(f"{label}起点超出预规划轨迹容差，停止执行")
                return
            if index == retreat_index:
                v, a = retreat_peaks(trajectory)
                details = "，".join(f"{name} {speed:.1%}/{accel:.1%}"
                                   for name, speed, accel in zip(trajectory.joint_trajectory.joint_names, v, a))
                self.get_logger().info(
                    f"后退局部定时，规划峰值占 YAML 上限（速度/加速度，"
                    f"统一限制 {ARM_SPEED_SCALE:.0%}）{details}")
            if index == 1:
                self.box_collision = None
                self.grasp_boxes.clear()
            if index == 2:
                # Stop publishing the original grasp locations as the box starts moving.
                self.frame_poses.clear()
            if not self.execute_trajectory(trajectory, label, start):
                return
            print(f"{GREEN}已完成{label}{RESET}")
            if index == retreat_index:
                # 补抬或等高时后退结束就要松爪，先检查实际终点。
                measured = self.read_joints()
                pair = self.tcp_poses(measured) if measured is not None else None
                if pair is None:
                    self.get_logger().error("后退后无法获取双臂实测位姿，停止执行")
                    return
                if not RigidRetreat(cartesian[0]).matches(pair, 1.0):
                    self.get_logger().warning("后退后双臂调平目标或相对位姿超差")
            if index == 2 and not self.wait_for_claw(CLAW_CLOSED):
                return
            if index == release_index and not self.wait_for_claw(CLAW_OPEN):
                return

        return stages

    def add_forward_panels(self, command):
        if not self.scene_client.wait_for_service(timeout_sec=TIMEOUT_SEC):
            self.get_logger().error("MoveIt 场景服务不可用，未添加取箱侧板")
            return
        # 与自动规划共用侧板 ID，切换层数时覆盖，避免内收时留下重复障碍物。
        panels = forward_side_panels(command)
        if self.apply_scene(*panels):
            height = panels[0].primitives[0].dimensions[2]
            self.get_logger().info(f"已添加输入 {command} 的左右取箱侧板，"
                                   f"{FORWARD_STACK_LAYERS[command]} 层，高 {height:.3f} m")
            return True

    def add_table(self, top_z=TABLE_TOP_Z_M):
        if not self.scene_client.wait_for_service(timeout_sec=TIMEOUT_SEC):
            self.get_logger().error("MoveIt 的 apply_planning_scene 服务不可用")
            return

        depth, width, thickness = TABLE_SIZE_M
        table = CollisionObject(id=TABLE_ID, operation=CollisionObject.ADD)
        table.header.frame_id = SCENE_FRAME
        center = (TABLE_NEAR_X_M + depth / 2, 0.0, top_z - thickness / 2)
        table.pose = make_pose(center, Rotation.identity())
        table.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(TABLE_SIZE_M))]
        table.primitive_poses = [Pose(orientation=Quaternion(w=1.0))]
        if self.apply_scene(table):
            print(f"{GREEN}已添加桌板 [{SCENE_FRAME}] X={TABLE_NEAR_X_M:.2f}～{TABLE_NEAR_X_M + depth:.2f} m，"
                  f"Y=±{width / 2:.2f} m，上表面 Z={top_z:.2f} m，厚度 {thickness:.2f} m{RESET}")
            return True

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
            return True

    def apply_scene(self, *collisions):
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = list(collisions)
        # 仅在场景更新成功后同步显示，临时移除、恢复和清空时也保持一致。
        boxes = self.scene_boxes.copy()
        for obj in collisions:
            if not obj.id and obj.operation == CollisionObject.REMOVE:
                boxes.clear()
            elif obj.id == BOX_ID or obj.id.startswith(f"{BOX_ID}_"):
                if obj.operation == CollisionObject.REMOVE:
                    boxes.pop(obj.id, None)
                elif obj.operation == CollisionObject.ADD:
                    boxes[obj.id] = obj
                    alpha = 0.0 if self.box_marker_pub.get_subscription_count() else BOX_ALPHA
                    scene.object_colors.append(ObjectColor(
                        id=obj.id, color=ColorRGBA(r=BOX_RGB[0], g=BOX_RGB[1], b=BOX_RGB[2], a=alpha)))
        future = self.scene_client.call_async(ApplyPlanningScene.Request(scene=scene))
        rclpy.spin_until_future_complete(self, future, timeout_sec=TIMEOUT_SEC)
        if not future.done():
            future.cancel()
            self.get_logger().error("等待 MoveIt 确认场景更新超时")
        elif future.exception() is not None or not future.result().success:
            self.get_logger().error("MoveIt 场景更新失败")
        else:
            self.scene_boxes = boxes
            regions = MarkerArray()
            for box in boxes.values():
                regions.markers.extend(box_markers(box).markers)
            self.box_regions = regions if boxes else None
            update = box_markers(None)
            update.markers.extend(regions.markers)
            self.box_marker_pub.publish(update)
            return True
        return False


def parse_menu_commands(line):
    """先验证整行，再按输入顺序展开闭区间，保留重复指令。"""
    line = line.strip().replace("，", ",").removesuffix(",")
    result = []
    for part in line.split(","):
        match = re.fullmatch(r"(2[0-8]|1[0-9]|[0-9])(?:\s*-\s*(2[0-8]|1[0-9]|[0-9]))?", part.strip())
        if not match:
            raise ValueError("请输入 0 到 28 的菜单编号，例如 1-4 或 8,5,3,1")
        first = int(match[1])
        last = int(match[2]) if match[2] else first
        if last < first:
            raise ValueError("范围请从小到大填写，例如 10-12")
        result.extend(str(i) for i in range(first, last + 1))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sim", action="store_true", help="使用标签 1 的固定相机位姿代替视觉订阅，仍需启动 MoveIt 仿真环境")
    parser.add_argument("--interactive", action="store_true", help="抱箱、底盘移动和返程动作开始前等待回车确认")
    options = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = BoxNode(sim=options.sim)
    commands = SimpleQueue()

    def read_commands():
        for line in sys.stdin:
            commands.put(line.strip().lower())
        commands.put("q")

    def read_command():
        while rclpy.ok():
            try:
                return commands.get_nowait()
            except Empty:
                rclpy.spin_once(node, timeout_sec=TF_PUBLISH_PERIOD_SEC)
        return "q"

    def confirm(message):
        # Discard keystrokes queued before this stage was ready.
        while True:
            try:
                if commands.get_nowait() == "q":
                    commands.put("q")
                    return False
            except Empty:
                break
        while rclpy.ok():
            print(message, end="", flush=True)
            command = read_command()
            if command == "":
                return True
            if command == "q":
                commands.put("q")
                break
        return False

    def run_command(command):
        if command in RECOGNITION_LIFT_M:
            return node.add_box(RECOGNITION_LIFT_M[command], confirm_motion,
                                head_target=RECOGNITION_HEAD_RAD)
        elif command == "2":
            return node.pick_box(confirm_motion)
        elif command in TABLE_HEIGHTS_M:
            return node.add_table(TABLE_HEIGHTS_M[command])
        elif command == "4":
            return node.pick_box(confirm_motion, release_z_m=HIGH_RELEASE_Z_M)
        elif command == "6":
            return node.pick_box(confirm_motion, fixed_seed=True)
        elif command == "28":
            return node.pick_box(confirm_motion, use_model=True)
        elif command == "7":
            print("前/后/左/右 + 距离（默认米），逆时针/顺时针 + 角度（度）。"
                  "例如 前 10cm、左 0.1、顺时针 90，回车发送，q 返回：", end="", flush=True)
            move = read_command()
            if move not in ("", "q"):
                return node.manual_move(move)
            return False
        elif command == "8":
            return node.align_mobile(confirm_motion)
        elif command == "9":
            return node.align_mobile(confirm_motion, aruco=True)
        elif command in FORWARD_Z_PRESETS or command in FORWARD_BODY_PRESETS:
            return node.forward_box(command, confirm_motion)
        elif command in PANEL_COMMANDS:
            return node.add_forward_panels(PANEL_COMMANDS[command])
        elif command == "14":
            return node.pick_box(confirm_motion, release_z_m=HIGH_RELEASE_Z_M, fixed_seed=True)
        elif command == "21":
            return node.move_to_recognition(0.0, confirm_motion)
        elif command == "22":
            return node.align_mobile(confirm_motion, aruco=True, simultaneous=True)
        elif command in BACKUP_TURN_DEG:
            return node.backup_and_turn(command, confirm_motion)
        elif command == "0":
            return node.clear_scene()

    # Keep the executor running while the terminal is waiting for the next command.
    Thread(target=read_commands, daemon=True).start()
    confirm_motion = confirm if options.interactive else None
    try:
        while rclpy.ok():
            print("输入 1 头部 0.785 rad、腰部和升降归零后识别，2 规划抱箱，3 添加 76 cm 桌板，26 添加 72 cm 桌板，27 添加 60 cm 桌板，4 规划抱箱（高位松爪），5 头部 0.785 rad、腰部归零、升降至 0.15 m 后识别，6 固定初值抱箱（低位松爪），28 模型抱箱（低位松爪，单次规划），7 底盘相对移动，8 AprilTag 对齐底盘，9 ArUco 对齐底盘，10/11 固定初值向前搬箱（起始高度 0.983/0.688 m），12 添加双层侧板，13 添加单层侧板，14 固定初值抱箱（高位松爪），15/16、17/18、19/20 固定初值躯干联动向前搬箱（起始高度 0.983/0.688 m，高度参数依次为 "
                  f"{FORWARD_HEIGHT_M:.3f}、{FORWARD_HEIGHT_OVERRIDES_M['17']:.3f}、{FORWARD_HEIGHT_OVERRIDES_M['19']:.3f} m），21 腰部和升降归零，22 ArUco 底盘同步对齐，"
                  "23/24/25 后退 35 cm 再旋转 +90°/-90°/+180°，25 转完后右移 60 cm，0 清除，q 退出。支持批量输入 1-4 或 8,5,3,1：", end="", flush=True)
            command = read_command()
            if command == "q":
                break
            if not command:
                continue
            try:
                batch = parse_menu_commands(command)
            except ValueError as error:
                print(f"整行未执行，{error}")
                continue
            for index, item in enumerate(batch, 1):
                if not rclpy.ok():
                    break
                if len(batch) > 1:
                    print(f"[{index}/{len(batch)}] 执行菜单 {item}", flush=True)
                if not run_command(item):
                    if index < len(batch):
                        print(f"菜单 {item} 未完成，已取消本批剩余指令")
                    break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
