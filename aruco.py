#!/usr/bin/env python3
"""
RealSense + ArUco + ROS 2 位姿识别。

直接使用 ArUco 检测角点和 solvePnP 求取每帧位姿，发布到 /aruco_poses。
板面倾角为标签法线与相机光轴的锐角，重投影 RMSE 单位为像素。

固定相机和标签后运行 python3 aruco.py --test，连续采集 500 帧并按标签统计稳定性。

标签 33 60mm
识别成功 500/500 帧（100.0%），失败 0 帧。
重投影 RMSE（px）均值 0.335，最大 0.420。
板中心坐标（mm）       均值     样本标准差     峰峰值
           X       83.147        0.073        0.658
           Y     -204.077        0.151        1.446
           Z      838.972        0.628        5.978
板中心偏移（mm） RMS 0.649，最大 4.734。
姿态角偏差（°） RMS 0.109，最大 0.304。

标签 33 5mm
重投影 RMSE（px）均值 0.029，最大 0.127。
板中心坐标（mm）       均值     样本标准差     峰峰值
           X       71.595        0.079        0.612
           Y      103.264        0.103        0.939
           Z      812.260        0.818        7.261
板中心偏移（mm） RMS 0.828，最大 5.400。
姿态角偏差（°） RMS 0.076，最大 0.451。
板面倾角（°）均值 43.816，样本标准差 0.062，峰峰值 0.592。
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs

import rclpy
from std_msgs.msg import Float64MultiArray, MultiArrayDimension
from scipy.spatial.transform import Rotation as R

CAMERA_FRAME = "camera_color_optical_frame"
CALIBRATION_FILE = Path(__file__).resolve().parent / "camera" / "g01_accuracy_calibration.json"
COLOR_WIDTH, COLOR_HEIGHT, FPS = 1920, 1080, 15
TEST_FRAMES = 500
TARGET_IDS = {33}
MARKER_LENGTH = 0.05 # m
# 与检测顺序一致，从左上角起顺时针，原点在标签中心。
OBJECT_POINTS = MARKER_LENGTH / 2 * np.array([
    [-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0],
], dtype=np.float64)


def color_calibration(intr, path):
    if path is None:
        try:
            data = json.loads(CALIBRATION_FILE.read_text(encoding="utf-8"))["intrinsics"]
            if (data["width"], data["height"]) != (intr.width, intr.height):
                raise ValueError(f"标定分辨率须为 {intr.width}×{intr.height}")
            K = np.asarray(data["camera_matrix"], dtype=np.float64)
            dist = np.asarray(data["distortion_coefficients"], dtype=np.float64)
            if K.shape != (3, 3) or dist.shape != (5,):
                raise ValueError("需要 3×3 内参矩阵和 5 个畸变系数")
        except (OSError, KeyError, TypeError, ValueError) as error:
            raise RuntimeError(f"无法使用彩色相机标定 {CALIBRATION_FILE}：{error}") from error
    else:
        import yaml

        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8"))
            if (data["image_width"], data["image_height"]) != (intr.width, intr.height):
                raise ValueError(f"标定分辨率须为 {intr.width}×{intr.height}")
            K = np.asarray(data["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
            dist = np.asarray(data["distortion_coefficients"]["data"], dtype=np.float64)
            model = data["distortion_model"]
            if (model, dist.size) not in (("plumb_bob", 5), ("rational_polynomial", 8)):
                raise ValueError("需要 plumb_bob 或 rational_polynomial 畸变模型及相应系数")
        except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
            raise RuntimeError(f"无法使用彩色相机标定 {path}：{error}") from error
    if (not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0
            or not np.isfinite(dist).all() or dist.ndim != 1):
        raise RuntimeError("彩色相机内参或畸变系数无效。")
    return K, dist


class StabilityTest:
    def __init__(self):
        self.count = 0
        self.previous = None
        self.samples = {mid: [] for mid in sorted(TARGET_IDS)}
        self.failures = {mid: Counter() for mid in TARGET_IDS}

    def start_frame(self, number):
        if self.previous is not None and number != self.previous + 1:
            raise RuntimeError(f"彩色帧不连续（{self.previous} → {number}），请重新采集。")
        self.previous = number
        self.count += 1

    def record(self, ids, poses):
        counts = Counter(ids)
        for mid, samples in self.samples.items():
            if not counts[mid]:
                self.failures[mid]["未检测到标签"] += 1
            elif counts[mid] > 1:
                self.failures[mid]["同帧出现多个相同 ID"] += 1
            elif mid not in poses:
                self.failures[mid]["PnP 解算失败或位姿无效"] += 1
            else:
                samples.append(poses[mid])

    def report(self):
        from camera.g01_chessboard_stability import print_stability

        for mid, samples in self.samples.items():
            print(f"\n标签 {mid} 稳定性（相机光学坐标系）")
            positions, rotvecs, errors, tilts = zip(*samples) if samples else ([], [], [], [])
            print_stability(np.asarray(positions) * 1000, rotvecs, np.asarray(errors),
                            self.failures[mid], self.count)
            if len(samples) >= 2:
                print(f"板面倾角（°）均值 {np.mean(tilts):.3f}，样本标准差 {np.std(tilts, ddof=1):.3f}，"
                      f"峰峰值 {np.ptp(tilts):.3f}。")


def detect_poses(frame, detector, K, dist, log_pose=False, test=None):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        ids = ids.ravel()
    else:
        ids = ()
    poses = {}
    data = []
    for mid, points in zip(ids, corners):
        if mid not in TARGET_IDS:
            continue
        pixels = points.reshape(4, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(OBJECT_POINTS, pixels, K, dist)
        if not ok or not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            continue
        rotation = cv2.Rodrigues(rvec)[0]
        if np.min((OBJECT_POINTS @ rotation.T + tvec.ravel())[:, 2]) <= 0:
            continue
        if log_pose or test is not None:
            projected = cv2.projectPoints(OBJECT_POINTS, rvec, tvec, K, dist)[0].reshape(4, 2)
            rmse = math.sqrt(np.mean(np.sum((projected - pixels)**2, axis=1)))
            tilt_deg = math.degrees(math.acos(min(1.0, abs(rotation[2, 2]))))
            if test is not None:
                poses[mid] = (tvec.ravel(), rvec.ravel(), rmse, tilt_deg)
        if log_pose:
            print(f"标签 {mid} 原始 PnP（相机光学坐标系）XYZ (m) {tvec.ravel().round(6).tolist()}，"
                  f"旋转向量 (rad) {rvec.ravel().round(6).tolist()}，板面倾角 {tilt_deg:.2f}°，"
                  f"重投影 RMSE {rmse:.3f} px", flush=True)
        cv2.drawFrameAxes(frame, K, dist, rvec, tvec, MARKER_LENGTH / 2)
        data.extend([*tvec.ravel().tolist(), *R.from_matrix(rotation).as_quat().tolist(), float(mid)])

    if test is not None:
        test.record(ids, poses)
    if not data:
        return None
    msg = Float64MultiArray(data=data)
    msg.layout.dim = [
        MultiArrayDimension(label=CAMERA_FRAME, size=len(data) // 8, stride=len(data)),
        MultiArrayDimension(label="pose", size=8, stride=8),
    ]
    return msg


def run_camera(pub, camera_info, test_mode=False):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = 5
    params.cornerRefinementMaxIterations = 30
    params.cornerRefinementMinAccuracy = 0.01
    detector = cv2.aruco.ArucoDetector(dictionary, params)
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, COLOR_WIDTH, COLOR_HEIGHT, rs.format.bgr8, FPS)
    profile = pipeline.start(config)
    try:
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        K, dist = color_calibration(intr, camera_info)
        print(f"彩色内参 {intr.width}×{intr.height}，来源 {camera_info or CALIBRATION_FILE}")
        test = StabilityTest() if test_mode else None
        if test:
            cv2.namedWindow("RealSense D435 ArUco", cv2.WINDOW_NORMAL)
            print(f"开始连续采集 {TEST_FRAMES} 帧，约需 {TEST_FRAMES / FPS:.0f} 秒。", flush=True)
        published = 0
        while rclpy.ok():
            color = pipeline.wait_for_frames().get_color_frame()
            if not color:
                if test:
                    raise RuntimeError("RealSense 未返回彩色帧。")
                continue
            if test:
                test.start_frame(color.get_frame_number())
            frame = np.asanyarray(color.get_data())
            msg = detect_poses(frame, detector, K, dist, log_pose=(published + 1) % 10 == 0, test=test)
            if msg is not None and rclpy.ok():
                pub.publish(msg)
                published += 1

            if test:
                counts = " | ".join(f"ID {mid}: {len(rows)}" for mid, rows in test.samples.items())
                cv2.putText(frame, f"Frames {test.count}/{TEST_FRAMES} | {counts} | Esc/Q: quit",
                            (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 220, 0), 2)
            cv2.imshow("RealSense D435 ArUco", frame)
            key = cv2.waitKey(1) & 0xFF
            if test and test.count == TEST_FRAMES:
                test.report()
                break
            if key in (27, ord('q'), ord('Q')):
                if test:
                    print(f"已中止测试，采集了 {test.count}/{TEST_FRAMES} 帧。")
                break

    finally:
        try:
            pipeline.stop()
        finally:
            cv2.destroyAllWindows()


def main(args=None):
    parser = argparse.ArgumentParser(description="在 RealSense 彩色光学坐标系中发布 ArUco 标签位姿")
    parser.add_argument("--test", action="store_true", help="连续采集 500 帧，按标签统计位姿稳定性后退出")
    parser.add_argument("--camera-info", type=Path, help="用 ROS CameraInfo YAML 覆盖默认的 g01_accuracy_calibration.json 内参")
    options, ros_args = parser.parse_known_args(args)
    if ros_args and ros_args[0] != "--ros-args":
        parser.error(f"未知参数 {' '.join(ros_args)}")
    rclpy.init(args=ros_args)
    node = None
    try:
        node = rclpy.create_node("realsense_aruco_pose_pub")
        node.get_logger().info(
            f"输出位姿坐标系 {CAMERA_FRAME}。"
            "每个标签的数据顺序为 [x, y, z, qx, qy, qz, qw, id]，"
            "位置单位为米，多个标签按此顺序逐组拼接。"
        )
        pub = node.create_publisher(Float64MultiArray, "/aruco_poses", 10)
        run_camera(pub, options.camera_info, options.test)
        return 0
    except KeyboardInterrupt:
        return 130
    except RuntimeError as error:
        print(f"ArUco 识别停止：{error}", flush=True)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
