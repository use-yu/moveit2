#!/usr/bin/env python3
"""
实际测试相同尺寸AprilTag识别稳定性大于aruco
注意不能贴透明胶带，反光，贴在平面上

使用 AprilTag 3 检测 RealSense 彩色画面中的 50 mm tag36h11 标签（ID 0 和 1），发布 /tag36h11_poses。
同时用 OpenCV ArUco DICT_4X4_50 检测 150 mm 标签（ID 22 和 23），发布 /aruco_poses。
依赖 pupil-apriltags 和带有 cv2.aruco.ArucoDetector 的 OpenCV。
python3 tag36h11.py 实时显示，按 Q 或 Esc 退出。
两种模式均按 ID 分别统计，每发布 10 次有效位姿打印一次当前帧的位姿解算结果。
python3 tag36h11.py --test 固定相机和标签，处理 500 帧并统计位姿稳定性。
跳过的帧和重复帧不计入 500 帧，实际处理但未识别的帧计为失败。
两种标签的坐标原点均在中心，正视正放时 X 向右。AprilTag 的 Y 向下、Z 向内。
ArUco 与 aruco.py 一致，Y 向上、Z 向外。
新版 generate_marker.py 按官方方向生成，旧版 OpenCV 生成的 0 号图相对该方向旋转 180°。



标签 1 tag36h11 原始位姿（相机光学坐标系）XYZ (m) [-0.0153, -0.057687, 0.409946]，旋转向量 (rad) [0.920153, 0.94713, -1.361908]，板面倾角 68.89°，重投影 RMSE 0.108 px
实际处理 500 帧，按彩色帧编号统计跳过 109 帧（不计入识别失败）
tag36h11 ID 0 有效位姿 0/500（0.0%），失败 500 帧
未检测到目标 500 帧
tag36h11 ID 1 有效位姿 500/500（100.0%），失败 0 帧
重投影 RMSE（px）均值 0.136，最大 0.195
X (mm) 均值 -15.295，样本标准差 0.010，峰峰值 0.077
Y (mm) 均值 -57.700，样本标准差 0.015，峰峰值 0.164
Z (mm) 均值 410.059，样本标准差 0.098，峰峰值 1.065
倾角 (°) 均值 68.877，样本标准差 0.015，峰峰值 0.142
中心偏移 (mm) RMS 0.100，最大 0.739
姿态偏差 (°) RMS 0.028，最大 0.139


0.525428 板面倾角 43.88°
重投影 RMSE（px）均值 0.214，最大 0.294
X (mm) 均值 43.337，样本标准差 0.019，峰峰值 0.124
Y (mm) 均值 113.913，样本标准差 0.064，峰峰值 0.505
Z (mm) 均值 525.516，样本标准差 0.215，峰峰值 1.880
倾角 (°) 均值 43.859，样本标准差 0.048，峰峰值 0.239
中心偏移 (mm) RMS 0.225，最大 1.549
姿态偏差 (°) RMS 0.108，最大 0.229


0.714939 倾角 44.56°
重投影 RMSE（px）均值 0.092，最大 0.157
X (mm) 均值 31.921，样本标准差 0.027，峰峰值 0.136
Y (mm) 均值 135.681，样本标准差 0.073，峰峰值 0.663
Z (mm) 均值 715.072，样本标准差 0.394，峰峰值 3.533
倾角 (°) 均值 44.558，样本标准差 0.039，峰峰值 0.226
中心偏移 (mm) RMS 0.401，最大 2.634
姿态偏差 (°) RMS 0.075，最大 0.204

0.81212  倾角 43.80°：
重投影 RMSE（px）均值 0.047，最大 0.105
X (mm) 均值 -3.313，样本标准差 0.028，峰峰值 0.134
Y (mm) 均值 161.117，样本标准差 0.091，峰峰值 0.810
Z (mm) 均值 829.112，样本标准差 0.477，峰峰值 4.214
倾角 (°) 均值 43.951，样本标准差 0.035，峰峰值 0.268
中心偏移 (mm) RMS 0.486，最大 2.757
姿态偏差 (°) RMS 0.083，最大 0.266

板面倾角 44.56°

0.790803 倾角 7.86°
重投影 RMSE（px）均值 0.199，最大 0.273
X (mm) 均值 8.778，样本标准差 0.022，峰峰值 0.119
Y (mm) 均值 144.248，样本标准差 0.051，峰峰值 0.403
Z (mm) 均值 790.549，样本标准差 0.312，峰峰值 2.395
倾角 (°) 均值 7.639，样本标准差 0.571，峰峰值 4.103
中心偏移 (mm) RMS 0.317，最大 1.792
姿态偏差 (°) RMS 0.927，最大 2.930

0.801014  板面倾角 20.14
重投影 RMSE（px）均值 0.273，最大 0.353
X (mm) 均值 8.863，样本标准差 0.024，峰峰值 0.109
Y (mm) 均值 148.180，样本标准差 0.142，峰峰值 1.067
Z (mm) 均值 801.415，样本标准差 0.742，峰峰值 5.501
倾角 (°) 均值 19.679，样本标准差 0.548，峰峰值 2.899
中心偏移 (mm) RMS 0.756，最大 3.150
姿态偏差 (°) RMS 0.670，最大 2.140

0.84166 板面倾角 30.66°
重投影 RMSE（px）均值 0.074，最大 0.141
X (mm) 均值 17.590，样本标准差 0.027，峰峰值 0.105
Y (mm) 均值 130.072，样本标准差 0.096，峰峰值 0.804
Z (mm) 均值 842.055，样本标准差 0.613，峰峰值 4.911
倾角 (°) 均值 30.689，样本标准差 0.070，峰峰值 0.504
中心偏移 (mm) RMS 0.620，最大 4.240
姿态偏差 (°) RMS 0.118，最大 0.504

0.843523 板面倾角 53.22°
重投影 RMSE（px）均值 0.055，最大 0.132
X (mm) 均值 16.179，样本标准差 0.025，峰峰值 0.106
Y (mm) 均值 103.657，样本标准差 0.076，峰峰值 0.571
Z (mm) 均值 843.274，样本标准差 0.634，峰峰值 4.699
倾角 (°) 均值 53.212，样本标准差 0.020，峰峰值 0.131
中心偏移 (mm) RMS 0.639，最大 3.433
姿态偏差 (°) RMS 0.055，最大 0.195
"""
import argparse
from collections import Counter
from dataclasses import dataclass
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

TAG_IDS = (0, 1)
TAG_SIZE_MM = 50.0  # 黑白交界处的边长，不含白边
ARUCO_IDS = (22, 23)
ARUCO_SIZE_MM = 150.0  # 黑色外框边长，不含白边
ALL_IDS = TAG_IDS + ARUCO_IDS
# AprilTag 按库返回的左下角起点排列，ArUco 按左上角起点排列，二者 Y 轴方向相反。
SQUARE = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]], dtype=float)
ARUCO_POINTS = SQUARE * (ARUCO_SIZE_MM / 2000)
TEST_FRAMES = 500
WIDTH, HEIGHT, FPS = 1920, 1080, 15
CALIBRATION = Path(__file__).resolve().parent / "camera/g01_accuracy_calibration.json"
WINDOW = "RealSense AprilTag 36h11 + ArUco 4x4"


def calibration(path):
    if path is None:
        data = json.loads(CALIBRATION.read_text(encoding="utf-8"))["intrinsics"]
        size = data["width"], data["height"]
        K = np.asarray(data["camera_matrix"], dtype=float)
        dist = np.asarray(data["distortion_coefficients"], dtype=float)
    else:
        import yaml
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        if data["distortion_model"] not in ("plumb_bob", "rational_polynomial"):
            raise ValueError("不支持该相机畸变模型")
        size = data["image_width"], data["image_height"]
        K = np.asarray(data["camera_matrix"]["data"], dtype=float).reshape(3, 3)
        dist = np.asarray(data["distortion_coefficients"]["data"], dtype=float)
    if size != (WIDTH, HEIGHT):
        raise ValueError(f"标定分辨率须为 {WIDTH}×{HEIGHT}")
    if (K.shape != (3, 3) or not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0
            or dist.shape not in ((5,), (8,)) or not np.isfinite(dist).all()):
        raise ValueError("内参矩阵或畸变系数无效")
    # estimate_tag_pose 只接收针孔内参，非零畸变时先校正整帧。
    maps = cv2.initUndistortRectifyMap(K, dist, None, K, size, cv2.CV_16SC2) if dist.any() else None
    return K, maps


def make_detector():
    from pupil_apriltags import Detector

    class TagDetector(Detector):
        def __del__(self):
            # pupil-apriltags 1.0.4.post11 先释放标签族。提前解除关联，避免析构时访问已释放内存。
            if getattr(self, "tag_detector_ptr", None):
                self.libc.apriltag_detector_clear_families.restype = None
                self.libc.apriltag_detector_clear_families(self.tag_detector_ptr)
                super().__del__()

    return TagDetector(families="tag36h11", nthreads=4, quad_decimate=1.0, refine_edges=1)


def detect(gray, detector, K):
    params = (K[0, 0], K[1, 1], K[0, 2], K[1, 2])
    tags = detector.detect(gray, estimate_tag_pose=True, camera_params=params,
                           tag_size=TAG_SIZE_MM / 1000)
    return {tag_id: select_tag(tags, tag_id) for tag_id in TAG_IDS}


def select_tag(tags, tag_id):
    matches = [tag for tag in tags if tag.tag_id == tag_id]
    if not matches:
        return None, "未检测到目标"
    if len(matches) > 1:
        return None, "同帧有多个相同 ID 的标签"
    tag = matches[0]
    if (not np.isfinite(tag.pose_R).all() or not np.isfinite(tag.pose_t).all()
            or tag.pose_t[2, 0] <= 0 or not np.isfinite(tag.pose_err)):
        return None, "位姿无效"
    return tag, None


@dataclass
class ArucoPose:
    tag_id: int
    corners: np.ndarray
    pose_R: np.ndarray
    pose_t: np.ndarray


def make_aruco_detector():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.cornerRefinementMinAccuracy = 0.01
    return cv2.aruco.ArucoDetector(dictionary, params)


def detect_aruco(gray, detector, K):
    corners, ids, _ = detector.detectMarkers(gray)
    ids = ids.ravel() if ids is not None else np.array([], dtype=int)
    results = {}
    for tag_id in ARUCO_IDS:
        matches = np.flatnonzero(ids == tag_id)
        if len(matches) != 1:
            results[tag_id] = None, "未检测到目标" if not len(matches) else "同帧有多个相同 ID 的标签"
            continue
        pixels = corners[matches[0]].reshape(4, 2).astype(np.float64)
        # 两种检测器共用已去畸变的灰度图。
        ok, rvec, tvec = cv2.solvePnP(ARUCO_POINTS, pixels, K, None)
        if not ok or not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            results[tag_id] = None, "位姿无效"
            continue
        rotation = cv2.Rodrigues(rvec)[0]
        if np.min((ARUCO_POINTS @ rotation.T + tvec.ravel())[:, 2]) <= 0:
            results[tag_id] = None, "标签角点深度无效"
            continue
        results[tag_id] = ArucoPose(tag_id, pixels, rotation, tvec), None
    return results


def family(tag_id):
    return "ArUco 4x4" if tag_id in ARUCO_IDS else "tag36h11"


def reprojection_rmse(tag, K):
    corners = ARUCO_POINTS if tag.tag_id in ARUCO_IDS else SQUARE * (TAG_SIZE_MM / 2000)
    pixels = (corners @ tag.pose_R.T + tag.pose_t.ravel()) @ K.T
    residual = pixels[:, :2] / pixels[:, 2:] - tag.corners
    return np.sqrt(np.mean(np.sum(residual ** 2, axis=1)))


def report(tag_id, samples, failures):
    count = len(samples)
    total = count + sum(failures.values())
    print(f"{family(tag_id)} ID {tag_id} 有效位姿 {count}/{total}（{count/total:.1%}），失败 {total-count} 帧")
    for reason, n in failures.items():
        print(f"{reason} {n} 帧")
    if not samples:
        return
    positions, matrices, errors = map(np.asarray, zip(*samples))
    print(f"重投影 RMSE（px）均值 {errors.mean():.3f}，最大 {errors.max():.3f}")
    if count < 2:
        print("有效帧不足，无法统计稳定性")
        return
    rotations = Rotation.from_matrix(matrices)
    angles = np.degrees((rotations.mean().inv() * rotations).magnitude())
    offsets = np.linalg.norm(positions - positions.mean(axis=0), axis=1)
    tilt = np.degrees(np.arccos(np.clip(abs(matrices[:, 2, 2]), 0, 1)))
    for label, values in zip(("X (mm)", "Y (mm)", "Z (mm)", "倾角 (°)"), (*positions.T, tilt)):
        print(f"{label} 均值 {values.mean():.3f}，样本标准差 {values.std(ddof=1):.3f}，峰峰值 {np.ptp(values):.3f}")
    for label, values in (("中心偏移 (mm)", offsets), ("姿态偏差 (°)", angles)):
        print(f"{label} RMS {np.sqrt(np.mean(values**2)):.3f}，最大 {values.max():.3f}")


def run(pipeline, publisher, aruco_publisher, detector, K, maps, test):
    import rclpy
    from std_msgs.msg import Float64MultiArray, MultiArrayDimension

    aruco_detector = make_aruco_detector()
    samples = {tag_id: [] for tag_id in ALL_IDS}
    failures = {tag_id: Counter() for tag_id in ALL_IDS}
    previous = None
    skipped = 0
    count = 0
    published = Counter()
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    while rclpy.ok():
        color = pipeline.wait_for_frames().get_color_frame()
        if not color:
            raise RuntimeError("未收到彩色帧")
        number = color.get_frame_number()
        if test and previous is not None:
            if number == previous:
                continue
            if number < previous:
                raise RuntimeError(f"彩色帧编号回退（{previous} → {number}），请检查相机连接")
            skipped += number - previous - 1
        previous = number
        count += 1
        frame = np.asanyarray(color.get_data())
        if maps is not None:
            frame = cv2.remap(frame, *maps, cv2.INTER_LINEAR)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        results = detect(gray, detector, K)
        results.update(detect_aruco(gray, aruco_detector, K))
        april_poses, aruco_poses = [], []
        for row, (tag_id, (tag, reason)) in enumerate(results.items()):
            if tag is None:
                if test:
                    failures[tag_id][reason] += 1
                continue
            xyz = tag.pose_t.ravel()
            rotation = Rotation.from_matrix(tag.pose_R)
            is_aruco = tag_id in ARUCO_IDS
            poses = aruco_poses if is_aruco else april_poses
            poses.extend([*xyz.tolist(), *rotation.as_quat().tolist(), float(tag_id)])
            published[tag_id] += 1
            rotvec = rotation.as_rotvec()
            log_pose = published[tag_id] % 10 == 0
            if test or log_pose:
                rmse = reprojection_rmse(tag, K)
            if log_pose:
                tilt = np.degrees(np.arccos(np.clip(abs(tag.pose_R[2, 2]), 0, 1)))
                print(f"标签 {tag.tag_id} {family(tag_id)} 原始位姿（相机光学坐标系）XYZ (m) {xyz.round(6).tolist()}，"
                      f"旋转向量 (rad) {rotvec.round(6).tolist()}，板面倾角 {tilt:.2f}°，"
                      f"重投影 RMSE {rmse:.3f} px", flush=True)
            if test:
                samples[tag_id].append((xyz * 1000, tag.pose_R, rmse))
            cv2.polylines(frame, [np.rint(tag.corners).astype(np.int32)], True, (0, 255, 0), 2)
            size_mm = ARUCO_SIZE_MM if is_aruco else TAG_SIZE_MM
            cv2.drawFrameAxes(frame, K, None, rotvec, xyz, size_mm / 2000)
            cv2.putText(frame, f"{family(tag_id)} ID {tag_id} XYZ (mm) {np.round(xyz*1000, 2)}",
                        (12, 70 + row * 36), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        for pub, poses in ((publisher, april_poses), (aruco_publisher, aruco_poses)):
            if not poses:
                continue
            msg = Float64MultiArray(data=poses)
            msg.layout.dim = [
                MultiArrayDimension(label="camera_color_optical_frame", size=len(poses) // 8, stride=len(poses)),
                MultiArrayDimension(label="pose", size=8, stride=8),
            ]
            pub.publish(msg)
        if test:
            valid = " | ".join(f"ID {i}: {len(samples[i])}" for i in ALL_IDS)
            cv2.putText(frame, f"Frames {count}/{TEST_FRAMES} | Valid {valid} | Skipped {skipped}",
                        (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow(WINDOW, frame)
        key = cv2.waitKey(1) & 255
        if test and count == TEST_FRAMES:
            print(f"实际处理 {count} 帧，按彩色帧编号统计跳过 {skipped} 帧（不计入识别失败）")
            for tag_id in ALL_IDS:
                report(tag_id, samples[tag_id], failures[tag_id])
            break
        if key in (27, ord("q"), ord("Q")):
            if test:
                print(f"已中止，采集了 {count}/{TEST_FRAMES} 帧")
            break


def main():
    parser = argparse.ArgumentParser(description="AprilTag 3 和 ArUco 4x4 实时检测与位姿估计")
    parser.add_argument("--test", action="store_true", help=f"处理 {TEST_FRAMES} 帧并统计稳定性，跳帧时继续采集")
    parser.add_argument("--camera-info", type=Path, help="用 ROS CameraInfo YAML 覆盖默认 JSON 内参")
    args, ros_args = parser.parse_known_args()
    if ros_args and ros_args[0] != "--ros-args":
        parser.error(f"未知参数 {' '.join(ros_args)}")
    K, maps = calibration(args.camera_info)
    detector = make_detector()
    import pyrealsense2 as rs
    import rclpy
    from std_msgs.msg import Float64MultiArray

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)
    rclpy.init(args=ros_args)
    node = None
    try:
        node = rclpy.create_node("realsense_tag36h11_pose_pub")
        pub = node.create_publisher(Float64MultiArray, "/tag36h11_poses", 10)
        aruco_pub = node.create_publisher(Float64MultiArray, "/aruco_poses", 10)
        pipeline.start(config)
        try:
            run(pipeline, pub, aruco_pub, detector, K, maps, args.test)
        finally:
            pipeline.stop()
    finally:
        cv2.destroyAllWindows()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (RuntimeError, ValueError, OSError, ImportError) as error:
        raise SystemExit(f"标签识别停止：{error}")
