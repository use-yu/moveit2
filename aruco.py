#!/usr/bin/env python3
"""
RealSense + ArUco + ROS 2 位姿识别。

1. 保留彩色亚像素角点，通过 IPPE 生成候选位姿，以重投影误差检查图像一致性。
2. 将标签内部的深度点变换到彩色光学坐标系，独立用 RANSAC 拟合平面。
   平面与标签中心射线的交点用于核验 Z，可信法线可区分重投影误差接近的候选。
   深度无效、两路距离不一致或法线区分度不足时，使用彩色重投影误差选解。
3. 默认用所选 PnP 位姿的平移，避免固定加权把两路系统偏差带入输出。
   提供 --depth-calibration JSON 时，按最近的实测距离和视角扣除两路偏差，
   再根据各自方差和本帧拟合残差给深度加权。超出测量覆盖或校正后仍冲突时用 PnP。
   JSON 为记录数组，每条含 distance_m、angle_deg、pnp_bias_mm、depth_bias_mm、
   pnp_std_mm、depth_std_mm。距离是彩色光轴 Z，角度是中心视线与平面法线的夹角
   （取锐角）。偏差为各方法均值减参考 Z，标准差用同一条件下的重复测量计算。
   当前匹配容差为 0.08 m 和 10°。校准采样可用 --depth-weight 0 获取纯彩色选解
   和独立深度检测值，便于核对两路原始读数。
4. 继续用四元数连续化、位置 EMA 和旋转 SLERP 稳定 /aruco_poses 输出。

历史纯彩色稳定性记录

4X4_50 0.045单标签
640×480 @ 30 FPS
z 约 12.67 mm 峰峰
姿态：约 2° 峰峰

1920×1080 @ 15 FPS
x:0.26 mm 峰峰
y:0.88 mm 峰峰
z:4.43 mm 峰峰
姿态：约 0.4° 峰峰

4X4_50 0.045单标签
1920×1080 @ 15 FPS
x:0.1 mm 峰峰
y: 0.06 mm 峰峰
z:1.15 mm 峰峰
姿态：约 0.13° 峰峰

4X4_50 0.0545单标签
1920×1080 @ 15 FPS
在约 0.659 m ：
x：0.034 mm 峰峰

y：0.028 mm 峰峰

z：0.471 mm 峰峰

姿态：约 0.1° 峰峰


"""
import argparse
from dataclasses import dataclass
import json
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs

import rclpy
from std_msgs.msg import Float64MultiArray, MultiArrayDimension
from scipy.spatial.transform import Rotation as R

CAMERA_FRAME = "camera_color_optical_frame"
COLOR_WIDTH, COLOR_HEIGHT, FPS = 1920, 1080, 15
DEPTH_WIDTH, DEPTH_HEIGHT = 848, 480
MIN_DEPTH_POINTS = 20
MAX_DEPTH_PNP_GAP_M = 0.025
PLANE_INLIER_TOLERANCE_M = 0.004
PLANE_MIN_INLIER_FRACTION = 0.65
MAX_POSE_REPROJECTION_GAP_PX = 0.25
CALIBRATION_DISTANCE_WINDOW_M = 0.08
CALIBRATION_ANGLE_WINDOW_DEG = 10.0

# -----------------------------
# ArUco settings (OpenCV 4.11.0)
# -----------------------------
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
# aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
params = cv2.aruco.DetectorParameters()
params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
detector = cv2.aruco.ArucoDetector(aruco_dict, params)

target_ids = {23, 33}

marker_length = 0.06  # meters (确认这个长度与角点定义一致)

half_len = marker_length / 2.0
obj_points = np.array([
    [-half_len,  half_len, 0.0],
    [ half_len,  half_len, 0.0],
    [ half_len, -half_len, 0.0],
    [-half_len, -half_len, 0.0]
], dtype=np.float64)

# -----------------------------
# Stabilization parameters
# -----------------------------
ENABLE_FILTER = True
ENABLE_OUTLIER_REJECT = True

# EMA/SLERP smoothing factor (0~1): 越小越稳但延迟越大
ALPHA_POS = 0.2   # translation EMA
ALPHA_ROT = 0.2   # rotation SLERP

# Outlier thresholds
MAX_POS_JUMP_M = 0.05        # 5 cm
MAX_ANG_JUMP_DEG = 10.0      # 10 degrees

# Auto reacquire: prevents "stuck with []" when marker truly moves
DROP_LIMIT = 5               # 连续丢 5 帧后自动重新锁定（可调：2~10）
drop_count = {}              # mid -> 连续丢帧次数

# State caches per marker id
last_pos = {}    # mid -> (3,1)
last_quat = {}   # mid -> (4,) xyzw


@dataclass(frozen=True)
class DepthPlane:
    normal: np.ndarray
    offset_m: float
    rms_m: float
    spread_m: float

    def center_z(self, tvec):
        ray = tvec.ravel() / tvec[2, 0]
        denominator = float(self.normal @ ray)
        if abs(denominator) < 0.3:
            return None
        z = self.offset_m / denominator
        return z if z > 0 else None


@dataclass(frozen=True)
class DepthCalibration:
    distance_m: float
    angle_deg: float
    pnp_bias_mm: float
    depth_bias_mm: float
    pnp_std_mm: float
    depth_std_mm: float


def reproj_error(obj_pts, img_pts, rvec, tvec, K, dist):
    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)
    proj = proj.reshape(-1, 2)
    return float(np.mean(np.linalg.norm(proj - img_pts, axis=1)))


def acute_angle_deg(a, b):
    cosine = abs(float(a @ b)) / (np.linalg.norm(a) * np.linalg.norm(b))
    return float(np.degrees(np.arccos(np.clip(cosine, 0.0, 1.0))))


def normal_error_deg(rvec, plane):
    normal = R.from_rotvec(rvec.ravel()).as_matrix()[:, 2]
    return acute_angle_deg(normal, plane.normal)


def ippe_candidates(obj_pts, img_pts, K, dist):
    ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(
        obj_pts, img_pts, K, dist,
        flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    if not ok:
        return []

    candidates = [(reproj_error(obj_pts, img_pts, rv, tv, K, dist), rv, tv)
                  for rv, tv in zip(rvecs, tvecs) if corners_in_front(obj_pts, rv, tv)]
    return sorted(candidates, key=lambda pose: pose[0])


def select_pose(candidates, obj_pts, img_pts, K, dist, plane):
    """允许可信深度平面区分重投影误差相近的 IPPE 前方解。"""
    error, rvec, tvec = candidates[0]
    selected_by_plane = False
    if plane is not None and len(candidates) > 1:
        alt_error, alt_rvec, alt_tvec = candidates[1]
        alt_z = plane.center_z(alt_tvec)
        angle_margin = max(1.0, np.degrees(np.arctan2(plane.rms_m, plane.spread_m)))
        alt_normal_error = normal_error_deg(alt_rvec, plane)
        if (alt_error - error <= MAX_POSE_REPROJECTION_GAP_PX
                and alt_z is not None and abs(alt_z - alt_tvec[2, 0]) <= MAX_DEPTH_PNP_GAP_M
                and alt_normal_error <= 10.0
                and alt_normal_error + angle_margin < normal_error_deg(rvec, plane)):
            error, rvec, tvec = alt_error, alt_rvec, alt_tvec
            selected_by_plane = True

    refined_rvec, refined_tvec = cv2.solvePnPRefineLM(obj_pts, img_pts, K, dist, rvec.copy(), tvec.copy())
    if (corners_in_front(obj_pts, refined_rvec, refined_tvec)
            and reproj_error(obj_pts, img_pts, refined_rvec, refined_tvec, K, dist) <= error
            and (not selected_by_plane
                 or normal_error_deg(refined_rvec, plane) <= alt_normal_error + angle_margin)):
        return refined_rvec, refined_tvec, selected_by_plane
    return rvec, tvec, selected_by_plane


def corners_in_front(obj_pts, rvec, tvec):
    if not (np.isfinite(rvec).all() and np.isfinite(tvec).all()):
        return False
    rotation, _ = cv2.Rodrigues(rvec)
    return np.all(obj_pts @ rotation[2] + tvec[2, 0] > 0)


def color_calibration(intr, path):
    if path is None:
        K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]], dtype=np.float64)
        dist = np.asarray(intr.coeffs, dtype=np.float64)
        if intr.model == rs.distortion.none:
            dist = np.zeros(5)
        elif intr.model != rs.distortion.brown_conrady and not (
            intr.model in (rs.distortion.inverse_brown_conrady, rs.distortion.modified_brown_conrady)
            and not np.any(dist)
        ):
            raise RuntimeError("彩色流的畸变模型需要用 --camera-info 提供 OpenCV 兼容内参。")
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


def configure_depth(device, args):
    sensor = device.first_depth_sensor()
    sensor.set_option(rs.option.visual_preset, int(rs.rs400_visual_preset.high_accuracy))
    sensor.set_option(rs.option.depth_units, args.depth_units)
    unit = sensor.get_depth_scale()
    if not np.isclose(unit, args.depth_units, rtol=1e-5, atol=0):
        raise RuntimeError(f"相机实际深度单位 {unit:g} m 与请求值 {args.depth_units:g} m 不一致。")
    print(f"深度流 {DEPTH_WIDTH}×{DEPTH_HEIGHT} @ {FPS} FPS，High Accuracy，单位 {unit:g} m")

    if args.a_factor is not None:
        advanced = rs.rs400_advanced_mode(device)
        if not advanced.is_enabled():
            raise RuntimeError("请在 RealSense Viewer 启用 Advanced Mode 后使用 --a-factor。")
        factor = advanced.get_amp_factor()
        factor.a_factor = args.a_factor
        advanced.set_amp_factor(factor)
        applied = advanced.get_amp_factor().a_factor
        if not np.isclose(applied, args.a_factor, atol=1e-6):
            raise RuntimeError(f"相机实际 A-factor {applied:g} 与请求值 {args.a_factor:g} 不一致。")
        print(f"A-factor {applied:g}")


def marker_depth_plane(vertices, color_pixels, corners, color_from_depth):
    """用标签内侧的彩色光学系深度点独立拟合平面。"""
    center = corners.mean(axis=0)
    polygon = center + 0.65 * (corners - center)
    low, high = polygon.min(axis=0), polygon.max(axis=0)
    in_box = ((color_pixels >= low) & (color_pixels <= high)).all(axis=1)
    pixels = color_pixels[in_box]
    points = vertices[in_box]
    inside = np.ones(len(pixels), dtype=bool)
    edges = np.roll(polygon, -1, axis=0) - polygon
    for corner, edge in zip(polygon, edges):
        # ArUco 四角在图像中按顺时针排列。
        offset = pixels - corner
        inside &= edge[0] * offset[:, 1] - edge[1] * offset[:, 0] >= 0
    points = points[inside & np.isfinite(points).all(axis=1) & (points[:, 2] > 0)]
    if len(points) < MIN_DEPTH_POINTS:
        return None

    rotation, translation = color_from_depth
    return fit_depth_plane(points @ rotation.T + translation)


def fit_depth_plane(points):
    if len(points) < MIN_DEPTH_POINTS:
        return None

    # 用小批量点挑选 RANSAC 候选，再用完整点集检查并细化平面。
    triples = points[np.random.default_rng(0).integers(len(points), size=(48, 3))]
    normals = np.cross(triples[:, 1] - triples[:, 0], triples[:, 2] - triples[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-8
    normals = normals[valid] / lengths[valid, None]
    if not len(normals):
        return None

    offsets = np.einsum("ij,ij->i", normals, triples[valid, 0])
    sample = points[np.linspace(0, len(points) - 1, min(len(points), 256), dtype=int)]
    errors = np.abs(sample @ normals.T - offsets)
    best = np.count_nonzero(errors <= PLANE_INLIER_TOLERANCE_M, axis=0).argmax()
    inliers = points[np.abs(points @ normals[best] - offsets[best]) <= PLANE_INLIER_TOLERANCE_M]
    if len(inliers) < max(MIN_DEPTH_POINTS, PLANE_MIN_INLIER_FRACTION * len(points)):
        return None

    centroid = inliers.mean(axis=0)
    _, singular_values, axes = np.linalg.svd(inliers - centroid, full_matrices=False)
    spread_m, rms_m = singular_values[1:] / np.sqrt(len(inliers))
    if spread_m < 0.004 or rms_m > 0.0025:
        return None
    normal = axes[-1]
    return DepthPlane(normal, float(normal @ centroid), float(rms_m), float(spread_m))


def load_depth_calibration(path):
    if path is None:
        return ()
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(data, list) or not data:
            raise ValueError("需要至少一条标定记录")
        rows = []
        for values in data:
            row = DepthCalibration(**values)
            if (not np.isfinite(tuple(values.values())).all() or row.distance_m <= 0
                    or not 0 <= row.angle_deg < 90 or min(row.pnp_std_mm, row.depth_std_mm) <= 0):
                raise ValueError("需要有限数值、正距离、正标准差和 [0, 90) 度视角")
            rows.append(row)
    except (OSError, TypeError, ValueError) as error:
        raise RuntimeError(f"无法使用深度融合标定 {path}：{error}") from error
    return rows


def fuse_depth_position(rvec, tvec, plane, depth_z, calibrations, weight_limit):
    if depth_z is None or not calibrations or weight_limit == 0 or normal_error_deg(rvec, plane) > 10:
        return tvec, 0.0

    pnp_z = tvec[2, 0]
    angle = acute_angle_deg(plane.normal, tvec.ravel())
    offsets = [(abs(row.distance_m - pnp_z) / CALIBRATION_DISTANCE_WINDOW_M,
                abs(row.angle_deg - angle) / CALIBRATION_ANGLE_WINDOW_DEG, row)
               for row in calibrations]
    nearby = [(distance, view, row) for distance, view, row in offsets if distance <= 1 and view <= 1]
    if not nearby:
        return tvec, 0.0
    _, _, row = min(nearby, key=lambda entry: entry[0]**2 + entry[1]**2)

    pnp_corrected = pnp_z - row.pnp_bias_mm * 0.001
    depth_corrected = depth_z - row.depth_bias_mm * 0.001
    plane_ray_dot = abs(float(plane.normal @ (tvec.ravel() / pnp_z)))
    pnp_variance = (row.pnp_std_mm * 0.001)**2
    depth_variance = (row.depth_std_mm * 0.001)**2 + (plane.rms_m / plane_ray_dot)**2
    combined_std = np.sqrt(pnp_variance + depth_variance)
    if (min(pnp_corrected, depth_corrected) <= 0
            or abs(depth_corrected - pnp_corrected) > max(0.003, 3.0 * combined_std)):
        return tvec, 0.0

    weight = min(weight_limit, pnp_variance / (pnp_variance + depth_variance))
    z = (1 - weight) * pnp_corrected + weight * depth_corrected
    return tvec * (z / pnp_z), weight


def quat_continuity(mid, q_xyzw):
    """
    Make quaternion continuous: if dot(prev, curr)<0 => negate curr.
    """
    if mid in last_quat:
        if float(np.dot(last_quat[mid], q_xyzw)) < 0.0:
            q_xyzw = -q_xyzw
    return q_xyzw


def quat_angle_deg(q1, q2):
    """
    Quaternion angle difference in degrees.
    Both are xyzw.
    """
    d = float(np.dot(q1, q2))
    d = max(-1.0, min(1.0, abs(d)))
    ang = 2.0 * np.arccos(d)  # rad
    return float(ang * 180.0 / np.pi)


def slerp_quat(q_prev, q_curr, alpha):
    """
    SLERP between two quaternions (xyzw). alpha in [0,1].
    """
    if float(np.dot(q_prev, q_curr)) < 0.0:
        q_curr = -q_curr

    r_prev = R.from_quat(q_prev)
    r_curr = R.from_quat(q_curr)
    r_rel = r_prev.inv() * r_curr
    r_filt = r_prev * R.from_rotvec(r_rel.as_rotvec() * alpha)
    return r_filt.as_quat()


def run_camera(pub, args):
    calibrations = load_depth_calibration(args.depth_calibration)
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, COLOR_WIDTH, COLOR_HEIGHT, rs.format.bgr8, FPS)
    if not args.rgb_only:
        config.enable_stream(rs.stream.depth, DEPTH_WIDTH, DEPTH_HEIGHT, rs.format.z16, FPS)

    profile = pipeline.start(config)
    try:
        color_profile = rs.video_stream_profile(profile.get_stream(rs.stream.color))
        intr = color_profile.get_intrinsics()

        K, dist = color_calibration(intr, args.camera_info)
        print(f"彩色内参 {intr.width}×{intr.height}，来源 {args.camera_info or 'RealSense SDK'}")
        print("K=\n", K)
        print("dist=", dist)

        if not args.rgb_only:
            configure_depth(profile.get_device(), args)
            depth_profile = profile.get_stream(rs.stream.depth)
            extrinsics = depth_profile.get_extrinsics_to(color_profile)
            # librealsense 的外参旋转按列存储，点云顶点仍在深度光学系。
            color_from_depth = (np.array(extrinsics.rotation).reshape(3, 3, order="F"),
                                np.array(extrinsics.translation))
            cloud = rs.pointcloud()
            if not args.no_depth_temporal:
                to_disparity = rs.disparity_transform(True)
                temporal = rs.temporal_filter(0.4, 20, 0)
                to_depth = rs.disparity_transform(False)

        counter = 0

        while rclpy.ok():
            counter += 1

            frames = pipeline.wait_for_frames()
            color = frames.get_color_frame()
            depth = frames.get_depth_frame() if not args.rgb_only else None
            if depth and not args.no_depth_temporal:
                depth = to_depth.process(temporal.process(to_disparity.process(depth))).as_depth_frame()
            if not color:
                continue

            frame = np.asanyarray(color.get_data())  # BGR
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            corners, ids, _ = detector.detectMarkers(gray)

            msg = Float64MultiArray()
            data = []  # [x y z qx qy qz qw id] * N

            if ids is not None and len(ids) > 0:
                ids = ids.flatten().astype(int)
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                if depth and target_ids.intersection(ids):
                    cloud.map_to(color)
                    points = cloud.calculate(depth)
                    vertices = np.asanyarray(points.get_vertices()).view(np.float32).reshape(-1, 3)
                    uv = np.asanyarray(points.get_texture_coordinates()).view(np.float32).reshape(-1, 2)
                    color_pixels = uv * np.array([intr.width, intr.height], dtype=np.float32)

                for i, mid in enumerate(ids):
                    if mid not in target_ids:
                        continue

                    img_points = corners[i].reshape(-1, 2).astype(np.float64)

                    candidates = ippe_candidates(obj_points, img_points, K, dist)
                    if not candidates:
                        continue

                    plane = marker_depth_plane(vertices, color_pixels, img_points, color_from_depth) if depth else None
                    rvec_cm, t_cm, selected_by_plane = select_pose(
                        candidates, obj_points, img_points, K, dist, plane if args.depth_weight > 0 else None,
                    )
                    depth_z = plane.center_z(t_cm) if plane is not None else None
                    position, weight = fuse_depth_position(rvec_cm, t_cm, plane, depth_z, calibrations, args.depth_weight)
                    if counter % 20 == 0 and not args.rgb_only:
                        depth_text = f"{depth_z * 1000:.2f}" if depth_z is not None else "无有效值"
                        selection = "深度平面" if selected_by_plane else "彩色"
                        diagnostics = ""
                        if depth_z is not None:
                            delta_mm = (depth_z - t_cm[2, 0]) * 1000
                            view_angle = acute_angle_deg(plane.normal, t_cm.ravel())
                            diagnostics = (f"，深度−PnP {delta_mm:+.2f} mm，"
                                           f"平面 RMS {plane.rms_m * 1000:.2f} mm，视角 {view_angle:.1f}°")
                        print(f"标签 {mid}，Z (mm) PnP {t_cm[2, 0] * 1000:.2f}，"
                              f"深度 {depth_text}，融合 {position[2, 0] * 1000:.2f}，"
                              f"深度权重 {weight:.1%}，选解 {selection}{diagnostics}")
                    cv2.drawFrameAxes(frame, K, dist, rvec_cm, position, marker_length * 0.5)
                    q = R.from_rotvec(rvec_cm.ravel()).as_quat()

                    # ---- quaternion continuity ----
                    q = quat_continuity(mid, q)

                    # ---- outlier rejection + auto reacquire ----
                    if ENABLE_OUTLIER_REJECT and (mid in last_pos) and (mid in last_quat):
                        pos_jump = float(np.linalg.norm(position - last_pos[mid]))
                        ang_jump = quat_angle_deg(last_quat[mid], q)

                        if (pos_jump > MAX_POS_JUMP_M) or (ang_jump > MAX_ANG_JUMP_DEG):
                            drop_count[mid] = drop_count.get(mid, 0) + 1

                            # 丢几帧以抵抗偶发跳解
                            if drop_count[mid] < DROP_LIMIT:
                                continue

                            # 超过阈值：认为目标在移动/基准改变，接受当前帧作为新基准
                            drop_count[mid] = 0

                    # ---- filtering (optional) ----
                    if ENABLE_FILTER:
                        if mid in last_pos:
                            position = ALPHA_POS * position + (1.0 - ALPHA_POS) * last_pos[mid]
                        if mid in last_quat:
                            q = slerp_quat(last_quat[mid], q, ALPHA_ROT)

                    # update caches (and clear drop counter)
                    drop_count[mid] = 0
                    last_pos[mid] = position
                    last_quat[mid] = q

                    data.extend([
                        float(position[0, 0]),
                        float(position[1, 0]),
                        float(position[2, 0]),
                        float(q[0]),
                        float(q[1]),
                        float(q[2]),
                        float(q[3]),
                        float(mid)
                    ])

            msg.data = data

            if counter % 20 == 0:
                print(msg.data)
                print("*" * 40)

            if msg.data and rclpy.ok():
                # Float64MultiArray 没有 Header，在第一维标签中传递位姿坐标系。
                msg.layout.dim = [MultiArrayDimension(label=CAMERA_FRAME, size=len(data) // 8, stride=len(data)),
                                  MultiArrayDimension(label="pose", size=8, stride=8)]
                pub.publish(msg)

            cv2.imshow("RealSense D435 ArUco", frame)
            if (cv2.waitKey(1) & 0xFF) == ord('q'):
                break

    finally:
        try:
            pipeline.stop()
        finally:
            cv2.destroyAllWindows()


def main(args=None):
    parser = argparse.ArgumentParser(description="在 RealSense 彩色光学坐标系中发布 ArUco 标签位姿")
    parser.add_argument("--rgb-only", action="store_true", help="仅用彩色图像和 PnP，可用于对照")
    parser.add_argument("--depth-units", type=float, default=0.0001, help="深度量化单位（m，默认 0.0001）")
    parser.add_argument("--no-depth-temporal", action="store_true", help="关闭深度时域滤波，适合运动场景")
    parser.add_argument("--a-factor", type=float, help="设置 RealSense Advanced Mode 的 A-factor")
    parser.add_argument("--depth-calibration", type=Path, help="各距离和视角的实测融合标定 JSON")
    parser.add_argument("--depth-weight", type=float, default=1.0, help="深度融合权重上限（0 时只诊断深度）")
    parser.add_argument("--camera-info", type=Path, help="1920×1080 原始彩色相机的 ROS CameraInfo 标定 YAML")
    options, ros_args = parser.parse_known_args(args)
    if ros_args and ros_args[0] != "--ros-args":
        parser.error(f"未知参数 {' '.join(ros_args)}")
    if not np.isfinite(options.depth_units) or options.depth_units <= 0:
        parser.error("--depth-units 必须为有限正数。")
    if not 0 <= options.depth_weight <= 1:
        parser.error("--depth-weight 必须在 [0, 1] 内。")
    if options.rgb_only and options.depth_calibration is not None:
        parser.error("--depth-calibration 需要启用深度。")
    if options.a_factor is not None and (options.rgb_only or not np.isfinite(options.a_factor) or options.a_factor < 0):
        parser.error("--a-factor 需要启用深度，且必须为有限非负数。")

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
        run_camera(pub, options)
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
