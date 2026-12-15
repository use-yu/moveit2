#!/usr/bin/env python3
# 功能：连续采集 500 帧 RealSense 彩色图像，逐帧识别棋盘标定板并解算板中心位姿。
# 实时显示相机画面、识别角点和采集进度。位姿不做跨帧滤波或重投影误差筛选，统计结果打印到终端。
# 用法：固定相机和标定板后运行 python3 camera/g01_chessboard_stability.py。
"""
重投影 RMSE（px）均值 0.154，最大 0.163。
板中心坐标（mm）       均值     样本标准差     峰峰值
           X       51.364        0.028        0.125
           Y       -7.385        0.003        0.021
           Z      800.195        0.038        0.259
板中心偏移（mm） RMS 0.047，最大 0.212。
姿态角偏差（°） RMS 0.005，最大 0.017。
"""
import argparse
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
import os
from queue import Queue
from threading import Event

import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from .g01_handeye_calibration import ChessboardCamera, PATTERN, SQUARE_M
else:
    from g01_handeye_calibration import ChessboardCamera, PATTERN, SQUARE_M


FRAME_COUNT = 500
WIDTH, HEIGHT, FPS = 1920, 1080, 15
BOARD_CENTER_M = np.array([(PATTERN[0] - 1) / 2, (PATTERN[1] - 1) / 2, 0]) * SQUARE_M
BOARD_AXES = np.diag([1, -1, -1])


def capture_frames(camera, frames, live, stop):
    # 采集和解算并行。灰度帧按顺序排队，预览只保留最新一张彩色帧。
    cv = camera.cv
    previous_number = None
    try:
        print(f"正在采集 {FRAME_COUNT} 帧，约需 {FRAME_COUNT / FPS:.0f} 秒。", flush=True)
        for number_in_run in range(1, FRAME_COUNT + 1):
            if stop.is_set():
                break
            frame = camera.pipeline.wait_for_frames(timeout_ms=5000).get_color_frame()
            if not frame:
                raise RuntimeError("RealSense 未返回彩色帧。")
            number = frame.get_frame_number()
            if previous_number is not None and number != previous_number + 1:
                raise RuntimeError(f"彩色帧不连续（{previous_number} → {number}），请重新采集。")
            previous_number = number
            color = np.asanyarray(frame.get_data())
            frames.put((number_in_run, cv.cvtColor(color, cv.COLOR_BGR2GRAY)))
            live.append((number_in_run, color.copy()))
    finally:
        frames.put(None)


def measure_frames(camera, frames, detected, stop):
    from sensor_msgs.msg import Image

    cv = camera.cv
    intrinsics = np.asarray(camera.info.k).reshape(3, 3)
    distortion = np.asarray(camera.info.d)
    positions = []
    rotvecs = []
    reprojection = []
    failures = Counter()
    # 复用手眼标定的单帧棋盘识别和 PnP 解算，包括棋盘角点排序。
    image = Image(width=WIDTH, height=HEIGHT, encoding="mono8", step=WIDTH)
    image.header.frame_id = camera.info.header.frame_id
    while not stop.is_set():
        sample = frames.get()
        if sample is None or stop.is_set():
            break
        number, frame = sample
        image.data = frame.tobytes()
        result = camera.detect_chessboard(image, camera.info, failures)
        preview = cv.cvtColor(frame, cv.COLOR_GRAY2BGR)
        status = "Searching for chessboard"
        if result is not None:
            pose, rmse, corners = result
            rotation = pose[:3, :3]
            center = pose[:3, 3] + rotation @ BOARD_CENTER_M
            positions.append(center * 1000)
            # 沿用精度测试的板中心坐标系，X 沿列，Y 反行方向，Z 朝正面。
            rotvec = Rotation.from_matrix(rotation @ BOARD_AXES).as_rotvec()
            rotvecs.append(rotvec)
            reprojection.append(rmse)
            cv.drawChessboardCorners(preview, PATTERN, corners, True)
            cv.drawFrameAxes(preview, intrinsics, distortion, rotvec, center, 2 * SQUARE_M)
            status = f"Board detected | RMSE {rmse:.3f} px"
        detected.append((number, preview, status, len(positions)))
    return np.asarray(positions), rotvecs, np.asarray(reprojection), failures


def preview_capture(camera):
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("实时预览需要桌面图形会话。")

    cv = camera.cv
    window = "G01 Chessboard Stability"
    frames = Queue()
    live = deque([(0, np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8))], maxlen=1)
    detected = deque([(0, live[0][1], "Waiting for frames", 0)], maxlen=1)
    stop = Event()
    try:
        cv.namedWindow(window, cv.WINDOW_NORMAL)
        camera.open_usb(width=WIDTH, height=HEIGHT, fps=FPS)
        with ThreadPoolExecutor(max_workers=2) as workers:
            capture = workers.submit(capture_frames, camera, frames, live, stop)
            analysis = workers.submit(measure_frames, camera, frames, detected, stop)
            displayed = None
            try:
                while True:
                    captured, color = live[0]
                    checked, preview, status, found = detected[0]
                    if (captured, checked) != displayed:
                        # 首帧解算前显示相机画面，之后显示带识别结果的对应帧。
                        screen = (preview if checked else color).copy()
                        captions = (
                            f"Captured {captured}/{FRAME_COUNT} | Analyzed {checked}/{FRAME_COUNT} | Detected {found}",
                            status,
                            "Esc / Q: quit",
                        )
                        for caption, y in zip(captions, (26, 51, 76)):
                            origin = (12, y)
                            cv.putText(screen, caption, origin, cv.FONT_HERSHEY_SIMPLEX, 0.60, (0, 0, 0), 4)
                            cv.putText(screen, caption, origin, cv.FONT_HERSHEY_SIMPLEX, 0.60, (255, 255, 255), 1)
                        cv.imshow(window, screen)
                        displayed = captured, checked
                    key = cv.waitKey(15) & 0xFF
                    try:
                        visible = cv.getWindowProperty(window, cv.WND_PROP_VISIBLE)
                    except cv.error:
                        visible = 1  # 部分 HighGUI 后端不支持查询窗口状态。
                    if key in (27, ord("q"), ord("Q")) or visible < 1:
                        raise KeyboardInterrupt
                    if capture.done():
                        capture.result()
                    if analysis.done():
                        result = analysis.result()
                        capture.result()
                        return result
            finally:
                stop.set()
    except cv.error as error:
        raise RuntimeError(f"OpenCV 识别或预览失败：{error}") from error
    finally:
        try:
            camera.close()
        finally:
            try:
                cv.destroyWindow(window)
            except cv.error:
                pass  # 窗口可能已被关闭。


def print_stability(positions, rotvecs, reprojection, failures, total):
    count = len(positions)
    print(f"识别成功 {count}/{total} 帧（{count / total:.1%}），失败 {total - count} 帧。")
    for reason, n in failures.most_common():
        print(f"识别失败 {n} 帧：{reason}")
    if count:
        print(f"重投影 RMSE（px）均值 {reprojection.mean():.3f}，最大 {reprojection.max():.3f}。")
    if count < 2:
        print("稳定性统计至少需要两帧有效位姿。")
        return

    mean_xyz = positions.mean(axis=0)
    print("板中心坐标（mm）       均值     样本标准差     峰峰值")
    for axis, mean, std, span in zip("XYZ", mean_xyz, positions.std(axis=0, ddof=1), np.ptp(positions, axis=0)):
        print(f"{axis:>12} {mean:12.3f} {std:12.3f} {span:12.3f}")

    distances = np.linalg.norm(positions - mean_xyz, axis=1)
    rotations = Rotation.from_rotvec(rotvecs)
    angles = np.degrees((rotations.mean().inv() * rotations).magnitude())
    for label, values in (("板中心偏移（mm）", distances), ("姿态角偏差（°）", angles)):
        print(f"{label} RMS {np.sqrt(np.mean(values**2)):.3f}，最大 {values.max():.3f}。")


def main():
    parser = argparse.ArgumentParser(description="实时预览棋盘标定板识别，连续采集 500 帧并打印稳定性分析。")
    parser.parse_args()

    camera = ChessboardCamera(None, argparse.Namespace(start_camera=True))
    positions, rotvecs, reprojection, failures = preview_capture(camera)
    print_stability(positions, rotvecs, reprojection, failures, FRAME_COUNT)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit("已中止。") from None
    except (ImportError, OSError, RuntimeError) as error:
        raise SystemExit(f"运行失败：{error}") from None
