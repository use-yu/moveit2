#!/usr/bin/env python3
# -----------------------------
# RealSense + ArUco + ROS 2 (SciPy quaternion)
# OpenCV 4.11.0 ArUco: use ArucoDetector + solvePnPGeneric(IPPE_SQUARE)
# Stabilize pose by:
#   1) choose best IPPE solution via reprojection error + z>0
#   2) quaternion hemisphere continuity (dot<0 => negate)
#   3) optional EMA for translation + SLERP for rotation
#   4) outlier rejection with auto-reacquire (prevents "stuck no output" when marker moves)
# -----------------------------
"""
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
import argparse  # 用 argparse 区分本脚本参数和 ROS 参数。

import cv2  # 使用 OpenCV 检测标签、求位姿并显示画面。
import numpy as np  # 使用 NumPy 表示图像、角点和相机参数。
import pyrealsense2 as rs  # 使用 RealSense SDK 获取彩色帧和相机内参。

import rclpy  # 创建 ROS 2 节点和发布者。
# 使用浮点数组传位姿，并用维度标签标记坐标系。
from std_msgs.msg import Float64MultiArray, MultiArrayDimension
from scipy.spatial.transform import Rotation as R  # 用 SciPy 在旋转向量和四元数之间转换。

CAMERA_FRAME = "camera_color_optical_frame"  # 约定识别结果都用彩色相机的光学坐标系表达。

# -----------------------------
# ArUco settings (OpenCV 4.11.0)
# -----------------------------
# 选择 4×4 编码、含 50 个编号的 ArUco 字典。
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
# aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
params = cv2.aruco.DetectorParameters()  # 创建角点检测参数对象。
# 用亚像素方法细化角点，减小后续位姿解算的抖动。
params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
detector = cv2.aruco.ArucoDetector(aruco_dict, params)  # 用指定字典和角点参数创建检测器，供每帧复用。

target_ids = {23, 33}  # 只对这两个编号求位姿，box.py 默认使用 33。

# PnP 的平移单位由这里的实物边长决定，当前用米。
marker_length = 0.0545  # meters (确认这个长度与角点定义一致)

half_len = marker_length / 2.0  # 半边长用于描述以标签中心为原点的四个角。
obj_points = np.array([  # 按 IPPE_SQUARE 要求的次序构造标签平面上的四个三维点。
    [-half_len,  half_len, 0.0],  # 第一个点为局部 x 负、y 正的角。
    [ half_len,  half_len, 0.0],  # 第二个点为局部 x 正、y 正的角。
    [ half_len, -half_len, 0.0],  # 第三个点为局部 x 正、y 负的角。
    [-half_len, -half_len, 0.0]  # 第四个点为局部 x 负、y 负的角。
], dtype=np.float32)  # 所有点都在 z=0 平面，使用 OpenCV 接受的浮点类型。

# -----------------------------
# Stabilization parameters
# -----------------------------
ENABLE_FILTER = True  # 控制是否对输出的位置和姿态做平滑。
ENABLE_OUTLIER_REJECT = True  # 控制是否拒绝相对上次结果突然跳变的解。

# EMA/SLERP smoothing factor (0~1): 越小越稳但延迟越大
# 位置平滑时，本帧测量占 20%。
ALPHA_POS = 0.2   # translation EMA
# 姿态平滑时，从旧旋转向新旋转插值 20%。
ALPHA_ROT = 0.2   # rotation SLERP

# Outlier thresholds
# 位置跳变大于 0.05 米时被视为异常候选。
MAX_POS_JUMP_M = 0.05        # 5 cm
# 姿态变化大于 10 度时被视为异常候选。
MAX_ANG_JUMP_DEG = 10.0      # 10 degrees

# Auto reacquire: prevents "stuck with []" when marker truly moves
# 同一标签的跳变连续出现到此次数后，重新接收观测。
DROP_LIMIT = 5               # 连续丢 5 帧后自动重新锁定（可调：2~10）
# 按标签 ID 记录连续触发跳变检查的次数。
drop_count = {}              # mid -> 连续丢帧次数

# State caches per marker id
# 按标签 ID 缓存最近接收的位置，形状为 3×1。
last_pos = {}    # mid -> (3,1)
# 按标签 ID 缓存最近接收的 xyzw 四元数。
last_quat = {}   # mid -> (4,) xyzw


def reproj_error(obj_pts, img_pts, rvec, tvec, K, dist):  # 用像素重投影误差评价一个候选位姿。
    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)  # 先按候选位姿把三维角点投影回图像。
    proj = proj.reshape(-1, 2)  # 整理成每行一个二维像素点，便于和检测点一一相减。
    # 对四个角点的像素距离取平均，数值越小越吻合。
    return float(np.mean(np.linalg.norm(proj - img_pts, axis=1)))


def solve_pnp_best_ippe(obj_pts, img_pts, K, dist):  # 求平面方形标签的候选位姿并择优。
    """
    Use solvePnPGeneric with IPPE_SQUARE and pick best solution by:
      1) prefer z>0
      2) minimal reprojection error
    Returns (rvec, tvec) or (None, None)
    """
    ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(  # 让 OpenCV 返回多个可能的旋转和平移。
        obj_pts, img_pts, K, dist,  # 输入标签尺寸定义的三维点及图像检测到的二维点。
        flags=cv2.SOLVEPNP_IPPE_SQUARE  # 使用专为正方形平面目标设计的求解方式。
    )  # 接收成功标记及候选列表，误差由下面重新计算。
    if (not ok) or (rvecs is None) or (len(rvecs) == 0):  # 检查 OpenCV 是否返回了至少一个候选。
        return None, None  # 无法求解时用两个空值告知调用者。

    best_idx = None  # 暂时没有选出的候选下标。
    best_err = 1e18  # 将最低误差初始化为很大的值。

    # First pass: only z>0
    for i in range(len(rvecs)):  # 逐个查看 OpenCV 返回的位姿。
        rvec = rvecs[i]  # 取该候选的旋转向量。
        tvec = tvecs[i]  # 取同一候选的平移向量。
        if tvec[2, 0] <= 0:  # 平移的 z 是标签中心在相机光轴方向上的位置。
            continue  # 第一轮只在相机前方的候选中选择。
        err = reproj_error(obj_pts, img_pts, rvec, tvec, K, dist)  # 计算当前候选的平均重投影误差。
        if err < best_err:  # 当前候选只有更接近观测角点时才替换最优值。
            best_err = err  # 存下目前最小的误差。
            best_idx = i  # 记住对应的候选下标。

    # Fallback: if none z>0, pick minimal error anyway
    if best_idx is None:  # 第一轮找不到正深度候选时，进入后备选择。
        best_idx = 0  # 先把第一个返回值当作当前最优候选。
        # 用第一个候选的实际误差作为比较基准。
        best_err = reproj_error(obj_pts, img_pts, rvecs[0], tvecs[0], K, dist)
        for i in range(1, len(rvecs)):  # 从第二个候选开始逐项比较。
            # 独立计算这些候选的重投影误差。
            err = reproj_error(obj_pts, img_pts, rvecs[i], tvecs[i], K, dist)
            if err < best_err:  # 比当前最优值更小时，更新选择。
                best_err = err  # 保存更小的误差。
                best_idx = i  # 保存对应的下标。

    return rvecs[best_idx], tvecs[best_idx]  # 返回同一个最优下标对应的旋转和平移。


def quat_continuity(mid, q_xyzw):  # 让同一标签前后两帧的四元数符号连续。
    """
    Make quaternion continuous: if dot(prev, curr)<0 => negate curr.
    """
    if mid in last_quat:  # 只有已有该标签的历史姿态时才做比较。
        if float(np.dot(last_quat[mid], q_xyzw)) < 0.0:  # 点积为负说明两个四元数位于单位球面的不同半球。
            q_xyzw = -q_xyzw  # q 和 -q 表示同一旋转，翻转符号可避免插值走长路。
    return q_xyzw  # 返回符号对齐后的 xyzw 四元数。


def quat_angle_deg(q1, q2):  # 用角度衡量两个四元数表示的实际旋转差。
    """
    Quaternion angle difference in degrees.
    Both are xyzw.
    """
    d = float(np.dot(q1, q2))  # 内积反映两个单位四元数在四维空间中的夹角。
    d = max(-1.0, min(1.0, abs(d)))  # 取绝对值消除等价符号的影响，并把浮点结果限制在反余弦定义域。
    # 将四元数夹角乘二得到实际相对旋转角。
    ang = 2.0 * np.arccos(d)  # rad
    return float(ang * 180.0 / np.pi)  # 把弧度换算成度，再和跳变阈值比较。


def slerp_quat(q_prev, q_curr, alpha):  # 沿最短旋转路径混合上一帧和当前帧姿态。
    """
    SLERP between two quaternions (xyzw). alpha in [0,1].
    """
    if float(np.dot(q_prev, q_curr)) < 0.0:  # 再确认两帧四元数的符号在同一半球。
        q_curr = -q_curr  # 用等价的反号表示，使局部插值选择短路径。

    r_prev = R.from_quat(q_prev)  # 将历史四元数转换为 SciPy 旋转对象。
    r_curr = R.from_quat(q_curr)  # 将当前四元数也转换为旋转对象。
    r_rel = r_prev.inv() * r_curr  # 求从历史姿态到当前姿态的相对旋转。
    # 只走相对转角的 alpha 比例，再叠到历史姿态上。
    r_filt = r_prev * R.from_rotvec(r_rel.as_rotvec() * alpha)
    return r_filt.as_quat()  # 转回 xyzw 顺序，供缓存和消息使用。


def run_camera(pub):  # 打开相机并循环发布识别结果，pub 由 main 传入。
    pipeline = rs.pipeline()  # 创建 RealSense 采集管线。
    config = rs.config()  # 创建用于指定图像流规格的配置对象。
    # config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    # 当前启用 1920×1080、15 FPS 的 BGR 彩色流。
    config.enable_stream(rs.stream.color, 1920, 1080, rs.format.bgr8, 15)

    profile = pipeline.start(config)  # 启动相机，获得实际启用的流配置。
    try:  # 启动成功后进入保护块，退出时会释放设备。
        # 找出彩色流配置，并转换到能获取内参的视频流类型。
        color_profile = rs.video_stream_profile(profile.get_stream(rs.stream.color))
        intr = color_profile.get_intrinsics()  # 从设备读取这条彩色流对应的实际内参。

        K = np.array([[intr.fx, 0.0, intr.ppx],  # 填相机内参矩阵第一行，包含 x 焦距和主点横坐标。
                      [0.0, intr.fy, intr.ppy],  # 填第二行，包含 y 焦距和主点纵坐标。
                      [0.0, 0.0, 1.0]], dtype=np.float64)  # 填齐次矩阵第三行并用双精度存储。

        dist = np.asarray(intr.coeffs, dtype=np.float64)  # 把颜色流的畸变系数转换成 NumPy 数组。
        # 检查内参矩阵元素有限，且两个方向的焦距均为正。
        if (not np.isfinite(K).all() or intr.fx <= 0 or intr.fy <= 0
                # 同时要求畸变包含五个有限数，便于传给当前 PnP 流程。
                or dist.shape != (5,) or not np.isfinite(dist).all()):
            # 内参不合法时停止解算，避免输出错误的标签位置。
            raise RuntimeError("当前彩色流返回了无效的相机内参。")
        if intr.model == rs.distortion.none:  # RealSense 标明无畸变时，走零系数分支。
            dist = np.zeros(5)  # 用五个零按 OpenCV 接口表示无畸变。
        # 除了标准 Brown-Conrady 模型，只接受下面的无实际畸变特例。
        elif intr.model != rs.distortion.brown_conrady and not (
            # 特例仅限这两种 RealSense 畸变模型。
            intr.model in (rs.distortion.inverse_brown_conrady, rs.distortion.modified_brown_conrady)
            and not np.any(dist)  # 这两种模型的系数还必须全为零。
        ):  # 其余模型进入报错分支。
            # 避免把不兼容的畸变系数直接传给 OpenCV。
            raise RuntimeError(f"当前彩色流的畸变模型 {intr.model} 无法用于 OpenCV 位姿解算。")

        print("Using intrinsics:", intr.width, intr.height)  # 打印设备实际返回的分辨率。
        print("K=\n", K)  # 打印用于位姿解算的内参矩阵。
        print("dist=", dist)  # 打印最终传给 OpenCV 的畸变系数。

        counter = 0  # 初始化循环次数，用于限制日志打印频率。

        while rclpy.ok():  # ROS 上下文开启时持续采集和处理图像。
            counter += 1  # 每次进入图像循环先增加计数。

            frames = pipeline.wait_for_frames()  # 等待 RealSense 返回一组新的帧。
            color = frames.get_color_frame()  # 从帧组中取出本程序所需的彩色帧。
            if not color:  # 检查这组帧里是否有可用的彩色图像。
                continue  # 没有彩色帧就回到循环等待下一组。

            # 把 SDK 的 BGR 图像视为 NumPy 数组，供 OpenCV 使用。
            frame = np.asanyarray(color.get_data())  # BGR
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)  # 标签检测使用灰度图像。

            # 检测标签，得到角点组、编号及被拒绝的候选。
            corners, ids, rejected = detector.detectMarkers(gray)

            msg = Float64MultiArray()  # 每帧重新构造一条 ROS 消息。
            # 清空当前帧的结果，每个有效标签会追加八个数。
            data = []  # [x y z qx qy qz qw id] * N

            if ids is not None and len(ids) > 0:  # 至少检测到一个编号时才遍历标签。
                ids = ids.flatten().astype(int)  # 把编号整理为一维整数数组，位置与角点组对应。
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)  # 先画出检测到的标签边框和编号。

                for i, mid in enumerate(ids):  # 按检测顺序遍历标签编号和它的角点下标。
                    if mid not in target_ids:  # 只对目标编号做后续位姿解算。
                        continue  # 跳过当前标签，继续检查同帧里的其他标签。

                    # 将这个标签的四个像素角点整理为 N×2 浮点数组。
                    img_points = corners[i].reshape(-1, 2).astype(np.float32)

                    # ---- best PnP solution ----
                    # 用三维角点、像素角点和相机内参解算标签位姿。
                    rvec_cm, t_cm = solve_pnp_best_ippe(obj_points, img_points, K, dist)
                    if rvec_cm is None:  # 旋转向量为空表示这组角点没有可用的求解结果。
                        continue  # 跳过无解标签，后续不会把它放进消息。

                    # 在预览中画出 PnP 得到的坐标轴，轴长为标签边长的一半。
                    cv2.drawFrameAxes(frame, K, dist, rvec_cm, t_cm, marker_length * 0.5)

                    position = t_cm  # 平移向量就是标签中心在相机坐标系中的位置。
                    # 把 OpenCV 的旋转向量转成 ROS 使用的 xyzw 四元数。
                    q = R.from_rotvec(rvec_cm.ravel()).as_quat()

                    # ---- quaternion continuity ----
                    q = quat_continuity(mid, q)  # 先对齐四元数符号，方便与上一帧比较和插值。

                    # ---- outlier rejection + auto reacquire ----
                    # 开启异常检查且有历史位置和姿态时，才比较跳变。
                    if ENABLE_OUTLIER_REJECT and (mid in last_pos) and (mid in last_quat):
                        # 计算当前位置与缓存位置间的欧氏距离，单位为米。
                        pos_jump = float(np.linalg.norm(position - last_pos[mid]))
                        # 计算当前姿态与缓存姿态间的旋转角差，单位为度。
                        ang_jump = quat_angle_deg(last_quat[mid], q)

                        # 位置或姿态任一项超过阈值，都进入异常分支。
                        if (pos_jump > MAX_POS_JUMP_M) or (ang_jump > MAX_ANG_JUMP_DEG):
                            drop_count[mid] = drop_count.get(mid, 0) + 1  # 只累加当前标签的连续跳变次数。

                            # 丢几帧以抵抗偶发跳解
                            # 尚未达到重新接收的阈值时，认为可能是偶发跳解。
                            if drop_count[mid] < DROP_LIMIT:
                                continue  # 丢弃这次观测，保留该标签已有的缓存。

                            # 超过阈值：认为目标在移动/基准改变，接受当前帧作为新基准
                            drop_count[mid] = 0  # 达到阈值后允许当前观测继续进入下方滤波流程。

                    # ---- filtering (optional) ----
                    if ENABLE_FILTER:  # 根据设置决定是否进行平滑。
                        if mid in last_pos:  # 已有历史位置时才需要混合新旧观测。
                            # 用指数移动平均让位置逐步接近本帧观测。
                            position = ALPHA_POS * position + (1.0 - ALPHA_POS) * last_pos[mid]
                        if mid in last_quat:  # 已有历史四元数时才做旋转插值。
                            # 沿最短旋转路径从旧姿态向新姿态移动一部分。
                            q = slerp_quat(last_quat[mid], q, ALPHA_ROT)

                    # update caches (and clear drop counter)
                    drop_count[mid] = 0  # 当前观测已接收，清除该标签的连续跳变计数。
                    last_pos[mid] = position  # 保存用于发布的位置，供下一次该标签出现时比较。
                    last_quat[mid] = q  # 保存用于发布的姿态，供下一帧比较符号和角度。

                    data.extend([  # 把当前标签的八个字段顺序追加到整帧数据中。
                        float(position[0, 0]),  # 写入相机坐标系中的 x 位置，单位为米。
                        float(position[1, 0]),  # 写入相机坐标系中的 y 位置，单位为米。
                        float(position[2, 0]),  # 写入相机坐标系中的 z 位置，单位为米。
                        float(q[0]),  # 写入四元数的 x 分量。
                        float(q[1]),  # 写入四元数的 y 分量。
                        float(q[2]),  # 写入四元数的 z 分量。
                        float(q[3]),  # 写入四元数的 w 分量。
                        float(mid)  # 将标签编号也转成浮点数，以适配消息类型。
                    ])  # 一组标签数据写完，下一个标签紧接其后。

            msg.data = data  # 将这一帧所有有效标签的列表装入消息。

            if counter % 20 == 0:  # 每 20 次循环输出一次数据，减少终端刷屏。
                print(msg.data)  # 打印本帧将发送的数组，列表可能为空。
                print("*" * 40)  # 打印分隔线，便于区分各次输出。

            if msg.data and rclpy.ok():  # 只有当前帧有有效结果且 ROS 仍运行时才发送。
                # Float64MultiArray 没有 Header，在第一维标签中传递位姿坐标系。
                # 第一维写相机坐标系名和标签总数，供 box.py 验证。
                msg.layout.dim = [MultiArrayDimension(label=CAMERA_FRAME, size=len(data) // 8, stride=len(data)),
                                  # 第二维声明每组位姿和编号共有八个字段。
                                  MultiArrayDimension(label="pose", size=8, stride=8)]
                pub.publish(msg)  # 将结果发布到 main 中创建的 /aruco_poses。

            cv2.imshow("RealSense D435 ArUco", frame)  # 显示标注后的彩色预览图像。
            if (cv2.waitKey(1) & 0xFF) == ord('q'):  # 给窗口处理事件，并检测是否按了 q。
                break  # 按 q 后退出采集循环。

    finally:  # 采集循环结束或异常时都会执行资源清理。
        try:  # 先尝试停止设备采集。
            pipeline.stop()  # 停止 RealSense 管线，释放相机占用。
        finally:  # 停止采集后继续清理窗口，即使停止操作报错也会执行。
            cv2.destroyAllWindows()  # 关闭 OpenCV 创建的所有预览窗口。


def main(args=None):  # 相机识别节点的命令行入口。
    # 添加帮助文字，说明发布数据所在的坐标系。
    parser = argparse.ArgumentParser(description="在 RealSense 彩色光学坐标系中发布 ArUco 标签位姿")
    _, ros_args = parser.parse_known_args(args)  # 取出本解析器未消耗的参数，留给 ROS 处理。
    if ros_args and ros_args[0] != "--ros-args":  # 如果存在剩余参数，要求它们从 ROS 参数分隔符开始。
        parser.error(f"未知参数 {' '.join(ros_args)}")  # 拒绝误拼写的普通脚本参数。

    rclpy.init(args=ros_args)  # 把保留下来的 ROS 参数交给 rclpy。
    node = None  # 先记录节点尚未创建，供退出时判断。
    try:  # 进入节点运行和资源清理对应的保护块。
        node = rclpy.create_node("realsense_aruco_pose_pub")  # 注册用于发布 ArUco 位姿的 ROS 节点。
        node.get_logger().info(  # 打印消息协议，让订阅者能正确拆分数组。
            f"输出位姿坐标系 {CAMERA_FRAME}。"  # 说明所有位姿都是在彩色相机光学系下表达。
            "每个标签的数据顺序为 [x, y, z, qx, qy, qz, qw, id]，"  # 说明每八个值的字段顺序与四元数顺序。
            "位置单位为米，多个标签按此顺序逐组拼接。"  # 说明平移单位及多标签在数组中的拼接方式。
        )  # 输出完整的启动提示。
        # 建立 Float64MultiArray 发布者，队列深度为 10。
        pub = node.create_publisher(Float64MultiArray, "/aruco_poses", 10)
        run_camera(pub)  # 启动相机循环，传入上面建立的发布者。
        return 0  # 正常退出时向 Shell 返回成功状态。
    except KeyboardInterrupt:  # 捕获终端 Ctrl+C。
        return 130  # 使用常见的 Ctrl+C 退出码。
    except RuntimeError as error:  # 捕获相机或位姿解算流程报出的运行错误。
        print(f"ArUco 识别停止：{error}", flush=True)  # 打印停止原因并及时刷新终端。
        return 1  # 用非零退出码报告运行失败。
    finally:  # 无论怎样离开保护块都清理 ROS 资源。
        if node is not None:  # 先确认节点已成功创建。
            node.destroy_node()  # 销毁节点及其发布者。
        rclpy.try_shutdown()  # 尝试关闭 ROS 上下文，兼容它已被关闭的情形。


if __name__ == "__main__":  # 仅在直接运行脚本时执行入口。
    raise SystemExit(main())  # 用 main 返回的状态码结束进程。
