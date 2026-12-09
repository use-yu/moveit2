#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
G01 真机话题桥接：

- 订阅实际左臂/右臂/升降/腰部/头部状态话题
  -> 合成为 /g01/joint_states（sensor_msgs/JointState）

约束：
- 五部分都收到新鲜状态后才发布 /g01/joint_states，避免头部旧值参与视觉转换。
- 未覆盖的关节（base_joint1/base_joint2）发布为 0
升降/腰部50hz
臂100hz
"""

from __future__ import annotations  # 推迟解析类型标注，让标注中的名称可以稍后再解析。

from dataclasses import dataclass  # 用数据类集中保存话题名。
import math  # 用 isfinite 判断头部角度是否为有限数。
from typing import Dict, List, Optional  # 引入字典、列表和可选值的类型标注。

import rclpy  # ROS 2 的 Python 客户端库。
from pkg_msg_define.msg import MotorRuntimeInfo  # 升降、腰部、头部电机共用的反馈消息。
from rclpy.executors import ExternalShutdownException  # 捕获 ROS 上下文由外部关闭时的异常。
from rclpy.node import Node  # 继承 Node 后才能建立发布、订阅和定时器。
from sensor_msgs.msg import JointState  # 向 MoveIt 和其他节点发布的标准关节消息。
from std_msgs.msg import Float32MultiArray  # 左右臂使用定长浮点数组传关节位置。


JOINT_ORDER: List[str] = [  # 声明输出的关节顺序，位置数组会采用同样的顺序。
    "base_joint1",  # 底盘第一个关节，当前节点会保留其零值。
    "base_joint2",  # 底盘第二个关节，当前节点会保留其零值。
    "body_joint1",  # 升降关节，输出单位为米。
    "body_joint2",  # 腰部关节，输出单位为弧度。
    "l_arm_joint1",  # 左臂第 1 轴，源数组索引 0。
    "l_arm_joint2",  # 左臂第 2 轴，源数组索引 1。
    "l_arm_joint3",  # 左臂第 3 轴，源数组索引 2。
    "l_arm_joint4",  # 左臂第 4 轴，源数组索引 3。
    "l_arm_joint5",  # 左臂第 5 轴，源数组索引 4。
    "l_arm_joint6",  # 左臂第 6 轴，源数组索引 5。
    "r_arm_joint1",  # 右臂第 1 轴，源数组索引 0。
    "r_arm_joint2",  # 右臂第 2 轴，源数组索引 1。
    "r_arm_joint3",  # 右臂第 3 轴，源数组索引 2。
    "r_arm_joint4",  # 右臂第 4 轴，源数组索引 3。
    "r_arm_joint5",  # 右臂第 5 轴，源数组索引 4。
    "r_arm_joint6",  # 右臂第 6 轴，源数组索引 5。
    "head_joint",  # 相机安装在转动的头部，这个角度会参与视觉坐标换算。
]  # 至此得到包含 17 个名称的输出顺序。

LEFT_JOINTS = JOINT_ORDER[4:10]  # 取索引 4 到 9 的六个名称，与左臂反馈逐项对应。
RIGHT_JOINTS = JOINT_ORDER[10:16]  # 取索引 10 到 15 的六个名称，与右臂反馈逐项对应。
HEAD_JOINT = "head_joint"  # 头部回调向这个名称写入角度。
LIFT_JOINT = "body_joint1"  # 升降回调向这个名称写入位移。
WAIST_JOINT = "body_joint2"  # 腰部回调向这个名称写入角度。
LIFT_MM_TO_M = 0.001  # 每毫米等于千分之一米。


@dataclass(frozen=True)  # 话题配置构造完成后便固定各字段。
class HwTopics:  # 将一路输出和五路输入的话题名放在一起。
    # Aggregated topics used by ros2_control / MoveIt
    state_topic: str  # 汇总后的关节状态出口。

    # Arm state topics use Float32MultiArray with fixed joint ordering.
    # Lift/waist/head state topics use MotorRuntimeInfo.
    left_state_topic: str  # 左臂原始位置数组入口。
    right_state_topic: str  # 右臂原始位置数组入口。
    lift_state_topic: str  # 升降电机反馈入口。
    waist_state_topic: str  # 腰部电机反馈入口。
    head_state_topic: str  # 头部电机反馈入口。


def _load_topics() -> HwTopics:  # 返回这个桥接节点实际使用的话题名。
    return HwTopics(  # 通过命名参数把每条话题和它的用途对应起来。
        state_topic="/g01/joint_states",  # 汇总消息发到这里，box.py 和 MoveIt 从这里读取。
        left_state_topic="/g01/left_arm/state",  # 左臂的六个关节位置来自 servoj_30ms.py。
        right_state_topic="/g01/right_arm/state",  # 右臂的六个关节位置来自 servoj_30ms.py。
        lift_state_topic="/driver_report/lift_motor_info",  # 升降反馈由外围驱动发布。
        waist_state_topic="/driver_report/waist_motor_info",  # 腰部反馈由外围驱动发布。
        # 这里的 camera_motor 指相机头部电机，消息内容是转角。
        head_state_topic="/driver_report/camera_motor_info",
    )  # 返回填写完毕的话题配置。
    

class G01Comm(Node):  # 关节反馈桥接节点，包含订阅回调、缓存和定时发布。
    def __init__(self) -> None:  # 在节点启动时建立话题连接并初始化缓存。
        super().__init__("g01_comm")  # 将节点注册为 g01_comm。
        self._topics = _load_topics()  # 取出固定的话题映射，供下面创建发布和订阅。

        # 先把每个关节填为零，后续由对应的回调覆盖。
        self._pos: Dict[str, float] = {name: 0.0 for name in JOINT_ORDER}
        self._left_rx = False  # 记录是否已经收到过左臂反馈。
        self._right_rx = False  # 记录是否已经收到过右臂反馈。
        self._lift_rx = False  # 记录是否已经收到过升降反馈。
        self._waist_rx = False  # 记录是否已经收到过腰部反馈。
        self._head_rx = False  # 记录是否已经收到过头部反馈。
        self._left_last_ns = 0  # 保存最近一份左臂反馈的接收时间。
        self._right_last_ns = 0  # 保存最近一份右臂反馈的接收时间。
        self._lift_last_ns = 0  # 保存最近一份升降反馈的接收时间。
        self._waist_last_ns = 0  # 保存最近一份腰部反馈的接收时间。
        self._head_last_ns = 0  # 保存最近一份头部反馈的接收时间。

        # 建立汇总状态发布者，队列深度为 10。
        self._state_pub = self.create_publisher(JointState, self._topics.state_topic, 10)

        self.create_subscription(  # 建立左臂反馈订阅。
            # 左臂位置数组到达时由左臂回调处理，队列深度为 10。
            Float32MultiArray, self._topics.left_state_topic, self._on_left_state_array, 10
        )  # 完成左臂订阅注册。
        self.create_subscription(  # 建立右臂反馈订阅。
            # 右臂位置数组到达时由右臂回调处理，队列深度为 10。
            Float32MultiArray, self._topics.right_state_topic, self._on_right_state_array, 10
        )  # 完成右臂订阅注册。

        self.create_subscription(  # 建立升降电机订阅。
            # 用升降回调换算并保存电机位置。
            MotorRuntimeInfo, self._topics.lift_state_topic, self._on_lift_state, 10
        )  # 完成升降订阅注册。
        self.create_subscription(  # 建立腰部电机订阅。
            # 用腰部回调保存收到的角度。
            MotorRuntimeInfo, self._topics.waist_state_topic, self._on_waist_state, 10
        )  # 完成腰部订阅注册。
        self.create_subscription(  # 建立头部电机订阅。
            # 用头部回调检查并保存相机头部角度。
            MotorRuntimeInfo, self._topics.head_state_topic, self._on_head_state, 10
        )  # 完成头部订阅注册。

        # 周期发布 joint_states；只有五部分都收到过才开始发布
        # 读取发布频率参数，默认 50 Hz。
        self._publish_hz = float(self.declare_parameter("publish_hz", 50.0).value)
        # 任意一部分超时（秒）就暂停发布 /g01/joint_states；收到恢复后继续
        # 读取允许的最大反馈年龄，默认 0.5 秒。
        self._part_timeout_sec = float(self.declare_parameter("part_timeout_sec", 0.5).value)
        # 用频率的倒数得到发布周期，计算周期时频率至少为 1 Hz。
        self.create_timer(1.0 / max(self._publish_hz, 1.0), self._publish_joint_states)

        self.get_logger().info(  # 启动时打印桥接方向，便于确认当前接口。
            # 说明左右臂和三个外围电机各用哪种消息。
            f"Bridge: arm states(Float32MultiArray) + lift/waist/head states(MotorRuntimeInfo)"
            f"->{self._topics.state_topic}"  # 附上汇总关节状态的输出话题。
        )  # 发送完整的启动日志。

    def _touch_group(self, group: str) -> None:  # 更新一组反馈的接收标记和时间。
        now_ns = self.get_clock().now().nanoseconds  # 使用节点时钟读取当前时刻，时间单位为纳秒。
        if group == "left":  # 这次更新来自左臂。
            self._left_rx = True  # 标记左臂已经有过一份可用反馈。
            self._left_last_ns = now_ns  # 记下左臂本次反馈的接收时间。
        elif group == "right":  # 这次更新来自右臂。
            self._right_rx = True  # 标记右臂已有反馈。
            self._right_last_ns = now_ns  # 更新右臂反馈的接收时间。
        elif group == "lift":  # 这次更新来自升降。
            self._lift_rx = True  # 标记升降已有反馈。
            self._lift_last_ns = now_ns  # 更新升降反馈的接收时间。
        elif group == "waist":  # 这次更新来自腰部。
            self._waist_rx = True  # 标记腰部已有反馈。
            self._waist_last_ns = now_ns  # 更新腰部反馈的接收时间。
        elif group == "head":  # 这次更新来自头部。
            self._head_rx = True  # 标记头部已有反馈。
            self._head_last_ns = now_ns  # 更新头部反馈的接收时间。

    def _on_left_state_array(self, msg: Float32MultiArray) -> None:  # 左臂位置数组到达时调用。
        data = list(msg.data)  # 将 ROS 数组取为 Python 列表。
        if len(data) < 6:  # 至少需要六个值才能填满左臂六轴。
            return  # 数组过短就跳过，本次也不会刷新时间。
        for i, joint in enumerate(LEFT_JOINTS):  # 按左臂约定顺序同时获得数组下标和关节名称。
            self._pos[joint] = float(data[i])  # 将当前位置按关节名存入缓存。
        self._touch_group("left")  # 六个位置写完后，再刷新左臂时间。

    def _on_right_state_array(self, msg: Float32MultiArray) -> None:  # 右臂位置数组到达时调用。
        data = list(msg.data)  # 取出右臂反馈中的关节位置数组。
        if len(data) < 6:  # 至少需要六个值才能填满右臂六轴。
            return  # 数组过短就等待下一次右臂反馈。
        for i, joint in enumerate(RIGHT_JOINTS):  # 按右臂约定顺序遍历六轴。
            self._pos[joint] = float(data[i])  # 将数组位置映射到对应的右臂关节名。
        self._touch_group("right")  # 六个位置写完后，再刷新右臂时间。

    def _on_lift_state(self, msg: MotorRuntimeInfo) -> None:  # 收到升降电机反馈时调用。
        # 升降电机反馈单位为 mm；JointState/URDF 的移动关节单位为 m。
        self._pos[LIFT_JOINT] = float(msg.position) * LIFT_MM_TO_M  # 将电机的毫米位置转换为 URDF 使用的米。
        self._touch_group("lift")  # 刷新升降反馈时间。

    def _on_waist_state(self, msg: MotorRuntimeInfo) -> None:  # 收到腰部电机反馈时调用。
        # 腰部电机反馈和 JointState/URDF 均使用 rad，无需换算。
        self._pos[WAIST_JOINT] = float(msg.position)  # 保存电机上报的腰部弧度值。
        self._touch_group("waist")  # 刷新腰部反馈时间。

    def _on_head_state(self, msg: MotorRuntimeInfo) -> None:  # 收到位置影响相机姿态的头部电机反馈时调用。
        position = float(msg.position)  # 取出头部电机上报的角度。
        if not math.isfinite(position):  # 检查角度是否为 NaN 或无穷大。
            return  # 无效的角度既不写缓存也不延长旧反馈的有效期。
        # 将有效头部角度写入关节状态缓存。
        self._pos[HEAD_JOINT] = position  # 与腰部一样，反馈单位为 rad。
        self._touch_group("head")  # 写完新角度后再标记头部反馈已更新。

    def _publish_joint_states(self) -> None:  # 定时器调用这里，检查五路输入并发出汇总消息。
        # 五路都至少收到过一次反馈，才有完整的真机状态。
        if not (self._left_rx and self._right_rx and self._lift_rx and self._waist_rx and self._head_rx):
            return  # 仍在等待某路首次反馈时，跳过这次发布。

        # 任意一部分超时则暂停发布（避免 MoveIt / ros2_control 使用过期状态）
        if self._part_timeout_sec > 0.0:  # 仅当超时参数为正时，检查数据的新鲜程度。
            now_ns = self.get_clock().now().nanoseconds  # 读出当前节点时钟，供五路数据用同一时刻判断。
            timeout_ns = int(self._part_timeout_sec * 1e9)  # 将参数中的秒换算为纳秒，以便直接比较时间差。
            if (  # 对五路反馈分别做过期检查。
                now_ns - self._left_last_ns > timeout_ns  # 左臂最近反馈的接收时间已超限。
                or now_ns - self._right_last_ns > timeout_ns  # 或右臂最近反馈的接收时间已超限。
                or now_ns - self._lift_last_ns > timeout_ns  # 或升降最近反馈的接收时间已超限。
                or now_ns - self._waist_last_ns > timeout_ns  # 或腰部最近反馈的接收时间已超限。
                or now_ns - self._head_last_ns > timeout_ns  # 或头部最近反馈的接收时间已超限。
            ):  # 只要上述任意一项为真，就进入暂停发布分支。
                return  # 下一个周期会重新检查，反馈恢复新鲜后可继续发。

        msg = JointState()  # 创建标准的 ROS 关节状态消息。
        msg.header.stamp = self.get_clock().now().to_msg()  # 将消息时间戳设为本次汇总的时刻。
        msg.name = list(JOINT_ORDER)  # 将规定好的关节名称顺序写入消息。
        # 按相同顺序填位置，底盘仍使用初始化留下的零值。
        msg.position = [float(self._pos.get(n, 0.0)) for n in JOINT_ORDER]
        self._state_pub.publish(msg)  # 发布汇总消息，让 MoveIt 和 box.py 获取当前关节状态。


def main() -> None:  # python3 comm.py 的程序入口。
    rclpy.init()  # 初始化 ROS 2 上下文。
    node: Optional[G01Comm] = None  # 先留空节点变量，便于处理构造失败时的清理。
    try:  # 在保护块内创建和运行节点。
        node = G01Comm()  # 构造节点，准备发布者、订阅者和定时器。
        rclpy.spin(node)  # 持续处理两类回调，一类收反馈，一类按时发布。
    except (KeyboardInterrupt, ExternalShutdownException):  # 捕获 Ctrl+C 或外部 ROS 上下文关闭。
        pass  # 将正常的退出信号交给后面的资源清理。
    finally:  # 无论循环怎样退出，都执行清理。
        if node is not None:  # 只有节点创建成功，才需要销毁它。
            node.destroy_node()  # 释放节点及其话题和定时器。
        if rclpy.ok():  # 检查 ROS 上下文是否仍然有效。
            rclpy.shutdown()  # 关闭仍处于运行状态的 ROS 上下文。


if __name__ == "__main__":  # 直接运行此文件时才进入程序入口。
    main()  # 启动关节反馈桥接。
