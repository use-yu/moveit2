#!/usr/bin/env python3
"""终端控制全向底盘。先用 python3 mobile_keyboard.py --dry-run 查看速度。
实机先 source /opt/ros/humble/setup.bash，再运行 python3 mobile_keyboard.py。
请勿与 box.py 同时控制底盘，确认驱动已配置通信超时停车。
"""
import argparse
import math
import os
import signal
import sys
import termios
import time
from contextlib import contextmanager

TOPIC = "/mobile_set_speed"
PERIOD = 0.1  # 10 Hz
FIRST_KEY_TIMEOUT = 0.75  # 首次按下后等待键盘开始自动重复
KEY_TIMEOUT = 0.22  # 已连续收到同方向按键后的超时
SPEED = 0.05  # m/s
YAW_RATE = 0.20  # rad/s 
MAX_ACCEL = (1.0, 1.0, 0.80)  # x、y、旋转，单位 m/s² 或 rad/s²
MAX_JERK = (1.0, 1.0, 4.0)  # m/s³ 或 rad/s³
ZERO = (0.0, 0.0, 0.0)
DIRECTIONS = {
    "w": (SPEED, 0.0, 0.0), "s": (-SPEED, 0.0, 0.0),
    "a": (0.0, SPEED, 0.0), "d": (0.0, -SPEED, 0.0),
    "q": (0.0, 0.0, YAW_RATE), "e": (0.0, 0.0, -YAW_RATE),
}


class Axis:
    """参考 Ruckig 速度模式，单轴按恒加加速度分段积分，目标加速度为零。
    https://github.com/pantor/ruckig/blob/main/examples/05_velocity.cpp
    """
    def __init__(self, max_accel, max_jerk):
        self.max_accel = max_accel
        self.max_jerk = max_jerk
        self.reset()

    def reset(self):
        self.velocity = self.accel = 0.0

    def step(self, target):
        # 若立即把当前加速度平滑降到零，速度还会变化 a*|a|/(2J)。
        # 据此选取首段方向，切换目标时保留当前速度和加速度。
        j = self.max_jerk
        dv = target - self.velocity
        a = self.accel
        direction = math.copysign(1.0, dv - a * abs(a) / (2 * j))
        peak = min(self.max_accel, math.sqrt(max(0.0, j * direction * dv + a*a / 2)))
        hold = max(0.0, (direction * dv - (peak*peak - a*a / 2) / j) / self.max_accel)
        phases = (
            ((peak - direction * a) / j, direction * j),
            (hold, 0.0),
            (peak / j, -direction * j),
        )
        remaining = PERIOD
        for duration, jerk in phases:
            dt = min(remaining, max(0.0, duration))
            self.velocity += (self.accel + 0.5 * jerk * dt) * dt
            self.accel += jerk * dt
            remaining -= dt
            if remaining <= 0.0:
                return self.velocity
        self.velocity, self.accel = target, 0.0
        return target


@contextmanager
def keyboard():
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    mode = termios.tcgetattr(fd)
    mode[3] &= ~(termios.ICANON | termios.ECHO)
    mode[0] &= ~termios.IXON
    mode[6][termios.VMIN] = mode[6][termios.VTIME] = 0
    try:
        termios.tcsetattr(fd, termios.TCSAFLUSH, mode)
        yield fd
    finally:
        termios.tcsetattr(fd, termios.TCSAFLUSH, saved)


def control(publish):
    axes = [Axis(a, j) for a, j in zip(MAX_ACCEL, MAX_JERK)]
    target = ZERO
    expires = 0.0
    exiting = False
    with keyboard() as fd:
        print("W/S 前后  A/D 左右  Q/E 左右旋转  X 平滑停车  空格立即置零")
        print("Esc 平滑退出  Ctrl+C 置零退出。长按移动，停止重复按键后自动减速。")
        print(f"终端无法检测松键，单击后约 {FIRST_KEY_TIMEOUT:g} 秒开始减速，长按松开后约 {KEY_TIMEOUT:g} 秒。")
        while True:
            now = time.monotonic()
            if now >= expires:
                target = ZERO
            keys = os.read(fd, 4096).lower()
            if b' ' in keys:
                for axis in axes:
                    axis.reset()
                target = ZERO
                termios.tcflush(fd, termios.TCIFLUSH)
            elif b'\x1b' in keys:
                exiting = True
                target = ZERO
            elif keys and not exiting:
                new_target = DIRECTIONS.get(chr(keys[-1]), ZERO)
                repeating = new_target == target or keys.endswith(keys[-1:] * 2)
                expires = now + (KEY_TIMEOUT if repeating else FIRST_KEY_TIMEOUT)
                target = new_target

            v = tuple(axis.step(goal) for axis, goal in zip(axes, target))
            publish(v)
            print(f"\rvx={v[0]:+.4f} m/s  vy={v[1]:+.4f} m/s  wz={v[2]:+.4f} rad/s   ",
                  end="", flush=True)
            if exiting and v == ZERO and all(axis.accel == 0 for axis in axes):
                break
            time.sleep(max(0.0, now + PERIOD - time.monotonic()))


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true", help="只显示速度，不加载 ROS")
    args = parser.parse_args()
    if not sys.stdin.isatty():
        parser.error("请在交互式终端运行")
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGTSTP):
        signal.signal(sig, interrupt)
    if args.dry_run:
        print("试跑模式，不发布 ROS 指令")
        control(lambda v: None)
        return

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("mobile_keyboard")
    try:
        publisher = node.create_publisher(Twist, TOPIC, 1)

        def publish(v):
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = v
            publisher.publish(msg)

        print(f"正在控制 {TOPIC}")
        try:
            control(publish)
        finally:
            for _ in range(3):
                publish(ZERO)
                time.sleep(PERIOD)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    finally:
        print()
