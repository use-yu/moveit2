#!/usr/bin/env python3
"""终端控制全向底盘。先用 python3 mobile_keyboard.py --dry-run 查看速度。
持续组合键建议使用 python3 mobile_keyboard.py --window --dry-run。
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
SPEED = 0.25  # m/s
YAW_RATE = 0.20  # rad/s 
MAX_ACCEL = (0.50, 0.50, 0.80)  # x、y、旋转，单位 m/s² 或 rad/s²
MAX_JERK = (1.0, 1.0, 4.0)  # m/s³ 或 rad/s³
ZERO = (0.0, 0.0, 0.0)
MOVE_KEYS = "wsadqe"
HELP = "W/S 前后  A/D 左右  Q/E 旋转  X 平滑停车  空格立即置零  Esc 退出"


def target_velocity(pressed):
    x = ("w" in pressed) - ("s" in pressed)
    y = ("a" in pressed) - ("d" in pressed)
    yaw = ("q" in pressed) - ("e" in pressed)
    # 斜向移动保持与直行相同的目标合速度。
    scale = SPEED / max(1.0, math.hypot(x, y))
    return x * scale, y * scale, yaw * YAW_RATE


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


class Motion:
    def __init__(self, publish):
        self.axes = [Axis(a, j) for a, j in zip(MAX_ACCEL, MAX_JERK)]
        self.publish = publish

    def stop(self):
        for axis in self.axes:
            axis.reset()
        self.publish(ZERO)

    def step(self, pressed):
        target = target_velocity(pressed)
        v = tuple(axis.step(goal) for axis, goal in zip(self.axes, target))
        self.publish(v)
        return v

    def stopped(self):
        return all(axis.velocity == axis.accel == 0 for axis in self.axes)


def status(v):
    return f"vx={v[0]:+.4f} m/s  vy={v[1]:+.4f} m/s  wz={v[2]:+.4f} rad/s"


def control(publish):
    motion = Motion(publish)
    expires = {}
    exiting = False
    with keyboard() as fd:
        print(HELP)
        print(f"终端按键独立超时，首次 {FIRST_KEY_TIMEOUT:g} 秒，重复 {KEY_TIMEOUT:g} 秒。"
              "持续组合键建议使用 --window。")
        while True:
            now = time.monotonic()
            expires = {k: end for k, end in expires.items() if now < end}
            keys = os.read(fd, 4096).decode("ascii", errors="ignore").lower()
            if " " in keys:
                expires.clear()
                motion.stop()
                termios.tcflush(fd, termios.TCIFLUSH)
                v = ZERO
            else:
                if "\x1b" in keys:
                    exiting = True
                if exiting or "x" in keys:
                    expires.clear()
                else:
                    for k in keys:
                        if k in MOVE_KEYS:
                            expires[k] = now + (KEY_TIMEOUT if k in expires else FIRST_KEY_TIMEOUT)
                v = motion.step(expires)
            print(f"\r{status(v)}   ", end="", flush=True)
            if exiting and motion.stopped():
                break
            time.sleep(max(0.0, now + PERIOD - time.monotonic()))


def window_control(publish):
    import tkinter as tk

    root = tk.Tk()
    root.title("底盘组合键控制")
    motion = Motion(publish)
    pressed = set()
    exiting = False
    tk.Label(root, text=HELP, padx=24, pady=12).pack()
    tk.Label(root, text="按住多个方向键可组合移动，窗口失焦立即置零").pack()
    display = tk.Label(root, padx=24, pady=16)
    display.pack()

    def stop(event=None):
        pressed.clear()
        motion.stop()

    def key_down(event):
        nonlocal exiting
        key = event.keysym.lower()
        if key == "space":
            stop()
        elif key == "escape":
            exiting = True
            pressed.clear()
        elif key == "x":
            pressed.clear()
        elif key in MOVE_KEYS and not exiting:
            pressed.add(key)

    def key_up(event):
        pressed.discard(event.keysym.lower())

    def close():
        nonlocal exiting
        exiting = True
        stop()

    root.bind("<KeyPress>", key_down)
    root.bind("<KeyRelease>", key_up)
    root.bind("<FocusOut>", stop)
    root.bind("<Control-c>", lambda event: close())
    root.protocol("WM_DELETE_WINDOW", close)
    try:
        next_tick = time.monotonic()
        while True:
            root.update()
            now = time.monotonic()
            if now >= next_tick:
                v = motion.step(pressed)
                keys = " + ".join(sorted(pressed)).upper() or "无"
                display.config(text=f"按键  {keys}\n{status(v)}")
                if exiting and motion.stopped():
                    break
                next_tick = now + PERIOD
            time.sleep(0.01)
    finally:
        root.destroy()


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true", help="只显示速度，不加载 ROS")
    parser.add_argument("--window", action="store_true", help="用图形窗口准确跟踪组合键的按下和释放")
    args = parser.parse_args()
    run = window_control if args.window else control
    if not args.window and not sys.stdin.isatty():
        parser.error("请在交互式终端运行")
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGTSTP):
        signal.signal(sig, interrupt)
    if args.dry_run:
        print("试跑模式，不发布 ROS 指令")
        run(lambda v: None)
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
            run(publish)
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
