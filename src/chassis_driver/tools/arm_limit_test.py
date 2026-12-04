#!/usr/bin/env python3
"""机械臂关节限位手动测量工具。

- 实时显示 arm_joint1..6 的角度(度)
- 空格: 切换机械臂力矩(掉扭矩后可以用手掰关节, 记录机械限位)
- r:     清零"最小/最大"记录
- q:     退出, 并打印本次记录到的每个关节的角度范围

用法(任意目录都可以):
    source ~/kaiser01/install/setup.bash
    ros2 run chassis_driver arm_limit_test --raw
"""
import argparse
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

try:
    from chassis_driver.srv import ArmJointRaw
except ImportError:      # 没 source 安装空间时退化, 不影响角度显示
    ArmJointRaw = None

DEFAULT_JOINTS = ["arm_joint1", "arm_joint2", "arm_joint3",
                  "arm_joint4", "arm_joint5", "arm_joint6"]


class ArmMonitor(Node):
    def __init__(self, joints: list, service: str, topic: str, raw_service: str = ""):
        super().__init__("arm_limit_test")
        self.joints = joints
        self.values = {}
        self.raw = {}                                      # 关节号 -> 原始位置
        self.limits = {j: [None, None] for j in joints}   # [min, max] deg
        self.torque = None                                 # None=未知
        self.last_rx = 0.0
        self.cli = self.create_client(SetBool, service)
        self.create_subscription(JointState, topic, self.on_joint_state, 10)

        self.raw_cli = None
        self.raw_fut = None
        self.last_raw_req = 0.0
        if raw_service and ArmJointRaw is not None:
            self.raw_cli = self.create_client(ArmJointRaw, raw_service)

    def poll_raw(self, interval: float = 0.3):
        """按需拉一次原始位置(0x46), 标定时要看 raw 才知道该填什么。"""
        if self.raw_cli is None:
            return
        if self.raw_fut is not None and self.raw_fut.done():
            res = self.raw_fut.result()
            if res is not None and res.success:
                self.raw = {j: res.raw[i] for i, j in enumerate(res.joints)}
            self.raw_fut = None
        if self.raw_fut is not None or time.time() - self.last_raw_req < interval:
            return
        if not self.raw_cli.service_is_ready():
            self.raw_cli.wait_for_service(timeout_sec=0.1)
            return
        self.raw_fut = self.raw_cli.call_async(ArmJointRaw.Request(joint=255))
        self.last_raw_req = time.time()

    def on_joint_state(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name not in self.joints:
                continue
            deg = pos * 180.0 / 3.141592653589793
            self.values[name] = deg
            lo, hi = self.limits[name]
            self.limits[name] = [deg if lo is None else min(lo, deg),
                                 deg if hi is None else max(hi, deg)]
        self.last_rx = time.time()


def toggle_torque(node: ArmMonitor, timeout: float = 3.0):
    if not node.cli.service_is_ready():
        if not node.cli.wait_for_service(timeout_sec=1.0):
            return None, "力矩服务不可用: %s" % node.cli.srv_name
    target = not (node.torque if node.torque is not None else True)
    req = SetBool.Request()
    req.data = target
    fut = node.cli.call_async(req)
    deadline = time.time() + timeout
    while not fut.done() and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not fut.done() or fut.result() is None:
        return None, "调用超时"
    node.torque = target if fut.result().success else None
    return fut.result().success, fut.result().message


def render(node: ArmMonitor, status: str):
    parts = []
    for i, name in enumerate(node.joints):
        v = node.values.get(name)
        raw = node.raw.get(i)
        if v is None:
            parts.append("J%d   ----" % (i + 1))
        elif raw is not None:
            parts.append("J%d %6.1f(%4d)" % (i + 1, v, raw))
        else:
            parts.append("J%d %6.1f" % (i + 1, v))
    if node.torque is None:
        torque = "力矩 ?"
    else:
        torque = "力矩 ON " if node.torque else "力矩 OFF"
    line = "  ".join(parts) + "   " + torque
    if status:
        line += "   " + status
    # \r 覆盖整行, 末尾补空格清掉上一次的残留
    sys.stdout.write("\r" + line + " " * 6)
    sys.stdout.flush()


def print_summary(node: ArmMonitor):
    print("\n\n本次记录到的角度范围(度):")
    print("  关节        最小      最大      跨度")
    for i, name in enumerate(node.joints):
        lo, hi = node.limits[name]
        if lo is None:
            print("  J%-2d %-8s    (没收到数据)" % (i + 1, name))
        else:
            print("  J%-2d %-8s %9.1f %9.1f %9.1f" % (i + 1, name, lo, hi, hi - lo))
    print("\n提示: 这些是关节角度(度), 不是舵机原始位置。要改成固件标定, 用")
    print("      ros2 service call /chassis_driver/arm/config "
          "chassis_driver/srv/ArmJointConfig ...")


def main():
    ap = argparse.ArgumentParser(description="机械臂关节限位手动测量")
    ap.add_argument("--joints", default=",".join(DEFAULT_JOINTS),
                    help="逗号分隔的关节名, 默认 arm_joint1..6")
    ap.add_argument("--topic", default="/joint_states")
    ap.add_argument("--service", default="/chassis_driver/arm/torque")
    ap.add_argument("--raw", action="store_true",
                    help="同时显示舵机原始位置 0~1000(标定时要看)")
    ap.add_argument("--raw-service", default="/chassis_driver/arm/raw")
    ap.add_argument("--rate", type=float, default=4.0,
                    help="刷新频率 Hz(默认 4, 太高数字会跳得看不清)")
    args = ap.parse_args()

    joints = [j.strip() for j in args.joints.split(",") if j.strip()]

    rclpy.init()
    node = ArmMonitor(joints, args.service, args.topic,
                      args.raw_service if args.raw else "")

    period = 1.0 / max(0.5, args.rate)
    next_render = 0.0
    force_render = True

    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    status = ""
    status_until = 0.0
    try:
        tty.setcbreak(fd)          # 单字符输入, 不回显
        print("空格=力矩开/关   r=清零范围   q=退出")
        print("(掉扭矩后用手掰关节, 掰到机械限位停住, 再按 q 看范围)")
        print("初始力矩状态未知: 第一次按空格会先把力矩关掉")
        print("刷新 %.1f Hz (--rate 可调)\n" % args.rate)
        while rclpy.ok():
            # 只拿数据, 按 --rate 限速绘制: joint_states 20 Hz、舵机回读 10 Hz,
            # 每帧都重绘的话数字一直在小幅抖动, 根本看不清。
            rclpy.spin_once(node, timeout_sec=0.02)
            if args.raw:
                node.poll_raw()

            if time.time() > status_until:
                status = ""

            if time.time() - node.last_rx > 2.0 and node.last_rx > 0:
                status = "无数据(驱动在跑吗?)"
            elif node.last_rx == 0.0:
                status = "等待 /joint_states ..."

            rlist, _, _ = select_stdin(0)
            if rlist:
                ch = sys.stdin.read(1)
                if ch in (" ", "\n"):
                    ok, msg = toggle_torque(node)
                    if ok is None:
                        status = msg
                        status_until = time.time() + 5.0
                    else:
                        status = "力矩已开" if node.torque else "力矩已关(可手掰)"
                        status_until = time.time() + 3.0
                elif ch in ("r", "R"):
                    for j in joints:
                        node.limits[j] = [None, None]
                    status = "范围已清零"
                    status_until = time.time() + 2.0
                elif ch in ("q", "Q", "\x03", "\x1b"):
                    break
                force_render = True

            now = time.time()
            if force_render or now >= next_render:
                render(node, status)
                next_render = now + period
                force_render = False
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
        print_summary(node)
        node.destroy_node()
        rclpy.shutdown()
    return 0


def select_stdin(timeout):
    return select.select([sys.stdin], [], [], timeout)


if __name__ == "__main__":
    sys.exit(main())