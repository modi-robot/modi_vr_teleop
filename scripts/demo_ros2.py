#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Show ROS 2 VR targets without a controller, IK, or hardware access."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
import yaml

from vr_teleop_msgs.msg import State, Target


def main():
    if len(sys.argv) != 1 or any(k.startswith("VR_TELEOP_") for k in os.environ):
        sys.exit("演示仅支持默认参数。请在没有 VR_TELEOP_* 变量的新终端启动。")
    share = Path(get_package_share_directory("modi_vr_teleop"))
    script = Path(get_package_prefix("modi_vr_teleop")) / "lib/modi_vr_teleop/run_modi_vr_teleop.sh"
    profile = share / "config/demo.yaml"
    config = yaml.safe_load(profile.read_text(encoding="utf-8"))
    demo = config["fake"]
    if ("real" in config or demo["state"] != "/modi_vr_demo/state" or
            demo["target"] != "/modi_vr_demo/target"):
        sys.exit("演示只能使用独立的模拟话题。")
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")
    rclpy.init(args=[])
    node = rclpy.create_node("modi_vr_demo")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(State, demo["state"], qos)
    state = State()
    state.header.frame_id = config["frame"]
    state.joint_names = [j for arm in config["arms"] for j in arm["joints"]]
    state.position = [0.] * len(state.joint_names)
    state.velocity = [0.] * len(state.joint_names)
    for pose in state.tcp:
        pose.orientation.w = 1.
    valid_until = 0
    next_print = 0.

    def receive(msg):
        nonlocal valid_until, next_print
        if (msg.real_control or msg.pose_format != Target.POSE_V1 or
                msg.header.frame_id != config["frame"] or any(msg.home)):
            return
        valid_until = msg.expires.sec * 1_000_000_000 + msg.expires.nanosec
        state.tracking = list(msg.active)
        now = time.monotonic()
        if now < next_print or not any(msg.active):
            return
        next_print = now + .25
        for side, active, pose in zip(("左", "右"), msg.active, msg.tcp):
            if active:
                p, q = pose.position, pose.orientation
                angle = 2 * math.atan2(math.hypot(q.x, q.y, q.z), abs(q.w))
                print(f"{side}手相对目标  XYZ (mm)  {1000*p.x:7.1f} {1000*p.y:7.1f} "
                      f"{1000*p.z:7.1f}   转角 {math.degrees(angle):5.1f}°", flush=True)

    def publish():
        now = node.get_clock().now()
        if now.nanoseconds >= valid_until:
            state.tracking = [False, False]
        state.header.stamp = now.to_msg()
        publisher.publish(state)

    node.create_subscription(Target, demo["target"], receive, 1)
    node.create_timer(1. / config["frequency_hz"], publish)
    print("ROS 2 输入演示 · 仅显示相对位姿，反馈为模拟值，无关节运动、回位或夹爪。", flush=True)
    process = None
    try:
        process = subprocess.Popen(
            [str(script), "--ros2-control", "--lan"],
            env={**os.environ, "VR_TELEOP_PROFILE": str(profile)})
        while rclpy.ok() and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=.05)
        return process.returncode if rclpy.ok() else 0
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 0
    finally:
        if process and process.poll() is None:
            process.send_signal(signal.SIGINT)
            process.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
