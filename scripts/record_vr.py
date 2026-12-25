#!/usr/bin/env python3
"""录制 MODI 遥操输入、ServoLine 目标和 SDK 实测反馈。只接收数据，不控制机器人。"""

import argparse
import csv
import errno
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import stat
import struct
import sys
import time
import zipfile
from collections import Counter
from contextlib import ExitStack, contextmanager
from datetime import datetime


# 本机 Unix 顺序分组，字段均为本机 double。raw.bin 中每条记录前有 4 字节长度。
LENGTH = struct.Struct("=I")
POSE = "x_m y_m z_m qx qy qz qw"
STEPS = "sample_ms step_mm step_deg"
HEADERS = {
    "hands": f"hand yaw_rad valid released grip trigger precision stick {POSE} {STEPS}",
    "mapped": f"arm reanchor {POSE} {STEPS}",
    "servo": f"arm seq input_age_ms {POSE} {STEPS}",
    "feedback": f"arm planner error robot_state safety_state pose_rx_ms pose_new {POSE} {STEPS} servo_age_ms error_mm error_deg",
    "joints": ("arm joint_index joint_name q_meas_rad dq_meas_rad_s position_rx_ms "
               "velocity_rx_ms position_new velocity_new position_dt_ms step_deg"),
    "events": "source arm_or_hand event value unit",
    "ros_joints": "joint q_meas_rad dq_meas_rad_s step_deg",
}
SIDE = ("left", "right")


@contextmanager
def receiver():
    folder = Path(f"/tmp/modi-vr-{os.getuid()}")
    folder.mkdir(mode=0o700, exist_ok=True)
    info = folder.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise RuntimeError(f"录制目录必须是当前用户独占的目录 {folder}")
    path = str(folder / "sdk-trace.sock")
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as sock:
        # 保留正在使用的录制器，只有上次异常退出留下的套接字可以清理。
        try:
            sock.bind(path)
        except OSError as exc:
            if exc.errno != errno.EADDRINUSE:
                raise
            if not stat.S_ISSOCK(os.lstat(path).st_mode):
                raise RuntimeError(f"已有同名文件 {path}")
            with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as probe:
                try:
                    probe.connect(path)
                except ConnectionRefusedError:
                    os.unlink(path)
                else:
                    raise RuntimeError("已有录制器运行中")
            sock.bind(path)
        try:
            sock.listen(8)
            yield sock
        finally:
            os.unlink(path)


def distance(a, b):
    """四元数双覆盖按最短旋转角计算，跨越正负 180° 时不会误报。"""
    dot = abs(sum(x * y for x, y in zip(a[3:], b[3:])))
    return 1000 * math.dist(a[:3], b[:3]), math.degrees(2 * math.acos(min(1., dot)))


def export(folder, args):
    meta = json.loads((folder / "session.json").read_text())
    layout = meta.get("layout", {})
    names = layout.get("joint_names", [])
    owners = {j: i for i, arm in enumerate(layout.get("arms", [])) for j in arm["joint_indices"]}
    counts = Counter()
    warnings = Counter()
    prev, servo, peaks, errors = {}, {}, {}, {}
    last_q_ms = last_dq_ms = last_pose_ms = 0
    last_positions = ()
    position_samples = velocity_samples = 0
    if meta.get("mode") == "sdk" and set(owners) != set(range(len(names))):
        raise ValueError("会话中的机械臂与关节顺序不一致")
    with ExitStack() as files:
        writers = {}

        def row(name, *values):
            if name not in writers:
                f = files.enter_context((folder / (name + ".csv")).open("w", newline=""))
                writers[name] = csv.writer(f)
                writers[name].writerow(["t_s", "monotonic_ns", *HEADERS[name].split()])
            writers[name].writerow([f"{sec:.9f}", ns, *values])
            counts[name] += 1

        def mark(src, arm, kind, value="", unit=""):
            row("events", src, arm, kind, value, unit)
            warnings[kind] += 1

        def step(src, arm, pose, sample_ns=None):
            stamp = ns if sample_ns is None else sample_ns
            key = src, arm
            old = prev.get(key)
            prev[key] = stamp, pose
            if not old:
                return "", "", ""
            ms = (stamp - old[0]) / 1e6
            mm, deg = distance(old[1], pose)
            if ms <= 0 or ms > args.gap_ms:
                mark(src, arm, "time_gap", ms, "ms")
            else:
                if mm > args.mm:
                    mark(src, arm, "position_step", mm, "mm")
                if deg > args.deg:
                    mark(src, arm, "rotation_step", deg, "deg")
            return ms, mm, deg

        raw = files.enter_context((folder / "raw.bin").open("rb"))
        while size := raw.read(4):
            if len(size) != 4:
                warnings["truncated"] += 1
                break
            length, = LENGTH.unpack(size)
            if length < 16 or length > 65536 or length % 8:
                raise ValueError("raw.bin 报文长度无效")
            packet = raw.read(length)
            if len(packet) != length:
                warnings["truncated"] += 1
                break
            data = struct.unpack(f"={length // 8}d", packet)
            kind, ns = int(data[0]), int(data[1])
            sec = (ns - meta["start_monotonic_ns"]) / 1e9
            if kind == 6:
                mark("user", "", "marker")
                continue
            if kind == 7:
                for i, (q, v) in enumerate(zip(data[2::2], data[3::2])):
                    key = "ros_joints", i
                    old = prev.get(key)
                    prev[key] = ns, q
                    name = meta["joint_names"][i]
                    delta = math.degrees(q - old[1]) if old else ""
                    row("ros_joints", name, q, v, delta)
                    # ROS 反馈通常每 20 ms 采样，按真实间隔折算到 5 ms 的标记阈值。
                    elapsed_ms = (ns - old[0]) / 1e6 if old else 0.
                    if 0 < elapsed_ms <= args.gap_ms and abs(delta) > args.joint_deg * max(1., elapsed_ms / 5.):
                        mark("ros_joints", name, "measured_step", delta, "deg")
                continue
            if kind == 2 and len(data) == 17:
                hand = SIDE[int(data[2])]
                if data[4] <= 0:
                    if prev.pop(("hands", hand), None):
                        mark("hands", hand, "disconnect" if data[4] < 0 else "invalid_tracking")
                    row("hands", hand, data[3], 0, data[5], *([""] * 14))
                else:
                    row("hands", hand, *data[3:], *step("hands", hand, data[10:]))
                continue
            if (kind == 3 and len(data) == 12) or (kind == 5 and len(data) == 11):
                arm = int(data[2])
                src = "servo" if kind == 3 else "mapped"
                pose = data[-7:]
                if kind == 3:
                    if arm in servo and data[3] != servo[arm][2] + 1:
                        mark(src, arm, "servo_sequence_gap", data[3] - servo[arm][2], "frames")
                    servo[arm] = ns, pose, data[3]
                row(src, arm, *data[3:], *step(src, arm, pose))
                continue
            # 同一回调中各话题到达时刻可以不同，不能把重复快照当成新反馈。
            pose_start = 9 + 2 * len(names)
            arms = layout.get("arms", [])
            if kind != 8 or not names or not arms or len(data) != pose_start + 7 * len(arms):
                warnings["invalid_packet"] += 1
                continue
            q_ms, dq_ms, pose_ms = map(int, data[2:5])
            new_pose = pose_ms > 0 and pose_ms != last_pose_ms
            for arm in range(len(arms)):
                start = pose_start + 7 * arm
                pose = data[start:start + 7]
                delta = step("feedback", arm, pose, pose_ms * 1_000_000) if new_pose else ("", "", "")
                err = ("", "", "")
                if new_pose and arm in servo:
                    stamp, target, _ = servo[arm]
                    age = (ns - stamp) / 1e6
                    if 0 <= age <= args.gap_ms and ns / 1e6 - pose_ms <= args.gap_ms:
                        err = age, *distance(target, pose)
                        if arm not in errors or err[1] > errors[arm]["mm"]:
                            errors[arm] = dict(mm=err[1], deg=err[2], t_s=sec, servo_age_ms=age)
                row("feedback", arm, *data[5:9], pose_ms, int(new_pose), *pose, *delta, *err)
            if data[6] and prev.get("planner") != data[6]:
                mark("feedback", "", "planner_error", int(data[6]))
            prev["planner"] = data[6]
            if new_pose:
                last_pose_ms = pose_ms
            positions = data[9:9 + len(names)]
            velocities = data[9 + len(names):pose_start]
            new_q = q_ms > 0 and q_ms != last_q_ms
            new_dq = dq_ms > 0 and dq_ms != last_dq_ms
            dt = q_ms - last_q_ms if new_q and last_q_ms else None
            if dt is not None and not 0 < dt <= args.gap_ms:
                mark("joints", "", "time_gap", dt, "ms")
            for i, (name, q, v) in enumerate(zip(names, positions, velocities)):
                arm = owners[i]
                delta = math.degrees(q - last_positions[i]) if dt is not None else ""
                row("joints", arm, i, name, q, v, q_ms, dq_ms, int(new_q), int(new_dq),
                    "" if dt is None else dt, delta)
                if dt is None or not 0 < dt <= args.gap_ms:
                    continue
                if abs(delta) > args.joint_deg * max(1., dt / 5.):
                    mark(name, arm, "measured_step", delta, "deg")
                if arm not in peaks or abs(delta) > peaks[arm]["step_deg"]:
                    peaks[arm] = dict(step_deg=abs(delta), joint_index=i, joint_name=name,
                                      t_s=sec, position_dt_ms=dt)
            if new_q:
                last_positions, last_q_ms = positions, q_ms
                position_samples += 1
            if new_dq:
                last_dq_ms = dq_ms
                velocity_samples += 1
    if "events" not in counts:
        (folder / "events.csv").write_text("t_s,monotonic_ns,source,arm_or_hand,event,value,unit\n")
    result = dict(rows=counts, events=warnings, max_measured_step=peaks, max_servo_feedback_error=errors,
                  position_samples=position_samples, velocity_samples=velocity_samples,
                  thresholds=dict(mm=args.mm, deg=args.deg, joint_deg=args.joint_deg, gap_ms=args.gap_ms))
    (folder / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(f"录制目录 {folder}\n记录条数 {dict(counts)}\n标记 {dict(warnings)}")
    for arm, peak in peaks.items():
        print(f"臂 {arm} 最大实测变化 {peak['step_deg']:.4f}°，间隔 {peak['position_dt_ms']} ms，"
              f"关节 {peak['joint_name']}，第 {peak['t_s']:.4f} 秒")
    for arm, peak in errors.items():
        print(f"臂 {arm} 最新目标与反馈最大距离 {peak['mm']:.2f} mm，第 {peak['t_s']:.4f} 秒，含跟随延迟")
    if meta.get("mode") == "sdk" and not position_samples:
        print("未收到 SDK 关节位置，请检查 VR 端是否已更新、启动顺序及机器人连接。")
    if not counts["hands"]:
        print("未收到手柄数据，请检查遥操进程和手柄跟踪。")


def record(folder, args):
    folder.mkdir(parents=True, mode=0o700, exist_ok=False)
    meta = dict(version=2, start_monotonic_ns=time.monotonic_ns(), start_wall_ns=time.time_ns(),
                mode="ros" if args.ros else "sdk")
    session = folder / "session.json"
    session.write_text(json.dumps(meta, indent=2))
    running = True

    def stop(*_):
        nonlocal running
        running = False

    with ExitStack() as stack:
        raw = stack.enter_context((folder / "raw.bin").open("wb"))

        def write(packet):
            raw.write(LENGTH.pack(len(packet)))
            raw.write(packet)

        def sample(*values):
            write(struct.pack(f"={len(values)}d", *values))

        inputs = [sys.stdin] if sys.stdin.isatty() else []
        sock = None
        if args.ros:
            import rclpy
            from diagnostic_msgs.msg import DiagnosticArray
            from geometry_msgs.msg import PoseStamped
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import JointState

            rclpy.init(args=[])
            stack.callback(rclpy.try_shutdown)
            node = rclpy.create_node("modi_vr_recorder")
            stack.callback(node.destroy_node)
            status = stack.enter_context((folder / "status.jsonl").open("w"))

            def hand(msg, i):
                p, q = msg.pose.position, msg.pose.orientation
                sample(2, time.monotonic_ns(), i, math.nan, 1, *([math.nan] * 5),
                       p.x, p.y, p.z, q.x, q.y, q.z, q.w)

            def joints(msg):
                if not msg.position or len(msg.position) != len(msg.name):
                    return
                if "joint_names" not in meta:
                    meta["joint_names"] = list(msg.name)
                    session.write_text(json.dumps(meta, indent=2))
                elif meta["joint_names"] != list(msg.name):
                    raise RuntimeError("关节顺序已变化，请重新录制")
                vel = msg.velocity if len(msg.velocity) == len(msg.name) else [math.nan] * len(msg.name)
                sample(7, time.monotonic_ns(), *(v for pair in zip(msg.position, vel) for v in pair))

            def diagnostic(msg):
                for entry in msg.status:
                    record = dict(monotonic_ns=time.monotonic_ns(), message=entry.message,
                                  values={kv.key: kv.value for kv in entry.values})
                    status.write(json.dumps(record, ensure_ascii=False) + "\n")

            prefix = args.node.rstrip("/")
            for i, side in enumerate(SIDE):
                node.create_subscription(PoseStamped, f"{prefix}/{side}_controller/pose",
                                         lambda msg, i=i: hand(msg, i), qos_profile_sensor_data)
            node.create_subscription(JointState, prefix + "/joint_states", joints, qos_profile_sensor_data)
            node.create_subscription(DiagnosticArray, prefix + "/status", diagnostic, qos_profile_sensor_data)
            print("基础模式，订阅 VR 节点的手柄位姿、实测关节和诊断。")
        else:
            sock = stack.enter_context(receiver())
            inputs.append(sock)
            print("SDK 录制已就绪，请在同机同用户下启动 VR 遥操节点。")
        for sig in (signal.SIGTERM, signal.SIGINT):
            old = signal.signal(sig, stop)
            stack.callback(signal.signal, sig, old)
        print(f"录制到 {folder}\n回车标记异常，Ctrl+C 停止录制并生成 CSV。", flush=True)
        start = time.monotonic()
        report = start + 3
        samples = Counter()
        while running and (not args.duration or time.monotonic() - start < args.duration):
            if args.ros:
                if not rclpy.ok():
                    break
                rclpy.spin_once(node, timeout_sec=.02)
            ready, _, _ = select.select(inputs, [], [], 0 if args.ros else .1)
            for peer in ready:
                if peer is sys.stdin:
                    continue
                if peer is sock:
                    client, _ = sock.accept()
                    inputs.append(client)
                    stack.callback(client.close)
                    continue
                packet = peer.recv(65536)
                if not packet:
                    inputs.remove(peer)
                    peer.close()
                elif packet.startswith(b"{"):
                    layout = json.loads(packet)
                    if "layout" in meta and layout != meta["layout"]:
                        raise RuntimeError("机器人或关节顺序已变化，请重新录制")
                    meta["layout"] = layout
                    session.write_text(json.dumps(meta, ensure_ascii=False, indent=2))
                    print(f"收到模型 {layout['model']}，有 {len(layout['joint_names'])} 个关节", flush=True)
                elif len(packet) >= 16 and len(packet) % 8 == 0:
                    kind, = struct.unpack_from("=d", packet)
                    if kind in (2, 3, 5, 8):
                        write(packet)
                        samples[int(kind)] += 1
            if sys.stdin in ready:
                if sys.stdin.readline():
                    ns = time.monotonic_ns()
                    sample(6, ns)
                    print(f"已标记 {(ns - meta['start_monotonic_ns']) / 1e9:.3f} 秒", flush=True)
                else:
                    inputs.remove(sys.stdin)
            if time.monotonic() >= report:
                raw.flush()
                info = "" if args.ros else (f"  手柄 {samples[2]}  映射 {samples[5]}  伺服 {samples[3]}"
                                            f"  SDK 反馈 {samples[8]}")
                print(f"{time.monotonic()-start:.1f} 秒  {raw.tell()/1e6:.2f} MB{info}", flush=True)
                report = time.monotonic() + 5
    meta["end_wall_ns"] = time.time_ns()
    session.write_text(json.dumps(meta, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path.home() / "modi_vr_records", help="录制根目录")
    parser.add_argument("--duration", type=float, default=0, help="录制秒数，默认等到 Ctrl+C")
    parser.add_argument("--pack", action="store_true", help="生成含原始记录和摘要的调试压缩包")
    parser.add_argument("--ros", action="store_true", help="只订阅已有 ROS 话题，无需重编")
    parser.add_argument("--node", default="/modi_vr_teleop", help="基础模式的 ROS 节点全名")
    parser.add_argument("--export", type=Path, help="仅从已有录制目录中的 raw.bin 重新生成 CSV")
    parser.add_argument("--mm", type=float, default=5., help="位置单步标记阈值，毫米")
    parser.add_argument("--deg", type=float, default=3., help="姿态单步标记阈值，度")
    parser.add_argument("--joint-deg", type=float, default=.5, help="实测关节位置变化标记阈值，按 5 ms 折算，单位为度")
    parser.add_argument("--gap-ms", type=float, default=40., help="超过此时间间隔时仅标记间隔，单位为毫秒")
    args = parser.parse_args()
    if any(not math.isfinite(x) or x <= 0 for x in (args.mm, args.deg, args.joint_deg, args.gap_ms)):
        parser.error("阈值必须为有限正数")
    if not math.isfinite(args.duration) or args.duration < 0:
        parser.error("时长应为有限非负数")
    folder = args.export or args.output / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    if not args.export:
        record(folder, args)
    export(folder, args)
    if args.pack:
        path = folder / "vr_trace.zip"
        with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED, compresslevel=2) as archive:
            for name in ("raw.bin", "session.json", "summary.json", "events.csv", "status.jsonl"):
                if (folder / name).is_file():
                    archive.write(folder / name, arcname=name)
        print(f"调试压缩包 {path}")


if __name__ == "__main__":
    os.umask(0o077)
    try:
        main()
    except ImportError as exc:
        sys.exit(f"请先加载 ROS 2 环境并用系统 Python 运行。{exc}")
    except (OSError, ValueError, RuntimeError) as exc:
        sys.exit(f"录制失败，{exc}")
