#!/usr/bin/env python3
"""直线行驶时「轨迹前进方向」与「软件车体朝向」的夹角 -> 判断 LiDAR 与 base 的 yaw 外参。

用法:
  python3 yaw_check.py <bag_dir> [--topic T] [--cmd-topic /cmd_vel]
                       [--vmin 0.2] [--wmax 0.5]

原理:
  1. 读位姿话题（默认自动找 /glim_ros/odom_corrected，其次 /glim_ros/odom，
     类型支持 nav_msgs/Odometry 和 geometry_msgs/PoseStamped）
  2. 选「直线稳态段」：速度 > vmin 且 |yaw rate| < wmax(deg/s) 的连续帧
  3. 每段用 SVD 拟合直线得到运动方向角，与段内平均 yaw 相减 -> motion - yaw
  4. 若 bag 里有 /cmd_vel，打印该段平均指令方向 atan2(vy, vx)：
       - 指令方向 ≈ 0（纯前进 vy=0）：motion - yaw 就是 lidar/base 的 yaw 外参偏差
       - 指令方向 ≠ 0（带侧移）：外参 ≈ 指令方向 - (motion - yaw)
"""
import argparse
import math
import os

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

SUPPORTED_POSE = ("nav_msgs/msg/Odometry", "geometry_msgs/msg/PoseStamped")
PREFERRED = ("/glim_ros/odom_corrected", "/glim_ros/pose_corrected", "/glim_ros/odom")


def read_bag(bag, topic):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic is None:
        topic = next((t for t in PREFERRED if t in types and types[t] in SUPPORTED_POSE), None)
        if topic is None:
            raise SystemExit(f"{bag}: 没找到可用的位姿话题; 实际: {sorted(types)}")
    if types.get(topic) not in SUPPORTED_POSE:
        raise SystemExit(f"{bag}: 话题 {topic} 类型不支持: {types.get(topic)}")

    pose_cls = get_message(types[topic])
    cmd_cls = get_message(types["/cmd_vel"]) if "/cmd_vel" in types else None
    rows, cmd = [], []
    while reader.has_next():
        name, data, recv = reader.read_next()
        if name == topic:
            m = deserialize_message(data, pose_cls)
            if types[topic] == "nav_msgs/msg/Odometry":
                p, q = m.pose.pose.position, m.pose.pose.orientation
            else:
                p, q = m.pose.position, m.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, yaw))
        elif cmd_cls is not None and name == "/cmd_vel":
            m = deserialize_message(data, cmd_cls)
            cmd.append((recv * 1e-9, m.linear.x, m.linear.y, m.angular.z))

    rows = np.array(sorted(rows))
    cmd = np.array(sorted(cmd)) if cmd else None
    return topic, rows, cmd


def load_tum(path):
    """读 GLIM dump 的 TUM 轨迹 (stamp x y z qx qy qz qw)。"""
    a = np.loadtxt(path)
    qx, qy, qz, qw = a[:, 4], a[:, 5], a[:, 6], a[:, 7]
    yaw = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    rows = np.c_[a[:, 0], a[:, 1], a[:, 2], yaw]
    return rows[np.argsort(rows[:, 0])]


def analyze_one(label, rows, cmd, args):
    T, P, Y = rows[:, 0], rows[:, 1:3], np.unwrap(rows[:, 3])
    t = T - T[0]
    dt = np.diff(t)
    speed = np.r_[np.linalg.norm(np.diff(P, axis=0), axis=1) / np.maximum(dt, 1e-6), 0.0]
    # 0.5 s 窗口的中心差分偏航角速度，避免 10 Hz 单帧噪声
    yaw_rate = np.zeros_like(Y)
    for i in range(len(t)):
        lo = np.searchsorted(t, t[i] - 0.25)
        hi = max(np.searchsorted(t, t[i] + 0.25), i + 1)
        if hi - lo >= 2 and t[hi - 1] > t[lo]:
            yaw_rate[i] = (Y[hi - 1] - Y[lo]) / (t[hi - 1] - t[lo])

    sel = (speed > args.vmin) & (np.abs(yaw_rate) < math.radians(args.wmax))
    segs = []
    n = len(sel)
    i = 0
    while i < n:
        if not sel[i]:
            i += 1
            continue
        j = i
        gap = 0
        k = i + 1
        while k < n and gap <= 2:      # 允许 2 帧以内的空洞
            if sel[k]:
                j = k
                gap = 0
            else:
                gap += 1
            k += 1
        if j - i >= 5:
            segs.append((i, j))
        i = k

    print(f"\n=== {label}: n={len(t)} dur={t[-1]:.1f}s 直线稳态段={len(segs)} "
          f"(v>{args.vmin} m/s, |w|<{args.wmax} deg/s) ===")
    diffs, lens = [], []
    for k, (i, j) in enumerate(segs):
        A = P[i:j + 1]
        length = np.sum(np.linalg.norm(np.diff(A, axis=0), axis=1))
        if length < 0.8:
            continue
        c = A.mean(axis=0)
        _, _, Vt = np.linalg.svd(A - c, full_matrices=False)
        d = Vt[0]
        if np.dot(A[-1] - A[0], d) < 0:
            d = -d
        motion = math.degrees(math.atan2(d[1], d[0]))
        yaw = math.degrees(Y[i:j + 1].mean())
        diff = (motion - yaw + 180) % 360 - 180
        lat = (A - c) @ np.array([-d[1], d[0]])
        line = (f"  seg{k + 1} t=[{t[i]:6.1f},{t[j]:6.1f}] len={length:5.2f}m "
                f"v={speed[i:j + 1].mean():.2f} motion-yaw={diff:+.2f}deg "
                f"yaw_std={math.degrees(Y[i:j + 1].std()):.2f}deg lat_std={lat.std() * 100:.1f}cm")
        if cmd is not None:
            tc = cmd[:, 0] - T[0]
            m = (tc >= t[i]) & (tc <= t[j])
            if m.any():
                vx, vy = cmd[m, 1].mean(), cmd[m, 2].mean()
                line += f" cmd_ang={math.degrees(math.atan2(vy, vx)):+.2f}deg(vy={vy:+.3f})"
        print(line)
        diffs.append(diff)
        lens.append(length)
    if diffs:
        w = np.array(lens)
        print(f"  >> {len(diffs)} 段有效, 总长 {w.sum():.1f}m: 平均 {np.mean(diffs):+.2f}deg, "
              f"长度加权 {np.average(diffs, weights=w):+.2f}deg, "
              f"范围 [{np.min(diffs):+.2f},{np.max(diffs):+.2f}]deg")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path", help="rosbag 目录 / GLIM dump 目录 / TUM 轨迹 txt")
    ap.add_argument("--topic", default=None)
    ap.add_argument("--vmin", type=float, default=0.2, help="m/s, 直线段最低速度")
    ap.add_argument("--wmax", type=float, default=0.5, help="deg/s, 直线段最大偏航角速度")
    args = ap.parse_args()

    p = args.path
    if p.endswith(".txt"):
        analyze_one(p, load_tum(p), None, args)
    elif os.path.isdir(p) and os.path.exists(os.path.join(p, "metadata.yaml")):
        topic, rows, cmd = read_bag(p, args.topic)
        analyze_one(f"{p} [{topic}]", rows, cmd, args)
    elif os.path.isdir(p) and (os.path.exists(os.path.join(p, "odom_imu.txt")) or
                              os.path.exists(os.path.join(p, "traj_imu.txt"))):
        for fn in ("odom_imu.txt", "traj_imu.txt"):
            f = os.path.join(p, fn)
            if os.path.exists(f):
                analyze_one(f"{p}/{fn}", load_tum(f), None, args)
    else:
        raise SystemExit(f"{p}: 不是 rosbag(含 metadata.yaml)、GLIM dump(含 odom_imu/traj_imu.txt) 或 TUM txt")


if __name__ == "__main__":
    main()
