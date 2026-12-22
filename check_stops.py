#!/usr/bin/env python3
"""从 bag 的 GLIM 位姿话题里取 4 个停点，和 topology_map 的 waypoint 对比。

用法:
  python3 check_stops.py <bag_dir> [time_offset] [--topic TOPIC ...]

time_offset: 离线回放(glim_rosbag)冷启动会丢前 3 s (initialization_window_size=3.0)
             的 odom，此时传 -3.0；实时录的原始 bag 传 0（默认）。

不带 --topic 时，自动对 bag 里存在的下列话题逐个输出（存在几个打几个）：
  /glim_ros/pose_corrected   geometry_msgs/PoseStamped  (map 系，含子图/全局修正)
  /glim_ros/odom_corrected   nav_msgs/Odometry          (odom 系，纯里程计优化后)
  /glim_ros/odom             nav_msgs/Odometry          (odom 系，优化前预测)
  /glim_ros/pose             geometry_msgs/PoseStamped  (map 系，优化前预测)

--topic 可指定任意 Odometry / PoseStamped 话题，可重复给多个。
"""
import argparse
import math

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# topology_map.yaml 里的 4 个 waypoint
SPOTS = [(4.25, 0.28), (4.25, 4.54), (0.14, 4.54), (0.14, 0.28)]
# 原始时间轴(相对第一帧 odom)上 4 个停点的时刻
STOP_TIMES = [18.2, 28.9, 40.5, 51.0]
# URDF: livox_frame -> base_footprint (base_footprint 为原点时)
LIVOX_TO_BASE = (0.134, 0.2524)

DEFAULT_TOPICS = [
    "/glim_ros/pose_corrected",
    "/glim_ros/odom_corrected",
    "/glim_ros/odom",
    "/glim_ros/pose",
]
SUPPORTED_TYPES = ("nav_msgs/msg/Odometry", "geometry_msgs/msg/PoseStamped")


def extract_pose(msg, msg_type):
    """取 (x, y, qx, qy, qz, qw)，兼容 Odometry 和 PoseStamped。"""
    if msg_type == "nav_msgs/msg/Odometry":
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
    else:
        p, q = msg.pose.position, msg.pose.orientation
    return p.x, p.y, q.x, q.y, q.z, q.w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag", help="bag 目录")
    ap.add_argument("time_offset", nargs="?", type=float, default=0.0,
                    help="时间偏移(s)，离线 glim_rosbag 回放通常传 -3.0")
    ap.add_argument("--topic", action="append", default=None,
                    help="指定话题(可多次)，默认自动识别 bag 内的 glim_ros 位姿话题")
    args = ap.parse_args()

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    if args.topic:
        topics = []
        for t in args.topic:
            if t not in types:
                raise SystemExit(f"{args.bag} 里没有话题 {t}；实际话题: {list(types)}")
            if types[t] not in SUPPORTED_TYPES:
                raise SystemExit(f"不支持的话题类型 {types[t]}（只支持 {SUPPORTED_TYPES}）")
            topics.append(t)
    else:
        topics = [t for t in DEFAULT_TOPICS if t in types and types[t] in SUPPORTED_TYPES]
        if not topics:
            raise SystemExit(f"{args.bag} 里没有可用的位姿话题；实际话题: {list(types)}")

    msg_classes = {t: get_message(types[t]) for t in topics}
    rows = {t: [] for t in topics}

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in rows:
            continue
        m = deserialize_message(data, msg_classes[topic])
        x, y, qx, qy, qz, qw = extract_pose(m, types[topic])
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        rows[topic].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, x, y, yaw))

    for topic in topics:
        r = rows[topic]
        if not r:
            print(f"\n=== {topic} ({types[topic]}): 没有消息 ===")
            continue
        a = np.array(r)
        a = a[np.argsort(a[:, 0])]
        a[:, 0] -= a[0, 0]
        print(f"\n=== {topic} ({types[topic]}, n={len(a)}) ===")
        for k, tq in enumerate(STOP_TIMES):
            i = int(np.argmin(np.abs(a[:, 0] - (tq + args.time_offset))))
            x, y, yaw = a[i, 1], a[i, 2], a[i, 3]
            bx = x + LIVOX_TO_BASE[0] * math.cos(yaw) - LIVOX_TO_BASE[1] * math.sin(yaw)
            by = y + LIVOX_TO_BASE[0] * math.sin(yaw) + LIVOX_TO_BASE[1] * math.cos(yaw)
            print(f"spot{k + 1} t_rel={a[i, 0]:5.1f}  base=({bx:6.3f},{by:6.3f})  "
                  f"Δ=({bx - SPOTS[k][0]:+.3f},{by - SPOTS[k][1]:+.3f})")


if __name__ == "__main__":
    main()
