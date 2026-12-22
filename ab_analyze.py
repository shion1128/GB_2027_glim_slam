#!/usr/bin/env python3
"""离线回放 A/B 分析: 停点误差 + 逐帧耗时 + 重复性。

用法:
  python3 ab_analyze.py <bag_dir> [<bag_dir> ...] [--topic T] [--json out.json]

对每个 bag:
  1) 读位姿话题 (默认 /glim_ros/odom)，得到 (header 时间, x, y, yaw)
  2) 由轨迹差分算速度，检测停点段 (|v|<0.03 m/s 持续 >=0.6 s)，取段内中位位置，
     把 livox_frame 位姿换算成 base_footprint (URDF: dx=0.134, dy=0.2524)
  3) 4 个停点按顺序与 topology_map 的 4 个 waypoint 比较，打印 Δx Δy |Δ|
  4) 用 bag 的“接收时间戳”算每帧耗时 (回放时 glim 同步处理，接收间隔≈计算耗时)
"""
import argparse
import json
import math

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

SUPPORTED = ("nav_msgs/msg/Odometry", "geometry_msgs/msg/PoseStamped")
# topology_map.yaml 的 4 个 waypoint (spot_1..spot_4)
SPOTS = [(4.25, 0.28), (4.25, 4.54), (0.14, 4.54), (0.14, 0.28)]
# URDF: livox_frame -> base_footprint
LIVOX_TO_BASE = (0.134, 0.2524)

STOP_V = 0.03      # m/s, 低于此速度认为静止
STOP_MIN_S = 0.6   # s, 静止需持续的时长
MERGE_GAP_S = 0.4  # s, 两段静止间隔小于此则合并


def read_bag(bag, topic):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in types:
        raise SystemExit(f"{bag}: 没有 {topic}; 实际: {sorted(types)}")
    if types[topic] not in SUPPORTED:
        raise SystemExit(f"{bag}: 不支持的类型 {types[topic]}")
    cls = get_message(types[topic])

    T, P, Y, R = [], [], [], []
    while reader.has_next():
        t_name, data, recv_t = reader.read_next()
        if t_name != topic:
            continue
        m = deserialize_message(data, cls)
        if types[topic] == "nav_msgs/msg/Odometry":
            p, q = m.pose.pose.position, m.pose.pose.orientation
        else:
            p, q = m.pose.position, m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        T.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        P.append((p.x, p.y))
        Y.append(yaw)
        R.append(recv_t * 1e-9)
    if not T:
        raise SystemExit(f"{bag}: {topic} 没有消息")
    T, P, Y, R = np.array(T), np.array(P), np.array(Y), np.array(R)
    o = np.argsort(T)
    return T[o], P[o], Y[o], R[o]


def detect_stops(T, P, Y):
    """返回 [(t_start, t_end, base_x, base_y, yaw), ...]"""
    t = T - T[0]
    # 0.3 s 窗口的平均速度（对噪声稳健）
    v = np.zeros(len(t))
    for i in range(len(t)):
        j = np.searchsorted(t, t[i] + 0.3)
        if j < len(t):
            v[i] = np.linalg.norm(P[j] - P[i]) / max(t[j] - t[i], 1e-6)
    still = v < STOP_V
    segs = []
    i = 0
    while i < len(still):
        if not still[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(still) and still[j + 1]:
            j += 1
        if t[j] - t[i] >= STOP_MIN_S:
            if segs and t[i] - segs[-1][1] < MERGE_GAP_S:
                segs[-1] = (segs[-1][0], t[j])
            else:
                segs.append((t[i], t[j]))
        i = j + 1
    res = []
    for (a, b) in segs:
        k = (t >= a) & (t <= b)
        bx, by = P[k, 0].mean(), P[k, 1].mean()
        yaw = float(np.mean(Y[k]))
        # livox_frame -> base_footprint (URDF 偏移)
        rx = bx + LIVOX_TO_BASE[0] * math.cos(yaw) - LIVOX_TO_BASE[1] * math.sin(yaw)
        ry = by + LIVOX_TO_BASE[0] * math.sin(yaw) + LIVOX_TO_BASE[1] * math.cos(yaw)
        res.append((a, b, rx, ry, yaw))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--topic", default="/glim_ros/odom")
    ap.add_argument("--json", default=None)
    args = ap.parse_args()

    summary = {}
    all_stops = {}
    for bag in args.bags:
        T, P, Y, R = read_bag(bag, args.topic)
        name = bag.rstrip("/").split("/")[-1]
        stops = detect_stops(T, P, Y)
        all_stops[name] = stops
        dt = np.diff(T)
        dtr = np.diff(R)
        dur = T[-1] - T[0]
        print(f"\n=== {name}  n={len(T)}  dur={dur:.1f}s  "
              f"({len(T) / dur:.2f} Hz) ===")
        print(f"  接收间隔(ms): mean={dtr.mean()*1e3:.1f} median={np.median(dtr)*1e3:.1f} "
              f"p90={np.percentile(dtr,90)*1e3:.1f} max={dtr.max()*1e3:.1f} | "
              f"总耗时≈{(R[-1]-R[0]):.1f}s  ({np.median(dtr)*1e3:.1f} ms/帧)")
        print(f"  帧间隔(header, ms): mean={dt.mean()*1e3:.1f} "
              f"p95={np.percentile(dt,95)*1e3:.1f} max={dt.max()*1e3:.1f}")
        print(f"  停点 {len(stops)} 个 (按最近 waypoint 匹配):")
        errs = []
        for k, (a, b, x, y, yaw) in enumerate(stops):
            wi = int(np.argmin([math.hypot(x - wx, y - wy) for wx, wy in SPOTS]))
            dx, dy = x - SPOTS[wi][0], y - SPOTS[wi][1]
            errs.append((dx, dy))
            print(f"    #{k+1} t=[{a:5.1f},{b:5.1f}]  base=({x:6.3f},{y:6.3f})"
                  f"  wp{wi+1}  Δ=({dx:+.3f},{dy:+.3f})  |Δ|={math.hypot(dx,dy):.3f}")
        if errs:
            e = np.array(errs)
            print(f"  误差: |Δx|={np.abs(e[:,0]).mean()*100:.1f}cm  "
                  f"|Δy|={np.abs(e[:,1]).mean()*100:.1f}cm  "
                  f"均值|Δ|={np.sqrt((e**2).sum(1)).mean()*100:.1f}cm  "
                  f"max|Δ|={np.sqrt((e**2).sum(1)).max()*100:.1f}cm")
        summary[name] = {
            "n": int(len(T)),
            "dur_s": float(dur),
            "ms_per_frame_median": float(np.median(dtr) * 1e3),
            "ms_per_frame_p90": float(np.percentile(dtr, 90) * 1e3),
            "span_s": float(R[-1] - R[0]),
            "stops": [[float(s[2]), float(s[3])] for s in stops],
            "errs_m": [[float(e[0]), float(e[1])] for e in errs] if errs else [],
        }

    # 重复性: 同名前缀 (去掉 _rN) 的多条轨迹停点两两差
    import collections
    groups = collections.defaultdict(list)
    for name in all_stops:
        key = name.split("_r")[0] if "_r" in name else name
        groups[key].append(name)
    for key, names in groups.items():
        if len(names) < 2:
            continue
        print(f"\n--- 重复性 [{key}] ({len(names)} 次) ---")
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, b = all_stops[names[i]], all_stops[names[j]]
                if len(a) != len(b):
                    print(f"  {names[i]} vs {names[j]}: 停点数不同 ({len(a)}/{len(b)})")
                    continue
                d = np.array([[a[k][2] - b[k][2], a[k][3] - b[k][3]] for k in range(len(a))])
                print(f"  {names[i]} vs {names[j]}: "
                      f"max|Δ|={np.abs(d).max()*100:.1f}cm  "
                      + " ".join(f"#{k+1}({d[k,0]*100:+.1f},{d[k,1]*100:+.1f})cm" for k in range(len(a))))

    if args.json:
        with open(args.json, "w") as f:
            json.dump(summary, f, indent=2)
        print(f"\nJSON -> {args.json}")


if __name__ == "__main__":
    main()
