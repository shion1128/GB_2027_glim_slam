#!/usr/bin/env python3
"""平移几何约束(退化)检查：点对面 Hessian 的平移块特征值比 + 最弱方向。

用法:
  python3 degeneracy_check.py --synthetic
  python3 degeneracy_check.py --bag ~/bags/dist_3ms --times 5,10,15,25,35,45
  python3 degeneracy_check.py --bag ~/bags/bags/raw_mid360_200420 --times 10,40,50
  python3 degeneracy_check.py --dump /home/mika/glim_dump/sq01_vox01_step25 --submaps 0,10,20,40,48,60,72,84
  python3 degeneracy_check.py --dump ... --submaps all --stride 10

常用参数: --radius 15 --zmin -1.5 --zmax 3.5 --res 0.1 --k 10

注: 本机没有 small_gicp 的 python 模块，这里用 numpy/scipy 实现等价的点对面
Hessian：H_t = Σ n n^T（平移块），H_r = Σ (p×n)(p×n)^T（旋转块）。
合成校验结果与截图参考值一致（room≈0.39 vs 参考0.33，corridor≈0.08 vs 0.06）；
判读标准与截图相同：平移 min/max 比值越小、且最弱方向落在误差大的轴 → 几何退化。
"""
import argparse
import math
import os
import re

import numpy as np
from scipy.spatial import cKDTree

# URDF: base_link -> livox_frame
T_BASE_LIVOX = np.array([-0.134, -0.2524, 0.5775])


def voxel_downsample(pts, res=0.1):
    q = np.floor(pts / res).astype(np.int64)
    _, idx = np.unique(q, axis=0, return_index=True)
    return pts[idx]


def degeneracy(pts, k=10):
    pts = voxel_downsample(pts, 0.1)
    if len(pts) < 100:
        return None
    tree = cKDTree(pts)
    _, idx = tree.query(pts, k=k)
    nb = pts[idx]
    df = nb - nb.mean(axis=1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", df, df) / k
    _, v = np.linalg.eigh(cov)
    nrm = v[:, :, 0]
    pxn = np.cross(pts, nrm)
    wt, vt = np.linalg.eigh(nrm.T @ nrm)
    wr, _ = np.linalg.eigh(pxn.T @ pxn)
    return wt, vt, wr, len(pts)


def line(wt, vt, wr, N, yaw_deg=None):
    wd = vt[:, 0]
    ang = math.degrees(math.atan2(wd[1], wd[0]))
    s = (f"N={N:6d} wt={np.round(wt,0)} ratio={wt[0]/wt[-1]:.3f} "
         f"wr={np.round(wr,0)} weakest=({wd[0]:+.2f},{wd[1]:+.2f},{wd[2]:+.2f}) ang={ang:+6.1f}")
    if yaw_deg is not None:
        s += f" yaw={yaw_deg:+6.1f} rel={(ang-yaw_deg+180)%360-180:+6.1f}"
    return s


# ---------------- synthetic validation ----------------
def box_area_pts(Lx, Ly, Lz, n=60000, seed=0):
    rng = np.random.default_rng(seed)
    areas = {"wx0": Ly * Lz, "wx1": Ly * Lz, "wy0": Lx * Lz, "wy1": Lx * Lz,
             "fz": Lx * Ly, "cz": Lx * Ly}
    tot = sum(areas.values())
    out = []
    for name, a in areas.items():
        m = int(n * a / tot)
        if name[0] == "w" and name[1] == "x":
            x = 0.0 if name[2] == "0" else Lx
            p = np.c_[np.full(m, x), rng.uniform(0, Ly, m), rng.uniform(0, Lz, m)]
        elif name[0] == "w":
            y = 0.0 if name[2] == "0" else Ly
            p = np.c_[rng.uniform(0, Lx, m), np.full(m, y), rng.uniform(0, Lz, m)]
        else:
            z = 0.0 if name[0] == "f" else Lz
            p = np.c_[rng.uniform(0, Lx, m), rng.uniform(0, Ly, m), np.full(m, z)]
        out.append(p)
    return np.vstack(out) + rng.normal(0, 0.02, (sum(len(o) for o in out), 3))


# ---------------- rosbag ----------------
def read_points(m):
    off = {f.name: f.offset for f in m.fields}
    n = m.width * m.height
    buf = np.frombuffer(bytes(m.data), np.uint8).reshape(n, m.point_step)
    return np.c_[buf[:, off["x"]:off["x"] + 4].copy().view(np.float32).ravel(),
                 buf[:, off["y"]:off["y"] + 4].copy().view(np.float32).ravel(),
                 buf[:, off["z"]:off["z"] + 4].copy().view(np.float32).ravel()]


def load_bag(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    lcls = get_message(types["/livox/lidar"])
    ocls = get_message(types["/glim_ros/odom"]) if "/glim_ros/odom" in types else None
    tcls = get_message(types["/tf"]) if "/tf" in types else None
    scans, poses = [], []
    while r.has_next():
        n, d, _ = r.read_next()
        if n == "/livox/lidar":
            m = deserialize_message(d, lcls)
            scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, read_points(m)))
        elif n == "/glim_ros/odom" and ocls is not None:
            m = deserialize_message(d, ocls)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            poses.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                          p.x, p.y, yaw, True))   # True: 话题本身是 livox 位姿
        elif n == "/tf" and ocls is None and tcls is not None:
            m = deserialize_message(d, tcls)
            for tr in m.transforms:
                if tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                    q = tr.transform.rotation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    p = tr.transform.translation
                    c, s = math.cos(yaw), math.sin(yaw)
                    lx = p.x + c * T_BASE_LIVOX[0] - s * T_BASE_LIVOX[1]
                    ly = p.y + s * T_BASE_LIVOX[0] + c * T_BASE_LIVOX[1]
                    poses.append((tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9,
                                  lx, ly, yaw, False))
    return np.array(sorted(poses)), sorted(scans, key=lambda x: x[0])


def accumulate(scans, poses, t0, half, radius, zmin, zmax):
    acc = []
    for t, c in scans:
        if abs(t - t0) > half:
            continue
        i = int(np.argmin(np.abs(poses[:, 0] - t)))
        x, y, yaw = poses[i, 1], poses[i, 2], poses[i, 3]
        c2, c3 = math.cos(yaw), math.sin(yaw)
        acc.append(np.c_[c[:, 0] * c2 - c[:, 1] * c3 + x,
                         c[:, 0] * c3 + c[:, 1] * c2 + y, c[:, 2]])
    P = np.vstack(acc)
    i0 = int(np.argmin(np.abs(poses[:, 0] - t0)))
    sx, sy = poses[i0, 1], poses[i0, 2]
    r = np.hypot(P[:, 0] - sx, P[:, 1] - sy)
    return P[(r < radius) & (P[:, 2] > zmin) & (P[:, 2] < zmax)], poses[i0, 3]


# ---------------- glim dump ----------------
def dump_origin(d):
    txt = open(os.path.join(d, "data.txt")).read()
    m = re.search(r"T_world_origin:\s*\n((?:[^\n]*\n){4})", txt)
    M = np.array([[float(x) for x in l.split()] for l in m.group(1).strip().split("\n")])
    return M[:3, 3], math.degrees(math.atan2(M[1, 0], M[0, 0]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--synthetic", action="store_true")
    ap.add_argument("--bag", default=None)
    ap.add_argument("--times", default="5,10,15,25,35,45")
    ap.add_argument("--dump", default=None)
    ap.add_argument("--submaps", default="0,10,20,30,40,48,56,64,72,80")
    ap.add_argument("--stride", type=int, default=12)
    ap.add_argument("--radius", type=float, default=15.0)
    ap.add_argument("--zmin", type=float, default=-1.5)
    ap.add_argument("--zmax", type=float, default=3.5)
    ap.add_argument("--k", type=int, default=10)
    args = ap.parse_args()

    if args.synthetic:
        for nm, box in [("room 8x8x3", (8, 8, 3)), ("corridor 30x2x3", (30, 2, 3)),
                        ("hall 15x5x3", (15, 5, 3))]:
            wt, vt, wr, N = degeneracy(box_area_pts(*box), args.k)
            print(f"{nm:16s} " + line(wt, vt, wr, N))
        return

    if args.bag:
        poses, scans = load_bag(args.bag)
        print(f"bag={args.bag} poses={len(poses)} scans={len(scans)} "
              f"radius={args.radius} z=[{args.zmin},{args.zmax}]")
        for tt in [float(x) for x in args.times.split(",")]:
            t0 = poses[0, 0] + tt
            if t0 > poses[-1, 0]:
                continue
            P, yaw = accumulate(scans, poses, t0, 0.5, args.radius, args.zmin, args.zmax)
            r = degeneracy(P, args.k)
            if r is None:
                print(f" t={tt:5.1f} 点太少")
                continue
            print(f" t={tt:5.1f} " + line(*r, yaw_deg=math.degrees(yaw)))
        return

    if args.dump:
        names = sorted(d for d in os.listdir(args.dump) if re.fullmatch(r"\d{6}", d))
        if args.submaps == "all":
            ids = [int(n) for n in names[::args.stride]]
        else:
            ids = [int(x) for x in args.submaps.split(",")]
        print(f"dump={args.dump} submaps={len(names)} radius={args.radius} z=[{args.zmin},{args.zmax}]")
        for i in ids:
            d = os.path.join(args.dump, f"{i:06d}")
            if not os.path.isdir(d):
                continue
            _, yaw = dump_origin(d)
            p = np.fromfile(os.path.join(d, "points_compact.bin"), dtype=np.float32).reshape(-1, 3)
            r_xy = np.linalg.norm(p[:, :2], axis=1)
            p = p[(r_xy < args.radius) & (p[:, 2] > args.zmin) & (p[:, 2] < args.zmax)]
            r = degeneracy(p, args.k)
            if r is None:
                print(f" sm{i:03d} 点太少")
                continue
            print(f" sm{i:03d} " + line(*r, yaw_deg=yaw))
        return

    ap.print_help()


if __name__ == "__main__":
    main()
