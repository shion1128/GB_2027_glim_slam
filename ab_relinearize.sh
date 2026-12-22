#!/usr/bin/env bash
# 离线 A/B: isam2_relinearize_thresh 扫描 + 3 次重复
#
# 用法:
#   ./ab_relinearize.sh                 # 默认 0.1 0.01 0.001，各 3 次
#   THRESHS="0.1 0.01" RUNS=1 ./ab_relinearize.sh
#
# 产物: $OUT/t<thresh>_r<run>/  (录到的 /glim_ros/odom, /glim_ros/odom_scanend)
#       $OUT/t<thresh>_r<run>.log (glim_rosbag 的 stdout+stderr)
#       $OUT/t<thresh>_r<run>.time (秒)
# 结束后自动恢复 config_odometry_gpu.json 原值。
set -u

WS=/home/mika/Ichika-feature-pointlio-gicp
CFGDIR=$WS/src/gb2026_bringup/config/glim/mid360_gpu
CFG=$CFGDIR/config_odometry_gpu.json
BAG=/home/mika/bags/bags/raw_mid360_200420
OUT=${OUT:-/tmp/ab_20261219}
THRESHS=${THRESHS:-"0.1 0.01 0.001"}
RUNS=${RUNS:-3}

set +u    # ROS 的 setup.bash 不支持 set -u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash" || { echo "source install/setup.bash 失败"; exit 1; }
set -u

mkdir -p "$OUT"
cp -a "$CFG" "$OUT/config_odometry_gpu.json.orig"
trap 'cp -a "$OUT/config_odometry_gpu.json.orig" "$CFG"; echo "[restore] thresh 已还原"' EXIT

echo "[env] glim_ros -> $(ros2 pkg prefix glim_ros)"
grep -n '"isam2_relinearize_skip"\|"isam2_relinearize_thresh"' "$CFG"

for th in $THRESHS; do
  # 只替换 config_odometry_gpu.json 里的 isam2_relinearize_thresh 数值，保留注释
  sed -i -E "s/(\"isam2_relinearize_thresh\"[[:space:]]*:[[:space:]]*)[-0-9.eE+]+/\1$th/" "$CFG"
  got=$(grep -oP '"isam2_relinearize_thresh"\s*:\s*\K[-0-9.eE+]+' "$CFG")
  echo "======== thresh -> $got ========"

  for r in $(seq 1 "$RUNS"); do
    name="t${th}_r${r}"
    rm -rf "$OUT/$name" "$OUT/$name.log" "$OUT/$name.time" "$OUT/dump_$name"
    echo "---- [$name] 开始 $(date +%H:%M:%S)"

    ros2 bag record -s sqlite3 -o "$OUT/$name" \
        /glim_ros/odom /glim_ros/odom_scanend > "$OUT/$name.rec.log" 2>&1 &
    REC=$!
    # 等录制节点真正订阅上（rviz_viewer 只在有订阅者时才发 odom）
    for i in $(seq 1 40); do
      grep -q "Subscribed to topic" "$OUT/$name.rec.log" && break
      sleep 0.25
    done

    t0=$(date +%s.%N)
    ros2 run glim_ros glim_rosbag "$BAG" --ros-args \
      -p config_path:="$CFGDIR" \
      -p auto_quit:=true \
      -p dump_path:="$OUT/dump_$name" \
      > "$OUT/$name.log" 2>&1
    rc=$?
    t1=$(date +%s.%N)
    echo "$t0 $t1 $rc" > "$OUT/$name.time"

    sleep 1
    kill -INT $REC 2>/dev/null
    wait $REC 2>/dev/null
    rm -rf "$OUT/dump_$name"     # dump 里是点云，删掉省空间

    echo "[$name] 回放耗时 $(echo "$t1 - $t0" | bc)s  rc=$rc  " \
         "odom=$(ls "$OUT/$name"/*.db3 2>/dev/null | wc -l)个db3  " \
         "warn: $(grep -c -i 'fallback happened' "$OUT/$name.log" 2>/dev/null)次 fallback"
  done
done

echo
echo "==== 汇总分析 ===="
python3 "$WS/ab_analyze.py" "$OUT"/t*/ 2>/dev/null
