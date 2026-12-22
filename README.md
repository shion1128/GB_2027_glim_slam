# 此代码为26届RC的算法测试 使用 GLIM（已替换原 Point-LIO + small_gicp）

# For Mid360:

    切换不同雷达时记得先去 gb2026_bringup/config下 修改 mid360_user_config.json 文件
    eg.  
    "lidar_configs": 
      "ip": "192.168.1.196"

    雷达型号看二维码标签上的数字末尾两位 如果是93 则改"ip": "192.168.1.193"

# Build:

```bash
    source build.sh 

#安装完索所有依赖后 直接在命令行执行该命令 会自动根据依赖编译该项目下的所有功能包 并且后续修改 除代码内容 无需再次编译 如params.yaml的内容修改后可直接运行

# 注意：GLIM 的核心库(glim / gtsam / gtsam_points / iridescence)是预编译安装在 ~/GLIMinstall-main 与 ~/lib 下，
#      ROS 层源码已随本项目放在 src/glim_ros，可直接修改并随工作区一起编译。
#      build.sh 已经在 colcon build 前把上述依赖路径写入 CMAKE_PREFIX_PATH / LD_LIBRARY_PATH / AMENT_PREFIX_PATH。
#      新开终端如需直接运行（不重新编译），需要先 source install/setup.bash 并执行同样的 export，或者直接 `source build.sh`。
#      不要 source ~/GLIMinstall-main/install/setup.bash，否则会引入另一份同名 glim_ros 包而冲突。
```

# How to use：

```bash
# Mapping：

    ros2 launch gb2026_bringup slam_launch.py slam_type:=glim glim_mode:=gpu
    
    glim_mode 可选：gpu（GPU 里程计+子图+全局优化，默认） / cpu（全 CPU） / odom（纯里程计，不建图）
    glim_mode 对应配置目录：src/gb2026_bringup/config/glim/mid360_<glim_mode>
    执行之后直接 ctrl+c 打断，GLIM 会把地图包 graph.bin / values.bin / traj_lidar.txt 等存到 /tmp/dump

# Bringup：

    ros2 launch gb2026_bringup rc_r2_bringup_launch.py glim_mode:=gpu

# Tick Behaviour_Tree：

    ros2 launch r2_behavior_tree bringup_BT_launch.py


# Delay Behaviour_Tree：
        <Delay delay_msec="20000">
          <AlwaysSuccess />
        </Delay>
```


# 话题 / 坐标系（GLIM）

    glim_ros 节点名: glim_ros，主要输出话题（均在 /glim_ros/ 下）:
      /glim_ros/odom                  nav_msgs/Odometry      frame=odom, child=livox_frame
      /glim_ros/lidar_odom            nav_msgs/Odometry      frame=odom, child=livox_frame（雷达位姿）
      /glim_ros/pose                  geometry_msgs/PoseStamped   frame=map
      /glim_ros/points                当前帧点云（livox_frame）
      /glim_ros/aligned_points        当前帧点云（map）
      /glim_ros/map                   全局子图拼接地图（map，Transient Local）

    TF 树（仅 GLIM 发布动态部分，其余来自 URDF / robot_state_publisher）:
      map -> odom -> base_footprint -> base_link -> livox_frame -> imu_link

    说明:
      GLIM 的 odom 原点是“启动瞬间的 IMU 位姿”，所以开机时 base_footprint 并不在 (0,0,0)，
      而是位于 (+0.134, +0.2524, -0.6295)（由 URDF 外参反推）。这是一个恒定偏移，不影响相对运动与精度评估。
      map 与 odom 在启动时完全重合，只在全局优化/回环时才出现修正量。

# 精度评估

    【前提】所有脚本都要先 source /opt/ros/humble/setup.bash 和 source install/setup.bash，
    并且 SLAM 已经在跑（GLIM 只在有订阅者时才发布 odom）。测前先静置 5~10 s 等初始化收敛。

    # ① 快速看一眼（静止时跑）：输出均值 + 窗口内抖动(std，不是漂移)
    #    参数顺序是 <话题> <帧数>，不要只写帧数
    python3 avg_pose.py /glim_ros/odom 500        # 500 帧 @10Hz ≈ 50 s

    # ② 静态漂移（推荐）：录 bag，再离线统计漂移速度/首尾差
    ros2 bag record -o /tmp/static_glim /glim_ros/odom     # 静置 3~5 分钟，Ctrl+C 结束
    python3 compare_odom_bags.py /tmp/static_glim                        # 单看一个
    python3 compare_odom_bags.py A=/tmp/static_glim B=/tmp/static_pointlio  # 和 point_lio 对比
    #     可选：--skip 5 跳过开头初始化；--duration 120 统一截成相同长度（对比时才公平）

    # ③ 位姿稳定性（静止）：-n 采样数，波动过大时会警告
    python3 avg_tf.py --parent map --child base_link -n 200    # 车在 map 里的平均位姿
    python3 avg_tf.py --source odom --topic /glim_ros/odom -n 200

    # ④ 闭环/轨迹误差（离线）：Ctrl+C 结束后用 dump 里的 TUM 轨迹
    evo_traj tum /tmp/dump/traj_lidar.txt -p --plot_mode=xy
    #     有真值时再加：--ref=gt.txt --align

    【怎么读】
      逐帧抖动   —— 高频抖动，最接近 RViz 里肉眼看到的“晃不晃”
      漂移速度 / 首尾均值差 —— 慢漂移，静止越久越明显（这才是“精度”）
      去趋势后标准差 —— 去掉线性漂移后剩下的波动
      注意：/glim_ros/odom 的均值约 (0.01, 0.02, -0.045)，不是 0，属正常（=开机位姿）

# 雷达数据格式说明

    params.yaml 中 livox_ros_driver2 的 xfer_format 已改为 0（PointCloud2 / PointXYZRTL），
    其中 timestamp 为 FLOAT64 绝对纳秒，GLIM 按 perpoint_time_scale=1e-9 解析。
    如果重装过驱动或改回 xfer_format: 1（CustomMsg），GLIM 将收不到点云。

# 常见问题

    1) 日志刷 "Can not get index, the livox lidar type:8, handle:xxxx" 且没有点云
       → mid360_user_config.json 里的 "ip" 与实机雷达 IP 不一致（驱动会走兜底发现流程，
         约 30~40 秒后才连上，期间点云全部丢弃）。改成实际 IP 即可，例如 192.168.1.193。
       校验命令：ros2 topic hz /livox/lidar  （正常约 10 Hz）

    2) 出现两套 livox_ros_driver2 / robot_state_publisher / 两个 RViz 窗口
       → rc_r2_bringup_launch.py 自己已启动驱动与 robot_state_publisher，
         它会以 start_livox:=false、start_robot_description:=false 传给 slam_launch；
         单独跑 slam_launch.py 时这两个开关默认 true。两边不要同时为 true，
         否则两份驱动会抢同一台雷达（表现为无点云 + 上面那条报错刷屏）。

    3) 控制器刷 "map passed to lookupTransform target_frame does not exist"
       → GLIM 还没产出第一帧里程计（等点云+IMU 起来后自动消失），不影响运行。