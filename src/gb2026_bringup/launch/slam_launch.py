import json
import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,GroupAction,SetEnvironmentVariable,IncludeLaunchDescription,LogInfo,OpaqueFunction
from launch.substitutions import LaunchConfiguration,PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node,LoadComposableNodes,PushRosNamespace
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml
from launch.conditions import IfCondition 
from launch_ros.descriptions import ComposableNode, ParameterFile


def generate_launch_description():
    # Getting directories and launch-files
    bringup_dir = get_package_share_directory("gb2026_bringup")

    robot_description_dir = get_package_share_directory("gb2026_robot_description")

    # livox_dir = get_package_share_directory("livox_ros_driver2")

    # Input parameters declaration
    namespace = LaunchConfiguration("namespace")
    params_file = LaunchConfiguration("params_file")
    use_composition = LaunchConfiguration("use_composition")
    container_name = LaunchConfiguration("container_name")
    container_name_full = (namespace, "/", container_name)
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    slam_type = LaunchConfiguration("slam_type")
    glim_mode = LaunchConfiguration("glim_mode")
    start_livox = LaunchConfiguration("start_livox")
    start_robot_description = LaunchConfiguration("start_robot_description")

    
    # Create our own temporary YAML files that include substitutions
    param_substitutions = {"use_sim_time": use_sim_time}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )

    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value="", description="Top-level namespace"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(bringup_dir, "config", "params.yaml"),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Use composed bringup if True",
    )

    declare_container_name_cmd = DeclareLaunchArgument(
        "container_name",
        default_value="nav2_container",
        description="the name of container that nodes will load in if use composition",
    )


    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
    )

    declare_slam_type_cmd = DeclareLaunchArgument(
        "slam_type",
        default_value="glim",
        description="SLAM 类型: glim (默认) | none (只启动雷达驱动与机器人模型)",
    )

    declare_glim_mode_cmd = DeclareLaunchArgument(
        "glim_mode",
        default_value="gpu",
        description="GLIM 预设: gpu (GPU 里程计+子图+全局优化) | cpu (全 CPU) | odom (纯里程计)",
    )

    declare_start_livox_cmd = DeclareLaunchArgument(
        "start_livox",
        default_value="true",
        description="是否启动 livox_ros_driver2（rc_r2_bringup_launch 已自带驱动时置 false，避免重复启动）",
    )

    declare_start_robot_description_cmd = DeclareLaunchArgument(
        "start_robot_description",
        default_value="true",
        description="是否启动 robot_description（robot_state_publisher/joint_state_publisher/RViz）（rc_r2 已自带时置 false）",
    )

    # start_livox_cmd = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(os.path.join(livox_dir, 'launch', 'msg_MID360_launch.py'))
    # )

    start_livox_ros_driver2_node = Node(
        condition=IfCondition(start_livox),
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_ros_driver2",
        output="screen",
        namespace=namespace,
        parameters=[configured_params],
    )

    # GLIM 配置目录: <gb2026_bringup share>/config/glim/mid360_<glim_mode>
    # GLIM 的 config_path 必须是绝对路径, 否则会被解析到 glim 包自己的 share 目录
    glim_config_path = PythonExpression(
        ["'", os.path.join(bringup_dir, "config", "glim", "mid360_"), "' + '", glim_mode, "'"]
    )

    # def check_glim_config(context):
    #     """启动时把 GLIM 真正读到的配置目录和几个关键值打出来，防止“改了配置没生效”。"""
    #     if LaunchConfiguration("slam_type").perform(context) != "glim":
    #         return []

    #     mode = LaunchConfiguration("glim_mode").perform(context)
    #     config_dir = os.path.join(bringup_dir, "config", "glim", "mid360_" + mode)
    #     header = "[glim-check] pkg_share=%s  config_dir=%s" % (bringup_dir, config_dir)
    #     if not os.path.isdir(config_dir):
    #         raise RuntimeError(
    #             "%s\nGLIM 配置目录不存在。多半是 ros2 解析到了别的工作区的 gb2026_bringup；"
    #             "先在终端确认 `ros2 pkg prefix gb2026_bringup` 指向当前工作区，再 source install/setup.bash。" % header
    #         )

    #     def load_json(path):
    #         with open(path, "r", encoding="utf-8") as f:
    #             return json.loads(re.sub(r"//[^\n]*", "", f.read()))

    #     try:
    #         mapping = load_json(os.path.join(config_dir, "config.json"))["global"]
    #         odm = load_json(os.path.join(config_dir, mapping["config_odometry"])).get("odometry_estimation", {})
    #         pre = load_json(os.path.join(config_dir, mapping["config_preprocess"])).get("preprocess", {})
    #         sub = load_json(os.path.join(config_dir, mapping["config_sub_mapping"])).get("sub_mapping", {})
    #         glo = load_json(os.path.join(config_dir, mapping["config_global_mapping"])).get("global_mapping", {})
    #     except Exception as e:
    #         return [LogInfo(msg="%s\n[glim-check] 读取配置失败: %s" % (header, e))]

    #     return [
    #         LogInfo(msg=header),
    #         LogInfo(msg="[glim-check] odom   voxel=%s max=%s dmin=%s dmax=%s levels=%s smoother_lag=%s full_conn=%s kf_max_overlap=%s"
    #                 % (odm.get("voxel_resolution"), odm.get("voxel_resolution_max"), odm.get("voxel_resolution_dmin"),
    #                    odm.get("voxel_resolution_dmax"), odm.get("voxelmap_levels"), odm.get("smoother_lag"),
    #                    odm.get("full_connection_window_size"), odm.get("keyframe_max_overlap"))),
    #         LogInfo(msg="[glim-check] preproc downsample=%s far=%s near=%s outlier_sigma=%s threads=%s"
    #                 % (pre.get("downsample_resolution"), pre.get("distance_far_thresh"), pre.get("distance_near_thresh"),
    #                    pre.get("outlier_std_mul_factor"), pre.get("num_threads"))),
    #         LogInfo(msg="[glim-check] submap kf_voxel=%s kf_levels=%s submap_downsample=%s max_kf_overlap=%s max_kf=%s"
    #                 % (sub.get("keyframe_voxel_resolution"), sub.get("keyframe_voxelmap_levels"),
    #                    sub.get("submap_downsample_resolution"), sub.get("max_keyframe_overlap"), sub.get("max_num_keyframes"))),
    #         LogInfo(msg="[glim-check] global submap_voxel=%s max=%s dmin=%s dmax=%s min_loop_overlap=%s"
    #                 % (glo.get("submap_voxel_resolution"), glo.get("submap_voxel_resolution_max"),
    #                    glo.get("submap_voxel_resolution_dmin"), glo.get("submap_voxel_resolution_dmax"),
    #                    glo.get("min_implicit_loop_overlap"))),
    #     ]

    glim_node_cmd = Node(
        condition=IfCondition(PythonExpression(["'", slam_type, "' == 'glim'"])),
        package="glim_ros",
        executable="glim_rosnode",
        name="glim_ros",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[
            {"config_path": glim_config_path},
            {"dump_on_unload": True},
        ],
        arguments=["--ros-args", "--log-level", log_level],
    )

    start_robot_description_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(robot_description_dir, 'launch', 'robot_description_launch.py')),
        condition=IfCondition(start_robot_description),
    )



    
    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_slam_type_cmd)
    ld.add_action(declare_glim_mode_cmd)
    ld.add_action(declare_start_livox_cmd)
    ld.add_action(declare_start_robot_description_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_container_name_cmd)

    # Check GLIM configuration and print key parameters to the log
    # ld.add_action(OpaqueFunction(function=check_glim_config))

    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(glim_node_cmd)
    ld.add_action(start_robot_description_cmd)

    return ld


