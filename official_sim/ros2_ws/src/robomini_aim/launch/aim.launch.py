"""一键启动 robomini_aim：可选带起官方 robomini_sim 仿真 + 自瞄节点 + 实时查看节点。

常用：
  ros2 launch robomini_aim aim.launch.py                        # 默认蓝方、带起官方仿真、auto 模式、无头查看
  ros2 launch robomini_aim aim.launch.py gui:=true              # 打开 Gazebo 界面
  ros2 launch robomini_aim aim.launch.py viewer_headless:=false # 打开 OpenCV 实时画面窗口
  ros2 launch robomini_aim aim.launch.py launch_sim:=false      # 仿真已在别处启动，只起算法与查看
  ros2 launch robomini_aim aim.launch.py side:=red
  ros2 launch robomini_aim aim.launch.py run_viewer:=false      # 只跑自瞄控制节点
"""
from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [
        DeclareLaunchArgument("side", default_value="blue", description="蓝/红方：blue / red"),
        DeclareLaunchArgument("launch_sim", default_value="true", description="是否同时启动官方 robomini_sim"),
        DeclareLaunchArgument("gui", default_value="false", description="Gazebo 是否打开界面（传递给 sim.launch.py）"),
        DeclareLaunchArgument("render_backend", default_value="auto", description="Gazebo 渲染后端 auto/gpu/cpu（传递给 sim.launch.py）"),
        DeclareLaunchArgument("control_mode", default_value="auto", description="官方计分模式：auto / manual"),
        DeclareLaunchArgument("ammo_mode", default_value="unlimited", description="官方弹药模式：unlimited / counting"),
        DeclareLaunchArgument("auto_advance", default_value="true", description="四阶段完成后自动进入下一阶段"),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="使用 Gazebo /clock 仿真时间"),
        DeclareLaunchArgument("run_aim", default_value="true", description="启动 /vision_to_gimbal 自瞄控制节点"),
        DeclareLaunchArgument("run_viewer", default_value="true", description="启动实时相机标注/位姿查看节点"),
        DeclareLaunchArgument("viewer_headless", default_value="true", description="查看节点不弹窗（仅录像/截图）"),
        DeclareLaunchArgument("viewer_window_scale", default_value="0.75", description="查看窗口缩放"),
        DeclareLaunchArgument("output_video", default_value="", description="查看节点录制 mp4 路径（空则不录）"),
        DeclareLaunchArgument("video_fps", default_value="30.0", description="录像帧率（对 60 Hz 相机抽帧）"),
        DeclareLaunchArgument("viewer_stride", default_value="2", description="查看节点隔 N 帧处理一次（2 = 30 Hz，1 = 逐帧 60 Hz）"),
        DeclareLaunchArgument("snapshot_dir", default_value="", description="查看节点周期截图与位姿 JSON 目录"),
        DeclareLaunchArgument("snapshot_interval_s", default_value="2.0", description="截图最小间隔秒数"),
        DeclareLaunchArgument("save_json", default_value="", description="持续覆盖写入最新检测/位姿 JSON 的路径"),
        DeclareLaunchArgument("max_frames", default_value="0", description="查看节点处理 N 帧后退出（0 不限，录素材用）"),
        DeclareLaunchArgument("debug_dir", default_value="", description="自瞄节点调试图与开火 JSON 目录"),
        DeclareLaunchArgument("debug_stride", default_value="3", description="调试图每 N 帧存一张"),
        DeclareLaunchArgument("aim_tol_rad", default_value="0.0065", description="允许开火的瞄准误差（rad）"),
        DeclareLaunchArgument("omega_zero_deadband", default_value="0.055", description="角速度死区（rad/s）"),
        DeclareLaunchArgument("fire_latency_s", default_value="0.012", description="指令到发射的附加时延补偿（s）"),
        DeclareLaunchArgument("d_s_min", default_value="110", description="检测 HSV 饱和度下限"),
        DeclareLaunchArgument("d_v_min", default_value="90", description="检测 HSV 明度下限"),
        DeclareLaunchArgument("d_min_confidence", default_value="0.42", description="检测置信度下限"),
        DeclareLaunchArgument("d_min_fill", default_value="0.52", description="灯条矩形填充率下限"),
        DeclareLaunchArgument("d_aspect_min", default_value="1.25", description="灯条长宽比下限"),
        DeclareLaunchArgument("d_aspect_max", default_value="4.6", description="灯条长宽比上限"),
        DeclareLaunchArgument("adaptive_fallback", default_value="true", description="主阈值无待激活靶时启用鲁棒回退"),
        DeclareLaunchArgument("max_shots", default_value="0", description="总发弹上限（0 不限，冒烟测试用）"),
    ]

    use_sim = LaunchConfiguration("use_sim_time")
    side = LaunchConfiguration("side")

    sim_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("robomini_sim"), "launch", "sim.launch.py"])
        ),
        condition=IfCondition(LaunchConfiguration("launch_sim")),
        launch_arguments={
            "side": side,
            "gui": LaunchConfiguration("gui"),
            "render_backend": LaunchConfiguration("render_backend"),
            "control_mode": LaunchConfiguration("control_mode"),
            "ammo_mode": LaunchConfiguration("ammo_mode"),
            "auto_advance": LaunchConfiguration("auto_advance"),
        }.items(),
    )

    common_params = {
        "use_sim_time": use_sim,
        "side": side,
        "d_s_min": LaunchConfiguration("d_s_min"),
        "d_v_min": LaunchConfiguration("d_v_min"),
        "d_min_confidence": LaunchConfiguration("d_min_confidence"),
        "d_min_fill": LaunchConfiguration("d_min_fill"),
        "d_aspect_min": LaunchConfiguration("d_aspect_min"),
        "d_aspect_max": LaunchConfiguration("d_aspect_max"),
        "adaptive_fallback": LaunchConfiguration("adaptive_fallback"),
    }

    aim_node = Node(
        package="robomini_aim",
        executable="aim_node",
        name="robomini_aim_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("run_aim")),
        parameters=[{
            **common_params,
            "aim_tol_rad": LaunchConfiguration("aim_tol_rad"),
            "omega_zero_deadband": LaunchConfiguration("omega_zero_deadband"),
            "fire_latency_s": LaunchConfiguration("fire_latency_s"),
            "max_shots": LaunchConfiguration("max_shots"),
            "debug_dir": LaunchConfiguration("debug_dir"),
            "debug_stride": LaunchConfiguration("debug_stride"),
        }],
    )

    viewer_node = Node(
        package="robomini_aim",
        executable="camera_viewer",
        name="robomini_camera_viewer",
        output="screen",
        condition=IfCondition(LaunchConfiguration("run_viewer")),
        parameters=[{
            **common_params,
            "headless": LaunchConfiguration("viewer_headless"),
            "window_scale": LaunchConfiguration("viewer_window_scale"),
            "process_stride": LaunchConfiguration("viewer_stride"),
            "output_video": LaunchConfiguration("output_video"),
            "video_fps": LaunchConfiguration("video_fps"),
            "snapshot_dir": LaunchConfiguration("snapshot_dir"),
            "snapshot_interval_s": LaunchConfiguration("snapshot_interval_s"),
            "save_json": LaunchConfiguration("save_json"),
            "max_frames": LaunchConfiguration("max_frames"),
        }],
    )

    return LaunchDescription(args + [sim_include, aim_node, viewer_node])

