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
from launch_ros.parameter_descriptions import ParameterValue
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
        DeclareLaunchArgument("video_fps", default_value="30.0", description="录像回放帧率（每个处理帧写入，按该帧率回放）"),
        DeclareLaunchArgument("viewer_stride", default_value="2", description="查看节点隔 N 帧处理一次（2 = 30 Hz，1 = 逐帧 60 Hz）"),
        DeclareLaunchArgument("snapshot_dir", default_value="", description="查看节点周期截图与位姿 JSON 目录"),
        DeclareLaunchArgument("snapshot_interval_s", default_value="2.0", description="截图最小间隔秒数"),
        DeclareLaunchArgument("save_json", default_value="", description="持续覆盖写入最新检测/位姿 JSON 的路径"),
        DeclareLaunchArgument("max_frames", default_value="0", description="查看节点处理 N 帧后退出（0 不限，录素材用）"),
        DeclareLaunchArgument("debug_dir", default_value="", description="自瞄节点调试图与开火 JSON 目录"),
        DeclareLaunchArgument("debug_stride", default_value="3", description="调试图每 N 帧存一张"),
        DeclareLaunchArgument("aim_tol_rad", default_value="0.014", description="允许开火的瞄准误差（rad，默认约 0.80°）"),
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
        DeclareLaunchArgument("stale_frame_s", default_value="0.12", description="丢弃过期图像帧的仿真时间阈值（s）"),
        DeclareLaunchArgument("trace_path", default_value="", description="逐帧调试轨迹 JSONL 路径（空则不写）"),
    ]

    use_sim = LaunchConfiguration("use_sim_time")
    side = LaunchConfiguration("side")

    def _num(name: str, value_type: type):
        """Typed numeric parameter; accepts e.g. video_fps:=10 or video_fps:=10.0."""
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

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
        "d_s_min": _num("d_s_min", int),
        "d_v_min": _num("d_v_min", int),
        "d_min_confidence": _num("d_min_confidence", float),
        "d_min_fill": _num("d_min_fill", float),
        "d_aspect_min": _num("d_aspect_min", float),
        "d_aspect_max": _num("d_aspect_max", float),
        "adaptive_fallback": ParameterValue(
            LaunchConfiguration("adaptive_fallback"), value_type=bool),
    }

    aim_node = Node(
        package="robomini_aim",
        executable="aim_node",
        name="robomini_aim_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("run_aim")),
        parameters=[{
            **common_params,
            "aim_tol_rad": _num("aim_tol_rad", float),
            "omega_zero_deadband": _num("omega_zero_deadband", float),
            "fire_latency_s": _num("fire_latency_s", float),
            "max_shots": _num("max_shots", int),
            "debug_dir": LaunchConfiguration("debug_dir"),
            "debug_stride": _num("debug_stride", int),
            "stale_frame_s": _num("stale_frame_s", float),
            "trace_path": LaunchConfiguration("trace_path"),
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
            "headless": ParameterValue(
                LaunchConfiguration("viewer_headless"), value_type=bool),
            "window_scale": _num("viewer_window_scale", float),
            "process_stride": _num("viewer_stride", int),
            "output_video": LaunchConfiguration("output_video"),
            "video_fps": _num("video_fps", float),
            "snapshot_dir": LaunchConfiguration("snapshot_dir"),
            "snapshot_interval_s": _num("snapshot_interval_s", float),
            "save_json": LaunchConfiguration("save_json"),
            "max_frames": _num("max_frames", int),
        }],
    )

    return LaunchDescription(args + [sim_include, aim_node, viewer_node])

