"""官方仿真（tianze-dev/robomini_sim）适配配置。

所有官方几何常量来自官方仓库 assets/models 与 ros2_ws/src/robomini_sim/geometry.py
（MIT License）；视觉/控制阈值是本项目按官方相机（1280x720@60Hz，HFOV 60°）设定的，
可通过 ROS 参数覆盖，便于在实车或不同渲染条件下整定。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Tuple


@dataclass
class CameraConfig:
    width: int = 1280
    height: int = 720
    # 官方 launcher/model.sdf: hfov=1.047198 rad -> fx = (1280/2)/tan(hfov/2) = 1108.51
    fx: float = 1108.513
    fy: float = 1108.513
    cx: float = 640.0
    cy: float = 360.0

    def K(self):
        import numpy as np
        return np.array([[self.fx, 0.0, self.cx],
                         [0.0, self.fy, self.cy],
                         [0.0, 0.0, 1.0]], dtype=np.float64)


@dataclass
class GeometryConfig:
    team: str = "blue"
    base_yaw_rad: float = 0.0
    axis: Tuple[float, float, float] = (0.0, -0.116, 0.928)
    target_radius_m: float = 0.35
    launcher_xy: Tuple[float, float] = (0.0, -2.07)
    # 俯仰轴世界高度：台面 0.31 + base->yaw 0.04 + yaw->pitch 0.145
    pitch_axis_z_m: float = 0.495
    # 靶板/灯条几何（官方 energy_rune model.sdf）
    plate_size_m: float = 0.195
    bar_ring_radius_m: float = 0.0475        # 4 条灯条中心到靶心距离（构成正方形半对角）
    bar_long_m: float = 0.041                # 灯条长边
    bar_width_m: float = 0.020               # 灯条短边
    bar_thickness_m: float = 0.010           # 灯条厚度
    # 灯条中心平面在靶板中心面前方 0.007 m（蓝方 -Y 方向），PnP 解出的是灯条平面中心
    bar_plane_offset_m: float = 0.007
    # 相机在 pitch_link 中的安装位置：前方 0.036 m、上方 0.075 m
    cam_forward_m: float = 0.036
    cam_up_m: float = 0.075
    # 枪口在 pitch_link 中：前方 0.095 m；出膛 spawn 再沿枪口方向 0.025 m
    muzzle_forward_m: float = 0.095
    muzzle_tip_offset_m: float = 0.025
    ball_speed_mps: float = 12.0
    gravity_mps2: float = 9.81
    # 命中判定：plate_diameter/2 + ball_radius = 0.0975 + 0.020
    hit_radius_m: float = 0.1175
    plate_thickness_m: float = 0.022
    yaw_limit_rad: float = math.pi / 2.0
    pitch_min_rad: float = math.radians(-10.0)
    pitch_max_rad: float = math.radians(45.0)

    @property
    def square_side_m(self) -> float:
        return self.bar_ring_radius_m * math.sqrt(2.0)

    @property
    def muzzle_z_m(self) -> float:
        return self.pitch_axis_z_m

    @property
    def target_plane_y(self) -> float:
        return float(self.axis[1])


@dataclass
class DetectorConfig:
    # HSV 颜色门限（OpenCV H:0~180, S/V:0~255）；灯条为高饱和自发光的蓝/红
    team: str = "blue"
    blue_hue_range: Tuple[int, int] = (98, 132)
    red_hue_ranges: Tuple[Tuple[int, int], ...] = ((0, 9), (170, 180))
    hsv_s_min: int = 110
    hsv_v_min: int = 90
    min_area_px: float = 26.0
    max_area_px: float = 6000.0
    min_long_px: float = 9.0
    min_short_px: float = 3.5
    aspect_min: float = 1.25
    aspect_max: float = 4.6
    min_fill: float = 0.52
    min_solidity: float = 0.78
    # 同靶两条/四条灯条中心距阈值：约 2.3 倍灯条长边；用 3.6 倍可容忍透视缩短
    cluster_dist_factor: float = 3.6
    cluster_max_px: float = 160.0
    morph_kernel: int = 3
    min_confidence: float = 0.42
    # 单帧内最多候选数（防止误检导致大量 PnP）
    max_candidates: int = 6
    # 主阈值无待激活目标时的鲁棒回退（Gazebo 光照/曝光/色调映射与离线渲染不同）
    adaptive_fallback: bool = True
    fallback_s_min: int = 62
    fallback_v_min: int = 55
    fallback_min_area_px: float = 16.0
    fallback_min_fill: float = 0.40
    fallback_min_solidity: float = 0.62
    fallback_aspect_min: float = 1.10
    fallback_aspect_max: float = 5.50
    fallback_min_confidence: float = 0.34

    @property
    def is_blue(self) -> bool:
        return self.team == "blue"


@dataclass
class ControlConfig:
    # 状态机/确认
    lock_frames: int = 2              # 连续 N 帧看到同一待激活靶才跟踪
    lock_gate_px: float = 45.0        # （保留）候选中心像素门限
    lock_gate_world_m: float = 0.12   # 相邻帧候选靶心世界坐标一致性门限（含 PnP 深度误差余量）
    switch_gate_world_m: float = 0.18 # AIM 中世界坐标跳开超过此值视为换靶（五靶间距约 0.41 m）
    max_reproj_px: float = 2.5
    lost_timeout_s: float = 0.30
    # ω 估计
    omega_window_s: float = 0.26
    omega_min_samples: int = 3
    omega_min_span_s: float = 0.085
    omega_ema_alpha: float = 0.55
    omega_zero_deadband: float = 0.055   # rad/s；低于此认为固定靶（观测噪声量级）
    history_jump_rad: float = 0.14       # 待激活靶切换造成的极角跳变门限
    history_gap_s: float = 0.30
    # 在线角运动模型（使用 5 靶 72° 等角对称做跨换靶相位连续跟踪）
    motion_window_s: float = 1.35
    motion_linear_window_s: float = 0.36
    motion_quad_window_s: float = 0.58
    motion_holdout_s: float = 0.095
    motion_min_samples: int = 4
    motion_min_span_s: float = 0.12
    motion_max_rmse_rad: float = 0.045
    motion_max_gap_s: float = 0.35
    # 图像采样到开火指令生效的链路时延（可配置；节点会再用 header.stamp 实测补偿）
    fire_latency_s: float = 0.012
    max_processing_latency_s: float = 0.20
    # 预测与瞄准
    lead_iters: int = 4
    ff_smooth_alpha: float = 0.5
    max_ff_yaw: float = 2.6
    max_ff_pitch: float = 2.0
    # 开火
    # 0.014 rad ≈ 0.80°，在 1.9 m 距离处弹着偏差约 27 mm，远小于 117.5 mm 命中半径；
    # 原 0.0065 rad 与 20 Hz 云台状态反馈分辨率叠加后过于苛刻，导致真实 Gazebo 下迟迟不满足开火条件。
    aim_tol_rad: float = 0.014
    settle_frames: int = 2
    verify_timeout_s: float = 0.42       # 弹丸在飞 0.17 s + 裁判回执余量
    cooldown_s: float = 0.32             # 距上次开火最短间隔
    max_shots: int = 0                   # 0 = 不限制（安全阀）
    # 初始指向：轴心
    initial_hold: bool = True


@dataclass
class OfficialConfig:
    camera: CameraConfig = field(default_factory=CameraConfig)
    geometry: GeometryConfig = field(default_factory=GeometryConfig)
    detector: DetectorConfig = field(default_factory=DetectorConfig)
    control: ControlConfig = field(default_factory=ControlConfig)
    debug_dir: str = ""

    @classmethod
    def for_team(cls, team: str = "blue", **overrides) -> "OfficialConfig":
        team = str(team).lower()
        if team not in ("blue", "red"):
            raise ValueError(f"team must be blue/red, got {team!r}")
        if team == "blue":
            geo = GeometryConfig(team="blue", base_yaw_rad=0.0,
                                 axis=(0.0, -0.116, 0.928), launcher_xy=(0.0, -2.07))
        else:
            geo = GeometryConfig(team="red", base_yaw_rad=math.pi,
                                 axis=(0.0, 0.116, 0.928), launcher_xy=(0.0, 2.07))
        cfg = cls(geometry=geo, detector=DetectorConfig(team=team))
        for k, v in overrides.items():
            if hasattr(cfg, k):
                setattr(cfg, k, v)
            elif hasattr(cfg.control, k):
                setattr(cfg.control, k, v)
            elif hasattr(cfg.detector, k):
                setattr(cfg.detector, k, v)
            elif hasattr(cfg.camera, k):
                setattr(cfg.camera, k, v)
            else:
                raise AttributeError(f"unknown config field {k!r}")
        return cfg
