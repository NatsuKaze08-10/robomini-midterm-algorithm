"""官方仿真坐标系、相机外参、弹道与提前量几何（纯 Python + NumPy，无 ROS 依赖）。

坐标系（与官方 robomini_sim/geometry.py 一致）
------------------------------------------------
* 世界系：X 向右、Y 向前（蓝方发射架指向靶面为 +Y）、Z 向上，右手系，单位 m。
* 蓝方发射架位于 (0, -2.07, 0.31)，初始朝向 +Y；红方位于 (0, +2.07, 0.31)，初始朝向 -Y。
* 能量机关靶心：p = axis + R*(cos(theta), 0, sin(theta))，
  蓝方 axis=(0,-0.116,0.928)，红方 axis=(0,+0.116,0.928)，R=0.35；
  theta_i(t) = theta0_i - mechanism_phase（theta0 见 BASE_ANGLES_DEG）。
* 云台 yaw：绕世界 +Z，逆时针（俯视）为正，零位沿本方初始朝向；
  pitch 抬头为正（绕 pitch_link +X 轴），范围 [-10°, +45°]。
* pitch 轴原点世界坐标 (0, launcher_y, 0.495)，R_world_pitch = Rz(base_yaw + yaw) @ Rx(pitch)。
* 相机固连 pitch_link：光心在 pitch_link 前 0.036 m、上 0.075 m；
  光轴沿 pitch_link +Y（即枪管零位方向），像素系为 OpenCV 光学系（x 右、y 下、z 前）。
* 靶灯条：4 条灯条中心位于以靶心为中心、半对角 0.0475 m 的正方形四角
  （内/外径向 2 条 + 两切向 2 条）；长边 0.041 m、短边 0.020 m。
  待激活：4 条全亮；已激活：仅 2 条切向灯亮。
"""
from __future__ import annotations

import math
from typing import Callable, Iterable, Optional, Tuple

import numpy as np

from .config import GeometryConfig

BASE_ANGLES_DEG = {
    "blue": (-121.504, -49.504, 22.496, 94.496, 166.496),
    "red": (-157.504, -85.504, -13.504, 58.496, 130.496),
}
BASE_ANGLES_RAD = {
    k: tuple(math.radians(v) for v in vs) for k, vs in BASE_ANGLES_DEG.items()
}

# pitch_link 系 -> 相机 OpenCV 光学系（列向量为光学三轴在 pitch_link 中的表示）
#   x_opt = +X_pl（右），y_opt = -Z_pl（下），z_opt = +Y_pl（前，沿光轴/枪管零位）
R_PL_OPT = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=np.float64,
)

_TWO_PI = 2.0 * math.pi


def wrap_pi(angle: float) -> float:
    """把角度归一化到 (-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def wrap_half_pi(angle: float) -> float:
    """把偏航角差归一化到 (-pi/2, pi/2]（云台 yaw 限位 ±90°，无整圈歧义）。"""
    while angle > math.pi:
        angle -= _TWO_PI
    while angle <= -math.pi:
        angle += _TWO_PI
    return angle


def Rz(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def Rx(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def R_world_pitch(geom: GeometryConfig, yaw: float, pitch: float) -> np.ndarray:
    """pitch_link 在 world 中的姿态（列 = 机体 X右/Y前/Z上 的 world 分量）。"""
    return Rz(geom.base_yaw_rad + float(yaw)) @ Rx(float(pitch))


def forward_xy(geom: GeometryConfig) -> Tuple[float, float]:
    """yaw=0 时枪管方向的水平分量（蓝 +Y，红 -Y）。"""
    a = geom.base_yaw_rad
    return (-math.sin(a), math.cos(a))


def yaw_from_delta(geom: GeometryConfig, dx: float, dy: float) -> float:
    """世界水平位移 -> 接口约定 yaw（rad）。"""
    fx, fy = forward_xy(geom)
    return math.atan2(fx * dy - fy * dx, fx * dx + fy * dy)


def pitch_axis_world(geom: GeometryConfig) -> np.ndarray:
    return np.array(
        [geom.launcher_xy[0], geom.launcher_xy[1], geom.pitch_axis_z_m],
        dtype=np.float64,
    )


def muzzle_position(geom: GeometryConfig, yaw: float, pitch: float) -> np.ndarray:
    """枪口（muzzle link）世界坐标。"""
    R = R_world_pitch(geom, yaw, pitch)
    off = np.array([0.0, geom.muzzle_forward_m, 0.0], dtype=np.float64)
    return pitch_axis_world(geom) + R @ off


def barrel_direction(geom: GeometryConfig, yaw: float, pitch: float) -> np.ndarray:
    R = R_world_pitch(geom, yaw, pitch)
    return R @ np.array([0.0, 1.0, 0.0], dtype=np.float64)


def spawn_position(geom: GeometryConfig, yaw: float, pitch: float) -> np.ndarray:
    """弹丸出膛位置：枪口沿枪管方向再前移 0.025 m。"""
    d = barrel_direction(geom, yaw, pitch)
    return muzzle_position(geom, yaw, pitch) + d * geom.muzzle_tip_offset_m


def camera_pose_world(
    geom: GeometryConfig, yaw: float, pitch: float
) -> Tuple[np.ndarray, np.ndarray]:
    """返回 (R_world_opt, P_cam_world)。R_world_opt 列 = 光学系 x右/y下/z前 在 world 中分量。"""
    R_pl = R_world_pitch(geom, yaw, pitch)
    P_pl = pitch_axis_world(geom)
    cam_offset_pl = np.array([0.0, geom.cam_forward_m, geom.cam_up_m], dtype=np.float64)
    P_cam = P_pl + R_pl @ cam_offset_pl
    R_world_opt = R_pl @ R_PL_OPT
    return R_world_opt, P_cam


def world_to_camera(
    geom: GeometryConfig, yaw: float, pitch: float, P_world: np.ndarray
) -> np.ndarray:
    R_wc, P_c = camera_pose_world(geom, yaw, pitch)
    return R_wc.T @ (np.asarray(P_world, dtype=np.float64) - P_c)


def camera_to_world(
    geom: GeometryConfig, yaw: float, pitch: float, P_cam: np.ndarray
) -> np.ndarray:
    R_wc, P_c = camera_pose_world(geom, yaw, pitch)
    return P_c + R_wc @ np.asarray(P_cam, dtype=np.float64)


def project_world(
    geom: GeometryConfig,
    yaw: float,
    pitch: float,
    P_world: np.ndarray,
    K: np.ndarray,
) -> Tuple[float, float, float]:
    """世界点 -> (u, v, depth_m)；depth<=0 表示在相机后方。"""
    P = world_to_camera(geom, yaw, pitch, np.asarray(P_world, dtype=np.float64))
    z = float(P[2])
    if z <= 1e-6:
        return float("nan"), float("nan"), z
    u = float(K[0, 0] * P[0] / z + K[0, 2])
    v = float(K[1, 1] * P[1] / z + K[1, 2])
    return u, v, z


def target_angle(geom: GeometryConfig, index: int, mechanism_phase: float) -> float:
    theta0 = BASE_ANGLES_RAD[geom.team][index]
    return wrap_pi(theta0 - float(mechanism_phase))


def target_center(geom: GeometryConfig, theta: float) -> np.ndarray:
    """由 X-Z 极角 theta 求靶心世界坐标。"""
    ax, ay, az = geom.axis
    return np.array(
        [ax + geom.target_radius_m * math.cos(theta), ay,
         az + geom.target_radius_m * math.sin(theta)],
        dtype=np.float64,
    )


def polar_from_world(geom: GeometryConfig, P_world: np.ndarray) -> Tuple[float, float]:
    """靶心世界坐标 -> (极角 theta, 到轴心距离 r)。"""
    ax, _, az = geom.axis
    dx = float(P_world[0]) - ax
    dz = float(P_world[2]) - az
    return math.atan2(dz, dx), math.hypot(dx, dz)


def bar_layout_world(
    geom: GeometryConfig, theta: float
) -> dict:
    """按极角 theta 给出 4 条灯条中心的相对布局（长轴方向与中心偏移）。

    返回 {"radial_inner": (center, long_dir), ...}，center 为相对靶心偏移，
    long_dir 为灯条长轴单位向量（均在 X-Z 平面，世界系）。
    """
    radial = np.array([math.cos(theta), 0.0, math.sin(theta)], dtype=np.float64)
    tangent = np.array([-math.sin(theta), 0.0, math.cos(theta)], dtype=np.float64)
    r = geom.bar_ring_radius_m
    return {
        "radial_inner": (-radial * r, radial),
        "radial_outer": (+radial * r, radial),
        "tangential_1": (-tangent * r, tangent),
        "tangential_2": (+tangent * r, tangent),
    }


# --------------------------------------------------------------------------- #
# 弹道（与官方 geometry.solve_ballistic / gz 插件物理一致：常重力、无空气阻力）
# --------------------------------------------------------------------------- #
def solve_ballistic(
    geom: GeometryConfig,
    muzzle: Iterable[float],
    target: Iterable[float],
    speed: float | None = None,
    gravity: float | None = None,
) -> Tuple[float, float]:
    """由发射点与目标点解算接口角 (yaw, pitch)，含重力下坠补偿。

    dz = d*tan(theta) - g*d^2/(2*v^2*cos^2(theta))，在 [pitch_min, pitch_max] 内二分。
    """
    speed = float(geom.ball_speed_mps if speed is None else speed)
    gravity = float(geom.gravity_mps2 if gravity is None else gravity)
    if speed <= 0.0:
        raise ValueError("speed must be positive")
    m = np.asarray(muzzle, dtype=np.float64)
    t = np.asarray(target, dtype=np.float64)
    dx, dy, dz = float(t[0] - m[0]), float(t[1] - m[1]), float(t[2] - m[2])
    d = math.hypot(dx, dy)
    yaw = yaw_from_delta(geom, dx, dy)
    if d < 1e-6:
        pitch = geom.pitch_max_rad if dz > 0 else geom.pitch_min_rad
        return yaw, pitch

    def err(theta: float) -> float:
        c = math.cos(theta)
        return d * math.tan(theta) - 0.5 * gravity * d * d / (speed * speed * c * c) - dz

    lo, hi = geom.pitch_min_rad, geom.pitch_max_rad
    if err(lo) > 0.0:
        return yaw, lo
    if err(hi) < 0.0:
        return yaw, hi
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if err(mid) < 0.0:
            lo = mid
        else:
            hi = mid
    return yaw, 0.5 * (lo + hi)


def flight_time_to_plane(
    geom: GeometryConfig,
    yaw: float,
    pitch: float,
    target_y: float,
    speed: float | None = None,
    spawn: np.ndarray | None = None,
) -> float:
    """弹丸沿枪管直线飞至 y=target_y 平面所需时间（s）。"""
    speed = float(geom.ball_speed_mps if speed is None else speed)
    sp = spawn_position(geom, yaw, pitch) if spawn is None else np.asarray(spawn, dtype=np.float64)
    d = barrel_direction(geom, yaw, pitch)
    vy = speed * d[1]
    if abs(vy) < 1e-9:
        return 1e6
    t = (float(target_y) - float(sp[1])) / vy
    return max(t, 0.0)


def solve_aim_to_point(
    geom: GeometryConfig,
    target_world: np.ndarray,
    speed: float | None = None,
    init_yaw: float = 0.0,
    init_pitch: float = 0.0,
) -> Tuple[float, float]:
    """求击中静止世界点的 yaw/pitch：计入枪口随云台转动的位置变化与出膛偏移。"""
    speed = float(geom.ball_speed_mps if speed is None else speed)
    yaw, pitch = float(init_yaw), float(init_pitch)
    target = np.asarray(target_world, dtype=np.float64)
    for _ in range(3):
        yaw, pitch = solve_ballistic(geom, spawn_position(geom, yaw, pitch), target, speed)
    return yaw, pitch


def predict_intercept(
    geom: GeometryConfig,
    theta: float,
    omega: float,
    radius: float,
    speed: float,
    init_yaw: float = 0.0,
    init_pitch: float = 0.0,
    lead_iters: int = 4,
    delta_angle_fn: Optional[Callable[[float], float]] = None,
    initial_delay_s: float = 0.0,
) -> Tuple[float, float, float, np.ndarray, np.ndarray]:
    """预测弹丸到达时刻的靶心位置并解算瞄准角。

    迭代：按当前瞄准角求枪口与出膛点 -> 求飞行时间 -> 预测靶心位置 -> 重解弹道。

    参数
    ----
    delta_angle_fn : 可选；给定总提前时间 ``h``（秒，从 ``theta`` 对应时刻起算，
        包含处理/指令时延与弹丸飞行时间），返回靶极角相对 ``theta`` 的增量。
        传入该函数时忽略匀速 ``omega``（用于大机关的非线性运动模型）。
    initial_delay_s : ``theta`` 采样时刻到实际开火时刻的估计时延。仅在
        使用匀速模型（``delta_angle_fn is None``）时生效。

    返回 (yaw, pitch, flight_time_s, P_pred, spawn)。
    """
    speed = float(speed)
    yaw, pitch = float(init_yaw), float(init_pitch)
    t_hit = 0.0
    P_pred = target_center(geom, theta)
    spawn = spawn_position(geom, yaw, pitch)
    for _ in range(max(1, int(lead_iters))):
        spawn = spawn_position(geom, yaw, pitch)
        if delta_angle_fn is not None:
            theta_pred = theta + float(delta_angle_fn(max(0.0, t_hit)))
        else:
            # 靶心按角速度 omega 匀速转动（含采样到开火时延）
            theta_pred = theta + omega * (float(initial_delay_s) + t_hit)
        P_pred = target_center(geom, theta_pred)
        yaw, pitch = solve_ballistic(geom, spawn, P_pred, speed)
        # 用该解算方向下的实际出膛位置重估飞行时间
        spawn = spawn_position(geom, yaw, pitch)
        t_hit = flight_time_to_plane(geom, yaw, pitch, geom.target_plane_y, speed, spawn)
        # 防止异常值（超时/负数）破坏迭代
        if not (0.0 < t_hit < 1.0):
            t_hit = 0.16
    if delta_angle_fn is not None:
        theta_pred = theta + float(delta_angle_fn(max(0.0, t_hit)))
    else:
        theta_pred = theta + omega * (float(initial_delay_s) + t_hit)
    P_pred = target_center(geom, theta_pred)
    return yaw, pitch, t_hit, P_pred, spawn
