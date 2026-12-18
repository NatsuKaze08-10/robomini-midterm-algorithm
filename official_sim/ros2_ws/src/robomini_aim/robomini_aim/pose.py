"""待激活靶位姿解算：4 条灯条中心（正方形四角）PnP -> 靶心世界坐标。

官方模型 4 条灯条中心构成以靶心为中心、边长 a = 0.0475*sqrt(2) = 0.067175 m 的
正方形（内/外径向与两切向灯条位于对角线上）。图像上按极角环绕次序取 4 点与正方形
四角对应做 IPPE + LM；正方形具有 D4 对称性，任意循环对应解出的靶心平移一致，
所以无需判别灯条角色，直接取 tvec 作为靶心在相机光学系下的坐标。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from .config import GeometryConfig
from .detector import TargetDetection
from .geometry import camera_pose_world, camera_to_world, polar_from_world


@dataclass
class TargetPose:
    ok: bool
    t_cam: Optional[np.ndarray] = None
    center_world: Optional[np.ndarray] = None
    theta: float = 0.0
    radius_m: float = 0.0
    reproj_px: float = float("inf")
    reason: str = ""
    rvec: Optional[np.ndarray] = None
    R_cam: Optional[np.ndarray] = None


def _square_object_points(side_m: float) -> np.ndarray:
    h = 0.5 * side_m
    return np.array(
        [[-h, -h, 0.0], [h, -h, 0.0], [h, h, 0.0], [-h, h, 0.0]],
        dtype=np.float64,
    )


def solve_target_pose(
    det: TargetDetection,
    K: np.ndarray,
    geom: GeometryConfig,
    yaw: float,
    pitch: float,
    max_reproj_px: float = 2.5,
) -> TargetPose:
    """由待激活检出（4 灯条）解算靶心像素 -> 相机系 -> 世界系。"""
    if det.state != "standby" or det.corners is None or len(det.corners) != 4:
        return TargetPose(ok=False, reason="not_standby_or_no_corners")
    img = np.asarray(det.corners, dtype=np.float64).reshape(-1, 2).astype(np.float64)
    obj = _square_object_points(geom.square_side_m)
    try:
        retval, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            obj, img, K, None, flags=cv2.SOLVEPNP_IPPE
        )
    except cv2.error as exc:
        return TargetPose(ok=False, reason=f"ippe_error:{exc}")
    if not retval or not rvecs:
        return TargetPose(ok=False, reason="ippe_no_solution")

    # IPPE 对平面目标会给出两组镜像解；仅按重投影误差选会在透视较强时
    # 选中深度/法向错误的解。加入机构几何先验（靶心位于 y=axis.y、
    # 半径 0.35 m、靶面法向接近世界 Y 轴）共同判别，再由 LM 精化。
    R_wc, _ = camera_pose_world(geom, yaw, pitch)
    front = -1.0 if geom.team == "blue" else 1.0
    axis = np.asarray(geom.axis, dtype=np.float64)
    candidates = []
    for rvec, tvec in zip(rvecs, tvecs):
        t = np.asarray(tvec, dtype=np.float64).reshape(3)
        if t[2] <= 0.05 or not np.all(np.isfinite(t)):
            continue
        rv = np.asarray(rvec, dtype=np.float64).reshape(3)
        proj0, _ = cv2.projectPoints(obj, rv, t, K, None)
        err0 = float(np.sqrt(np.mean(np.sum((proj0.reshape(-1, 2) - img) ** 2, axis=1))))
        try:
            rv_lm, t_lm = cv2.solvePnPRefineLM(obj, img, K, None, rv.copy(), t.copy())
            proj_lm, _ = cv2.projectPoints(obj, rv_lm, t_lm, K, None)
            err_lm = float(np.sqrt(np.mean(np.sum((proj_lm.reshape(-1, 2) - img) ** 2, axis=1))))
            if np.isfinite(err_lm) and err_lm <= max(err0 * 1.5 + 0.05, 0.5):
                rv, t = np.asarray(rv_lm, dtype=np.float64).reshape(3), np.asarray(t_lm, dtype=np.float64).reshape(3)
        except cv2.error:
            pass
        if t[2] <= 0.05 or not np.all(np.isfinite(t)):
            continue
        proj2, _ = cv2.projectPoints(obj, rv, t, K, None)
        err2 = float(np.sqrt(np.mean(np.sum((proj2.reshape(-1, 2) - img) ** 2, axis=1))))
        if not np.isfinite(err2):
            continue
        c_world = camera_to_world(geom, yaw, pitch, t)
        c_world = c_world - np.array([0.0, front * geom.bar_plane_offset_m, 0.0])
        plane_err = abs(float(c_world[1] - axis[1]))
        radius_err = abs(math.hypot(float(c_world[0] - axis[0]),
                                    float(c_world[2] - axis[2])) - geom.target_radius_m)
        R_cam = cv2.Rodrigues(rv.reshape(3, 1))[0]
        normal_world = R_wc @ R_cam[:, 2]
        normal_err = 1.0 - abs(float(normal_world[1]))
        cost = err2 + 35.0 * plane_err + 20.0 * radius_err + 12.0 * normal_err
        candidates.append((cost, err2, rv, t))
    if not candidates:
        return TargetPose(ok=False, reason="no_positive_depth")

    _cost, err, rvec, tvec = min(candidates, key=lambda c: c[0])
    t_cam = np.asarray(tvec, dtype=np.float64).reshape(3)
    if err > float(max_reproj_px):
        return TargetPose(ok=False, t_cam=t_cam, reproj_px=err, reason="reproj_too_large")
    center_world = camera_to_world(geom, yaw, pitch, t_cam)
    # 4 灯条中心位于靶板中心面前方 offset（朝相机一侧）；换算回靶板中心平面（y=axis.y）
    center_world = center_world - np.array([0.0, front * geom.bar_plane_offset_m, 0.0])
    theta, radius = polar_from_world(geom, center_world)
    rvec = np.asarray(rvec, dtype=np.float64).reshape(3)
    R_cam = cv2.Rodrigues(rvec.reshape(3, 1))[0]
    return TargetPose(
        ok=True,
        t_cam=t_cam,
        center_world=center_world,
        theta=float(theta),
        radius_m=float(radius),
        reproj_px=err,
        reason="ok",
        rvec=rvec,
        R_cam=R_cam,
    )
