"""任务 1~3 的官方几何静态场景辅助：统一用官方 robomini_sim 的相机/靶面/灯条模型。

被顶层 scripts/task1_detect_image.py、task3_pose.py、task2_camera_live.py 使用；
所有几何与检测逻辑来自 official_sim/ros2_ws/src/robomini_aim，不另行维护第二套参数。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Iterable, Tuple

import cv2
import numpy as np

OFFICIAL_DIR = Path(__file__).resolve().parents[1]
ROOT = OFFICIAL_DIR.parent
for p in (OFFICIAL_DIR / "scripts", OFFICIAL_DIR / "ros2_ws" / "src" / "robomini_aim"):
    sp = str(p)
    if sp not in sys.path:
        sys.path.insert(0, sp)

import offline_mock_sim as mock  # noqa: E402
from robomini_aim.config import OfficialConfig  # noqa: E402
from robomini_aim.geometry import (  # noqa: E402
    target_angle,
    target_center,
    yaw_from_delta,
)


def imread(path) -> np.ndarray:
    p = Path(path)
    data = np.fromfile(str(p), dtype=np.uint8)
    img = cv2.imdecode(data, cv2.IMREAD_COLOR)
    if img is None:
        raise FileNotFoundError(f"无法读取图像: {p}")
    return img


def imwrite(path, img: np.ndarray) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    ext = p.suffix.lower() or ".png"
    ok, buf = cv2.imencode(ext, img)
    if not ok:
        raise RuntimeError(f"无法编码图像: {p}")
    buf.tofile(str(p))


def axis_center_pitch(geom) -> float:
    """云台指向机关轴心时的 pitch（此时 5 个靶位均在 60°×35° 视场内）。"""
    return math.atan2(float(geom.axis[2]) - geom.pitch_axis_z_m,
                      abs(float(geom.axis[1]) - float(geom.launcher_xy[1])))


def look_at_angles(geom, P_world) -> Tuple[float, float]:
    """由 pitch 轴原点指向世界点 P 的接口 yaw/pitch（rad）。"""
    P = np.asarray(P_world, dtype=np.float64)
    dx = float(P[0] - geom.launcher_xy[0])
    dy = float(P[1] - geom.launcher_xy[1])
    dz = float(P[2] - geom.pitch_axis_z_m)
    yaw = yaw_from_delta(geom, dx, dy)
    pitch = math.atan2(dz, math.hypot(dx, dy))
    return float(yaw), float(pitch)


def scene_target_center(geom, idx: int, hub_angle: float) -> np.ndarray:
    return target_center(geom, target_angle(geom, int(idx), float(hub_angle)))


def configure_sim(sim, cfg: OfficialConfig, pending: int = 1,
                  activated: Iterable[int] = (), hub_angle: float = 0.0,
                  yaw: float = 0.0, pitch: float | None = None,
                  mode: str | None = None) -> None:
    """就地配置一帧静态场景（不推进物理/不重建噪声库）。"""
    if mode is not None:
        sim.stage_idx = int(mock.MODES.index(mode)) if mode in mock.MODES else 0
        sim.mode = str(mode)
    sim.hub_angle = float(hub_angle)
    sim.hub_speed = 0.0
    sim.yaw = float(yaw)
    sim.pitch = float(axis_center_pitch(cfg.geometry) if pitch is None else pitch)
    states = [mock.STAGE_OFF] * 5
    states[int(pending)] = mock.STAGE_PENDING
    for i in activated:
        if int(i) != int(pending):
            states[int(i)] = mock.STAGE_ACTIVE
    sim.target_states = states
    sim.pending = int(pending)
    sim.pending_since = 0.0


def make_static_sim(team: str = "blue", pending: int = 1,
                    activated: Iterable[int] = (), hub_angle: float = 0.0,
                    yaw: float = 0.0, pitch: float | None = None,
                    mode: str = "fixed", seed: int = 7,
                    cfg: OfficialConfig | None = None):
    """构造一帧静态官方场景（不推进物理）：返回 (cfg, MockRuneSim)。"""
    cfg = cfg or OfficialConfig.for_team(team)
    sim = mock.MockRuneSim(cfg, seed=seed)
    configure_sim(sim, cfg, pending=pending, activated=activated,
                  hub_angle=hub_angle, yaw=yaw, pitch=pitch, mode=mode)
    return cfg, sim
