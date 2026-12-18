"""官方仿真节点调试标注（可选保存图像，不参与控制）。"""
from __future__ import annotations

import math
from typing import List, Optional

import cv2
import numpy as np

from .detector import STATE_STANDBY, TargetDetection
from .geometry import camera_pose_world, world_to_camera


def _put(img: np.ndarray, text: str, org, color, scale=0.55, thick=1) -> None:
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def draw_debug(
    frame_bgr: np.ndarray,
    detections: List[TargetDetection],
    controller_out,
    gimbal,
    K: np.ndarray,
    geom,
    hud: bool = True,
) -> np.ndarray:
    img = frame_bgr.copy()
    h, w = img.shape[:2]
    for det in detections:
        is_pending = det.state == STATE_STANDBY
        color = (80, 230, 80) if is_pending else (0, 190, 255)
        x, y, bw, bh = [int(round(v)) for v in det.bbox]
        cv2.rectangle(img, (x - 2, y - 2), (x + bw + 2, y + bh + 2), color, 2)
        for b in det.bars:
            cv2.polylines(img, [b.box.astype(np.int32)], True, (255, 255, 255), 1, cv2.LINE_AA)
        cx, cy = int(round(det.center[0])), int(round(det.center[1]))
        cv2.drawMarker(img, (cx, cy), color, cv2.MARKER_CROSS, 18, 2)
        label = f"{'PENDING' if is_pending else 'ACTIVE'} {det.confidence:.2f}"
        _put(img, label, (max(4, x - 2), max(14, y - 8)), color, 0.5, 1)

    dbg = getattr(controller_out, "debug", {}) or {}
    # 期望枪管指向在图像上的投影（相机内参已知，仅用于核对伺服误差）
    pose = dbg.get("pose") if dbg.get("pose_ok") else None
    if pose is not None and gimbal is not None:
        # 以当前云台姿态把预测点投回图像：用当前位姿近似显示目标自身像素位置
        cw = pose.get("center_world")
        if cw is not None:
            P = np.array(cw, dtype=np.float64)
            Pc = world_to_camera(geom, gimbal.yaw, gimbal.pitch, P)
            if Pc[2] > 0.05:
                u = int(round(K[0, 0] * Pc[0] / Pc[2] + K[0, 2]))
                v = int(round(K[1, 1] * Pc[1] / Pc[2] + K[1, 2]))
                if 0 <= u < w and 0 <= v < h:
                    cv2.circle(img, (u, v), 5, (0, 255, 255), 2, cv2.LINE_AA)

    if not hud:
        return img
    lines = [
        f"state={controller_out.state} shots={(getattr(controller_out, 'debug', {}) or {}).get('shots', 0)}",
    ]
    if dbg.get("omega_ready") is not None:
        lines.append(
            f"omega={dbg.get('omega', 0.0):+.3f} ready={dbg.get('omega_ready')} "
            f"aim_err={dbg.get('aim_err')}"
        )
    if gimbal is not None:
        lines.append(
            f"gimbal yaw={gimbal.yaw:+.3f} pitch={gimbal.pitch:+.3f} mode={controller_out.mode}"
        )
    x0, y0 = 16, 28
    for i, line in enumerate(lines):
        _put(img, line, (x0, y0 + i * 24), (255, 255, 255), 0.55, 1)
    return img
