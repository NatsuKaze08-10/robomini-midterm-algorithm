"""图像消息转换与时间戳工具（不依赖 rclpy，可在离线环境单测）。"""
from __future__ import annotations

from typing import Optional

import cv2
import numpy as np


def stamp_to_sec(stamp) -> float:
    """把 builtin_interfaces/Time 转成秒；异常或缺失返回 0.0。"""
    try:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9
    except Exception:  # noqa: BLE001
        return 0.0


def image_msg_to_bgr(msg) -> Optional[np.ndarray]:
    """把 sensor_msgs/Image 转成 BGR 数组，支持 RGB/BGR/RGBA/BGRA/Mono/Bayer8。"""
    h, w = int(msg.height), int(msg.width)
    if h <= 0 or w <= 0 or not msg.data:
        return None
    enc = str(msg.encoding).lower()
    step = int(msg.step) if msg.step else w * 3
    # 直接零拷贝读取消息缓冲区；msg.data 本身支持缓冲协议，避免每帧额外复制 2.7 MB
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    try:
        if enc in ("rgb8", "bgr8"):
            rows = raw.reshape(h, step)[:, : w * 3].reshape(h, w, 3)
            return cv2.cvtColor(rows, cv2.COLOR_RGB2BGR) if enc == "rgb8" else rows.copy()
        if enc in ("rgba8", "bgra8"):
            rows = raw.reshape(h, step)[:, : w * 4].reshape(h, w, 4)
            code = cv2.COLOR_RGBA2BGR if enc == "rgba8" else cv2.COLOR_BGRA2BGR
            return cv2.cvtColor(rows, code)
        if enc in ("mono8", "8uc1"):
            rows = raw.reshape(h, step)[:, :w].reshape(h, w)
            return cv2.cvtColor(rows, cv2.COLOR_GRAY2BGR)
        if enc in ("bayer_rggb8", "bayer_bggr8", "bayer_gbrg8", "bayer_grbg8"):
            rows = raw.reshape(h, w)
            code = {
                "bayer_rggb8": cv2.COLOR_BayerRG2BGR,
                "bayer_bggr8": cv2.COLOR_BayerBG2BGR,
                "bayer_gbrg8": cv2.COLOR_BayerGB2BGR,
                "bayer_grbg8": cv2.COLOR_BayerGR2BGR,
            }[enc]
            return cv2.cvtColor(rows, code)
    except Exception:  # noqa: BLE001
        return None
    return None


__all__ = ["stamp_to_sec", "image_msg_to_bgr"]
