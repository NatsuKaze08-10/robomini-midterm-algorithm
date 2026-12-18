"""实时查看节点用的轻量叠加绘制（只做可视化，不参与检测/解算）。

为降低 1280×720@60Hz 下的开销，形状用 OpenCV 绘制，中文标签/信息面板用
Pillow 生成小尺寸透明位图后做局部 alpha 混合；Pillow 不可用时自动退回
OpenCV 英文标签。
"""
from __future__ import annotations

import math
from functools import lru_cache
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

try:  # Pillow 仅用于中文文字渲染，缺失时仍可正常工作
    from PIL import Image, ImageDraw, ImageFont

    _HAS_PIL = True
except Exception:  # noqa: BLE001
    _HAS_PIL = False

RGB_WHITE = (255, 255, 255)
RGB_DIM = (188, 196, 210)
RGB_STANDBY = (72, 232, 142)
RGB_ACTIVATED = (255, 190, 64)
RGB_ACCENT = (96, 200, 255)
RGB_PANEL = (10, 13, 20)
RGB_GOOD = (120, 240, 160)
RGB_WARN = (255, 120, 110)

_CJK_FONT_CANDIDATES = [
    "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJKsc-Regular.otf",
    "C:/Windows/Fonts/msyh.ttc",
    "C:/Windows/Fonts/simhei.ttf",
]
_LATIN_FONT_CANDIDATES = [
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    "C:/Windows/Fonts/arial.ttf",
]


def has_cjk_font() -> bool:
    """当前系统是否有可用的中文字体（避免 Pillow 默认字体把中文画成方块）。"""
    import os
    return any(os.path.exists(p) for p in _CJK_FONT_CANDIDATES)


@lru_cache(maxsize=32)
def _font(size: int, bold: bool = False):
    if not _HAS_PIL:
        return None
    for p in _CJK_FONT_CANDIDATES + _LATIN_FONT_CANDIDATES:
        try:
            return ImageFont.truetype(p, int(size))
        except Exception:  # noqa: BLE001
            continue
    # 不退回 ImageFont.load_default(): 它不含中文字形而会画出方块，
    # 返回 None 让调用方走 OpenCV ASCII 回退路径更可靠。
    return None


def _rgb_bgr(rgb: Tuple[int, int, int]) -> Tuple[int, int, int]:
    return int(rgb[2]), int(rgb[1]), int(rgb[0])


def blend_bgra(frame: np.ndarray, chip: np.ndarray, x: int, y: int) -> None:
    """把 BGRA 小图 alpha 混合到 BGR 帧的 (x,y)。"""
    H, W = frame.shape[:2]
    h, w = chip.shape[:2]
    x0, y0 = max(0, int(x)), max(0, int(y))
    x1, y1 = min(W, int(x) + w), min(H, int(y) + h)
    if x0 >= x1 or y0 >= y1:
        return
    c = chip[y0 - int(y):y1 - int(y), x0 - int(x):x1 - int(x)]
    roi = frame[y0:y1, x0:x1].astype(np.float32)
    a = c[..., 3:4].astype(np.float32) / 255.0
    frame[y0:y1, x0:x1] = (roi * (1.0 - a) + c[..., :3].astype(np.float32) * a).astype(np.uint8)


@lru_cache(maxsize=512)
def _chip_bgra(text: str, size: int, fg_rgb: Tuple[int, int, int],
               bg_rgb: Tuple[int, int, int], pad_x: int = 8, pad_y: int = 4) -> Optional[np.ndarray]:
    if not _HAS_PIL:
        return None
    font = _font(size)
    if font is None:
        return None
    probe = ImageDraw.Draw(Image.new("RGBA", (1, 1)))
    l, t, r, b = probe.textbbox((0, 0), text, font=font)
    tw, th = max(1, r - l), max(1, b - t)
    img = Image.new("RGBA", (tw + 2 * pad_x, th + 2 * pad_y), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    radius = max(3, min(7, img.height // 3))
    d.rounded_rectangle([0, 0, img.width - 1, img.height - 1], radius=radius,
                        fill=tuple(bg_rgb) + (222,))
    d.text((pad_x - l, pad_y - t), text, font=font, fill=tuple(fg_rgb) + (255,))
    arr = np.asarray(img)
    out = np.empty_like(arr)
    out[..., 0] = arr[..., 2]
    out[..., 1] = arr[..., 1]
    out[..., 2] = arr[..., 0]
    out[..., 3] = arr[..., 3]
    return out


def draw_chip(frame: np.ndarray, text: str, x: int, y: int, fg_rgb, bg_rgb,
              size: int = 18, ascii_fallback: Optional[str] = None) -> None:
    text_s = str(text)
    if (not has_cjk_font()) and any(ord(c) > 127 for c in text_s):
        chip = None
    else:
        chip = _chip_bgra(text_s, int(size), tuple(fg_rgb), tuple(bg_rgb))
    if chip is not None:
        blend_bgra(frame, chip, int(x), int(y))
        return
    label = ascii_fallback if ascii_fallback is not None else "".join(c for c in text if ord(c) < 128)
    if not label.strip():
        label = "target"
    cv2.putText(frame, label, (int(x), int(y) + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(frame, label, (int(x), int(y) + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                _rgb_bgr(fg_rgb), 1, cv2.LINE_AA)


def draw_panel(frame: np.ndarray, lines: Sequence[str], x: int = 14, y: int = 12,
               size: int = 17, width: int = 0, title: Optional[str] = None) -> None:
    """在左上角绘制信息面板；有 Pillow 时用中文，否则退回 ASCII。"""
    if _HAS_PIL:
        font = _font(size)
        tfont = _font(size + 4)
        probe = ImageDraw.Draw(Image.new("RGBA", (1, 1)))
        rows: List[Tuple[str, object, int, int, int, int, bool]] = []
        if title:
            l, t, r, b = probe.textbbox((0, 0), title, font=tfont)
            rows.append((title, tfont, r - l, b - t, l, t, True))
        for ln in lines:
            l, t, r, b = probe.textbbox((0, 0), ln, font=font)
            rows.append((ln, font, r - l, b - t, l, t, False))
        if not rows:
            return
        pad_x, pad_y, gap = 12, 9, 4
        content_w = max(r[2] for r in rows)
        if width > 0:
            content_w = min(content_w, width)
        # 不自动换行，直接以最长行定宽（面板行都很短）
        panel_w = content_w + 2 * pad_x + 6
        line_h = max(r[3] for r in rows) + gap
        panel_h = len(rows) * line_h + 2 * pad_y
        img = Image.new("RGBA", (panel_w, panel_h), (0, 0, 0, 0))
        d = ImageDraw.Draw(img)
        d.rounded_rectangle([0, 0, panel_w - 1, panel_h - 1], radius=8,
                            fill=RGB_PANEL + (188,))
        d.rounded_rectangle([0, 0, 4, panel_h - 1], radius=2, fill=RGB_ACCENT + (255,))
        yy = pad_y
        for text, fnt, tw, th, l, t, is_title in rows:
            color = RGB_WHITE if is_title else RGB_DIM
            if not is_title and text.startswith("[!]"):
                color = RGB_WARN
            elif not is_title and text.startswith("[OK]"):
                color = RGB_GOOD
            d.text((pad_x + 6 - l, yy - t), text, font=fnt, fill=color + (255,))
            yy += line_h
        arr = np.asarray(img)
        bgra = np.empty_like(arr)
        bgra[..., 0] = arr[..., 2]
        bgra[..., 1] = arr[..., 1]
        bgra[..., 2] = arr[..., 0]
        bgra[..., 3] = arr[..., 3]
        blend_bgra(frame, bgra, int(x), int(y))
        return

    # Pillow 不可用：纯 OpenCV ASCII 面板
    rows = ([title] if title else []) + list(lines)
    rows = ["".join(ch if ord(ch) < 128 else "?" for ch in r) for r in rows]
    panel_w = min(frame.shape[1] - 2 * x, max(240, max(len(r) for r in rows) * 9 + 24))
    panel_h = len(rows) * (size + 8) + 16
    roi = frame[y:y + panel_h, x:x + panel_w]
    if roi.size == 0:
        return
    overlay = roi.copy()
    overlay[:] = _rgb_bgr(RGB_PANEL)
    cv2.addWeighted(overlay, 0.74, roi, 0.26, 0.0, dst=roi)
    for i, row in enumerate(rows):
        cv2.putText(frame, row, (x + 12, y + 24 + i * (size + 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, size / 30.0, (245, 245, 245), 1, cv2.LINE_AA)


def draw_corner_box(frame: np.ndarray, bbox, color_rgb, thickness: int = 2) -> None:
    x, y, bw, bh = bbox
    x1, y1, x2, y2 = int(round(x)), int(round(y)), int(round(x + bw)), int(round(y + bh))
    L = int(max(6, min(22, min(max(1, bw), max(1, bh)) * 0.22)))
    c = _rgb_bgr(color_rgb)
    for (px, py, dx, dy) in ((x1, y1, 1, 1), (x2, y1, -1, 1),
                             (x1, y2, 1, -1), (x2, y2, -1, -1)):
        cv2.line(frame, (px, py), (px + dx * L, py), c, thickness, cv2.LINE_AA)
        cv2.line(frame, (px, py), (px, py + dy * L), c, thickness, cv2.LINE_AA)


def draw_pose_axes(frame: np.ndarray, pose, K: np.ndarray, axis_len: float = 0.075) -> None:
    """画 PnP 解出的靶面坐标系（X 红 / Y 绿 / Z 蓝）。"""
    if pose is None or getattr(pose, "rvec", None) is None or getattr(pose, "t_cam", None) is None:
        return
    rvec = np.asarray(pose.rvec, dtype=np.float64).reshape(3, 1)
    tvec = np.asarray(pose.t_cam, dtype=np.float64).reshape(3, 1)
    if float(tvec[2, 0]) <= 0.05:
        return
    pts = np.array([[0.0, 0.0, 0.0],
                    [axis_len, 0.0, 0.0],
                    [0.0, axis_len, 0.0],
                    [0.0, 0.0, axis_len]], dtype=np.float64)
    try:
        proj, _ = cv2.projectPoints(pts, rvec, tvec, K, None)
    except cv2.error:
        return
    proj = proj.reshape(-1, 2)
    o = (int(round(proj[0, 0])), int(round(proj[0, 1])))
    colors = [(60, 60, 240), (80, 220, 80), (250, 140, 50)]
    for k in range(3):
        p = (int(round(proj[k + 1, 0])), int(round(proj[k + 1, 1])))
        cv2.arrowedLine(frame, o, p, colors[k], 2, cv2.LINE_AA, tipLength=0.24)
    cv2.circle(frame, o, 4, (255, 255, 255), -1, cv2.LINE_AA)


def draw_scene(
    frame: np.ndarray,
    detections: List,
    poses: Dict[int, object],
    aims: Dict[int, dict],
    K: np.ndarray,
    hud_lines: Sequence[str],
    show_axes: bool = True,
    title: str = "任务 2/3 · 实时相机 + 灯效识别 + 位姿/转角",
) -> np.ndarray:
    """在帧上画检测框、灯条、靶心、PnP 轴、位姿/瞄准角和 HUD。"""
    for idx, det in enumerate(detections):
        standby = det.state == "standby"
        col = RGB_STANDBY if standby else RGB_ACTIVATED
        draw_corner_box(frame, det.bbox, col, thickness=2)
        for b in det.bars:
            cv2.polylines(frame, [b.box.astype(np.int32)], True, (248, 248, 248), 1, cv2.LINE_AA)
            cv2.circle(frame, (int(round(b.cx)), int(round(b.cy))), 2, (255, 255, 255), -1, cv2.LINE_AA)
        cx, cy = int(round(det.center[0])), int(round(det.center[1]))
        cv2.drawMarker(frame, (cx, cy), _rgb_bgr(col), cv2.MARKER_CROSS, 16, 2)
        pose = poses.get(idx)
        if standby and pose is not None and getattr(pose, "ok", False):
            if show_axes:
                draw_pose_axes(frame, pose, K)
        name = "待激活" if standby else "已激活"
        chip_bg = (20, 132, 78) if standby else (188, 122, 12)
        x, y, bw, bh = det.bbox
        lx = int(max(4, min(x, frame.shape[1] - 145)))
        ly = int(y - 30) if y >= 34 else int(y + 6)
        draw_chip(frame, f"{name} {det.confidence:.2f}", lx, ly, RGB_WHITE, chip_bg,
                  size=17, ascii_fallback=f"{'PENDING' if standby else 'ACTIVE'} {det.confidence:.2f}")

    # 面板最后画，避免被框遮挡
    draw_panel(frame, hud_lines, x=14, y=12, size=16, title=title)
    return frame


__all__ = ["draw_scene", "draw_chip", "draw_panel", "blend_bgra"]

