"""任务 1~3 图像标注用 UI 工具：中文面板（Pillow + 微软雅黑）、检测框、坐标轴。

只负责可视化，不参与检测/解算；所有坐标与标签来自官方几何适配包 robomini_aim。
"""
from __future__ import annotations

import math
from functools import lru_cache
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

RGB_WHITE = (255, 255, 255)
RGB_DIM = (188, 196, 210)
RGB_STANDBY = (72, 232, 142)       # 待激活：亮绿
RGB_ACTIVATED = (255, 190, 64)     # 已激活：琥珀
RGB_ACCENT = (96, 200, 255)        # 青蓝
RGB_WARN = (255, 120, 110)
RGB_GOOD = (120, 240, 160)
RGB_CHIP_STANDBY = (20, 132, 78)
RGB_CHIP_ACTIVATED = (188, 122, 12)
RGB_PANEL = (10, 13, 20)

_FONT_CANDIDATES = [
    "C:/Windows/Fonts/msyh.ttc",
    "C:/Windows/Fonts/msyhbd.ttc",
    "C:/Windows/Fonts/simhei.ttf",
    "C:/Windows/Fonts/simsun.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
]


@lru_cache(maxsize=64)
def get_font(size: int, bold: bool = False):
    candidates = _FONT_CANDIDATES if not bold else [_FONT_CANDIDATES[1]] + _FONT_CANDIDATES
    for p in candidates:
        try:
            return ImageFont.truetype(p, size)
        except Exception:
            continue
    return ImageFont.load_default()


def bgr(rgb: Tuple[int, int, int]) -> Tuple[int, int, int]:
    return (int(rgb[2]), int(rgb[1]), int(rgb[0]))


@lru_cache(maxsize=4096)
def _wrap_text(text: str, font, max_width: int) -> tuple:
    """按像素宽度对中英文混排文本做贪心换行（结果缓存）。"""
    if max_width <= 0 or not text:
        return (text,)
    lines, cur = [], ""
    for ch in text:
        cand = cur + ch
        w = font.getbbox(cand)[2]
        if w <= max_width or not cur:
            cur = cand
        else:
            lines.append(cur)
            cur = ch
    if cur:
        lines.append(cur)
    return tuple(lines)


class UiPainter:
    """收集文字/面板绘制指令，最后一次合成到帧上（每帧一次 BGR<->PIL 转换）。"""

    def __init__(self, frame: np.ndarray):
        self.frame = frame
        self.ops: List[dict] = []

    def chip(self, text: str, x: int, y: int, size: int = 20,
             fg: Tuple[int, int, int] = RGB_WHITE, bg: Tuple[int, int, int] = (22, 24, 32),
             alpha: int = 235, anchor: str = "lt", pad: Tuple[int, int] = (9, 5),
             bold: bool = False) -> None:
        self.ops.append({"kind": "chip", "text": text, "x": x, "y": y, "size": size,
                         "fg": fg, "bg": bg, "alpha": alpha, "anchor": anchor,
                         "pad": pad, "bold": bold})

    def text(self, text: str, x: int, y: int, size: int = 20,
             fg: Tuple[int, int, int] = RGB_WHITE, anchor: str = "lt",
             bold: bool = False) -> None:
        self.ops.append({"kind": "text", "text": text, "x": x, "y": y, "size": size,
                         "fg": fg, "anchor": anchor, "bold": bold})

    def panel(self, lines: Sequence, x: int = 18, y: int = 14, size: int = 19,
              line_gap: int = 8, bg: Tuple[int, int, int] = RGB_PANEL, alpha: int = 188,
              title: Optional[str] = None, title_size: int = 25,
              title_color: Tuple[int, int, int] = RGB_WHITE, pad: Tuple[int, int] = (14, 11),
              radius: int = 10, min_width: int = 0, anchor: str = "lt",
              accent: Optional[Tuple[int, int, int]] = None, width: int = 0) -> None:
        """lines: list[str | (text, rgb[, size])]；width>0 时按该像素宽度自动换行。"""
        self.ops.append({"kind": "panel", "lines": list(lines), "x": x, "y": y, "size": size,
                         "line_gap": line_gap, "bg": bg, "alpha": alpha, "title": title,
                         "title_size": title_size, "title_color": title_color, "pad": pad,
                         "radius": radius, "min_width": min_width, "anchor": anchor,
                         "accent": accent, "width": width})

    def apply(self) -> np.ndarray:
        if not self.ops:
            return self.frame
        img = Image.fromarray(cv2.cvtColor(self.frame, cv2.COLOR_BGR2RGB)).convert("RGBA")
        overlay = Image.new("RGBA", img.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(overlay)

        def measure(text, font):
            bb = font.getbbox(text)
            return bb[2] - bb[0], bb[3] - bb[1], bb

        for op in self.ops:
            kind = op["kind"]
            if kind == "text":
                font = get_font(op["size"], op.get("bold", False))
                w, h, bb = measure(op["text"], font)
                x, y = op["x"], op["y"]
                if op["anchor"] == "rt":
                    x -= w
                elif op["anchor"] == "ct":
                    x -= w // 2
                elif op["anchor"] == "cc":
                    x -= w // 2
                    y -= h // 2
                d.text((x - bb[0], y - bb[1]), op["text"], font=font, fill=tuple(op["fg"]) + (255,))
            elif kind == "chip":
                font = get_font(op["size"], op.get("bold", False))
                w, h, bb = measure(op["text"], font)
                px, py = op["pad"]
                bw, bh = w + 2 * px, h + 2 * py
                x, y = op["x"], op["y"]
                anc = op["anchor"]
                if anc in ("rt", "rb"):
                    x -= bw
                elif anc in ("ct", "cc", "cb"):
                    x -= bw // 2
                if anc in ("lb", "rb", "cb"):
                    y -= bh
                elif anc == "cc":
                    y -= bh // 2
                radius = max(4, min(9, bh // 3))
                d.rounded_rectangle([x, y, x + bw, y + bh], radius=radius,
                                    fill=tuple(op["bg"]) + (op["alpha"],))
                d.text((x + px - bb[0], y + py - bb[1]), op["text"], font=font,
                       fill=tuple(op["fg"]) + (255,))
            elif kind == "panel":
                pad_x, pad_y = op["pad"]
                rows = []
                y_cursor = 0
                if op["title"]:
                    tfont = get_font(op["title_size"], True)
                    w, h, bb = measure(op["title"], tfont)
                    rows.append(("title", op["title"], tfont, w, h, bb, y_cursor))
                    y_cursor += h + op["line_gap"] + 3
                wrap_w = int(op.get("width", 0))
                for ln in op["lines"]:
                    if isinstance(ln, (tuple, list)):
                        txt, col = ln[0], tuple(ln[1])
                        sz = ln[2] if len(ln) > 2 else op["size"]
                    else:
                        txt, col, sz = ln, RGB_WHITE, op["size"]
                    lf = get_font(sz)
                    chunks = _wrap_text(txt, lf, wrap_w)
                    for chunk in chunks:
                        w, h, bb = measure(chunk, lf)
                        rows.append(("line", chunk, lf, w, h, bb, y_cursor, col))
                        y_cursor += h + op["line_gap"]
                y_cursor -= op["line_gap"]
                content_w = max([r[3] for r in rows] + [op["min_width"]])
                if wrap_w > 0:
                    content_w = max(content_w, min(wrap_w, max([r[3] for r in rows] + [0])))
                bw, bh = content_w + 2 * pad_x, y_cursor + 2 * pad_y
                x, y = op["x"], op["y"]
                if op["anchor"] == "rt":
                    x -= bw
                elif op["anchor"] == "lb":
                    y -= bh
                elif op["anchor"] == "rb":
                    x -= bw
                    y -= bh
                d.rounded_rectangle([x, y, x + bw, y + bh], radius=op["radius"],
                                    fill=tuple(op["bg"]) + (op["alpha"],))
                if op["accent"]:
                    d.rounded_rectangle([x, y, x + 5, y + bh], radius=2,
                                        fill=tuple(op["accent"]) + (255,))
                for r in rows:
                    if r[0] == "title":
                        _, txt, fnt, w, h, bb, yc = r
                        d.text((x + pad_x - bb[0], y + pad_y + yc - bb[1]), txt, font=fnt,
                               fill=tuple(op["title_color"]) + (255,))
                    else:
                        _, txt, fnt, w, h, bb, yc, col = r
                        d.text((x + pad_x - bb[0], y + pad_y + yc - bb[1]), txt, font=fnt,
                               fill=col + (255,))
        out = Image.alpha_composite(img, overlay).convert("RGB")
        self.frame[:] = cv2.cvtColor(np.asarray(out), cv2.COLOR_RGB2BGR)
        self.ops.clear()
        return self.frame


# ---------------------------------------------------------------- 几何绘制
def draw_corner_box(frame: np.ndarray, bbox, color_rgb, thickness: int = 3,
                    corner_ratio: float = 0.22) -> None:
    x1, y1, x2, y2 = [int(round(v)) for v in bbox]
    w, h = max(1, x2 - x1), max(1, y2 - y1)
    L = int(max(8, min(30, min(w, h) * corner_ratio)))
    c = bgr(color_rgb)
    cv2.line(frame, (x1, y1), (x1 + L, y1), c, thickness, cv2.LINE_AA)
    cv2.line(frame, (x1, y1), (x1, y1 + L), c, thickness, cv2.LINE_AA)
    cv2.line(frame, (x2, y1), (x2 - L, y1), c, thickness, cv2.LINE_AA)
    cv2.line(frame, (x2, y1), (x2, y1 + L), c, thickness, cv2.LINE_AA)
    cv2.line(frame, (x1, y2), (x1 + L, y2), c, thickness, cv2.LINE_AA)
    cv2.line(frame, (x1, y2), (x1, y2 - L), c, thickness, cv2.LINE_AA)
    cv2.line(frame, (x2, y2), (x2 - L, y2), c, thickness, cv2.LINE_AA)
    cv2.line(frame, (x2, y2), (x2, y2 - L), c, thickness, cv2.LINE_AA)


def draw_center_marker(frame: np.ndarray, center: Tuple[float, float], color_rgb,
                       radius: int = 4, cross: int = 12, thickness: int = 2) -> None:
    cx, cy = int(round(center[0])), int(round(center[1]))
    c = bgr(color_rgb)
    cv2.circle(frame, (cx, cy), radius + 3, (250, 250, 250), thickness + 1, cv2.LINE_AA)
    cv2.circle(frame, (cx, cy), radius + 3, c, thickness, cv2.LINE_AA)
    cv2.line(frame, (cx - cross, cy), (cx - radius - 3, cy), (250, 250, 250), 1, cv2.LINE_AA)
    cv2.line(frame, (cx + radius + 3, cy), (cx + cross, cy), (250, 250, 250), 1, cv2.LINE_AA)
    cv2.line(frame, (cx, cy - cross), (cx, cy - radius - 3), (250, 250, 250), 1, cv2.LINE_AA)
    cv2.line(frame, (cx, cy + radius + 3), (cx, cy + cross), (250, 250, 250), 1, cv2.LINE_AA)


def draw_detections(frame: np.ndarray, dets, painter: UiPainter,
                    label: bool = True, show_bars: bool = True,
                    show_confidence: bool = True) -> None:
    """标注官方检出：四角靶框、灯条轮廓/中心、靶心、状态+置信度中文标签。"""
    H, W = frame.shape[:2]
    for det in dets:
        standby = det.state == "standby"
        col = RGB_STANDBY if standby else RGB_ACTIVATED
        chip_bg = RGB_CHIP_STANDBY if standby else RGB_CHIP_ACTIVATED
        x, y, bw, bh = det.bbox
        draw_corner_box(frame, (x, y, x + bw, y + bh), col, thickness=3)
        c_bgr = bgr(col)
        if show_bars:
            for b in det.bars:
                cv2.polylines(frame, [b.box.astype(np.int32)], True, (245, 245, 245), 1, cv2.LINE_AA)
                cv2.circle(frame, (int(round(b.cx)), int(round(b.cy))), 3, (255, 255, 255), -1, cv2.LINE_AA)
                cv2.circle(frame, (int(round(b.cx)), int(round(b.cy))), 4, c_bgr, 1, cv2.LINE_AA)
        draw_center_marker(frame, det.center, col)
        if label:
            name = "待激活" if standby else "已激活"
            txt = f"{name} {det.confidence:.2f}" if show_confidence else name
            lx = int(max(6, min(x, W - 160)))
            ly = int(y - 36)
            if ly < 6:
                ly = int(y + 6)
            painter.chip(txt, lx, ly, size=18, fg=RGB_WHITE, bg=chip_bg,
                         anchor="lt", pad=(8, 4))
    return


def draw_pose_axes(frame: np.ndarray, rvec: Optional[np.ndarray], t_cam: Optional[np.ndarray],
                   K: np.ndarray, axis_len: float = 0.075, thickness: int = 2) -> None:
    """画出 PnP 解出的靶面坐标系（OpenCV 靶面系：X 红 / Y 绿(下) / Z 蓝(朝靶内)）。"""
    if rvec is None or t_cam is None:
        return
    rvec = np.asarray(rvec, dtype=np.float64).reshape(3, 1)
    tvec = np.asarray(t_cam, dtype=np.float64).reshape(3, 1)
    if float(tvec[2, 0]) <= 0.05:
        return
    pts = np.array([[0.0, 0.0, 0.0],
                    [axis_len, 0.0, 0.0],
                    [0.0, axis_len, 0.0],
                    [0.0, 0.0, axis_len]], dtype=np.float64)
    proj, _ = cv2.projectPoints(pts, rvec, tvec, K, None)
    proj = proj.reshape(-1, 2)
    o = (int(round(proj[0, 0])), int(round(proj[0, 1])))
    colors = [(60, 60, 240), (80, 220, 80), (250, 140, 50)]  # BGR: X红 Y绿 Z蓝
    for k in range(3):
        p = (int(round(proj[k + 1, 0])), int(round(proj[k + 1, 1])))
        cv2.arrowedLine(frame, o, p, colors[k], thickness, cv2.LINE_AA, tipLength=0.24)
    cv2.circle(frame, o, 5, (255, 255, 255), -1, cv2.LINE_AA)
