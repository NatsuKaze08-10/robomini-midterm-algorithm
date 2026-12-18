"""官方仿真灯效检测：高饱和发光灯条分割 + 聚簇 + 待激活/已激活判别。

与自研仿真不同，官方模型中 5 个靶位在轮盘上绕轴公转，灯条图案随极角旋转：
* 待激活：4 条灯条全亮（2 径向 + 2 切向），构成以靶心为中心的正方形四角；
* 已激活：仅 2 条切向灯条亮（位于靶心两侧）；
* 未选中：4 条全灭（不产生高饱和亮条）。
因此判别以「同簇亮条数」为主（4 vs 2），不依赖灯条在图像中的绝对横竖方向。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .config import DetectorConfig

STATE_STANDBY = "standby"      # 待激活（4 灯全亮，当前唯一有效靶）
STATE_ACTIVATED = "activated"  # 已激活（仅两切向灯亮）
STATE_CN = {STATE_STANDBY: "待激活", STATE_ACTIVATED: "已激活"}


@dataclass
class BarDetection:
    cx: float
    cy: float
    long_px: float
    short_px: float
    angle_rad: float                 # 长轴方向（mod pi）
    area: float
    fill: float
    solidity: float
    aspect: float
    confidence: float
    box: np.ndarray = field(default_factory=lambda: np.zeros((4, 2), np.float32))


@dataclass
class TargetDetection:
    state: str
    center: Tuple[float, float]
    bars: List[BarDetection]
    bbox: Tuple[float, float, float, float]  # x, y, w, h
    confidence: float
    geometry_score: float
    bar_quality: float
    corners: Optional[np.ndarray] = None     # 待激活：4 灯条中心像素坐标（环形排序）

    def to_dict(self) -> dict:
        return {
            "state": self.state,
            "state_cn": STATE_CN.get(self.state, self.state),
            "center": [round(self.center[0], 2), round(self.center[1], 2)],
            "confidence": round(self.confidence, 4),
            "geometry_score": round(self.geometry_score, 4),
            "bar_quality": round(self.bar_quality, 4),
            "n_bars": len(self.bars),
            "bbox": [round(float(v), 2) for v in self.bbox],
            "bars": [
                {
                    "cx": round(b.cx, 2), "cy": round(b.cy, 2),
                    "long": round(b.long_px, 2), "short": round(b.short_px, 2),
                    "angle_deg": round(math.degrees(b.angle_rad), 2),
                    "confidence": round(b.confidence, 4),
                }
                for b in self.bars
            ],
        }


def _team_mask(hsv: np.ndarray, cfg: DetectorConfig, relaxed: bool = False) -> np.ndarray:
    s_min = int(cfg.fallback_s_min if relaxed else cfg.hsv_s_min)
    v_min = int(cfg.fallback_v_min if relaxed else cfg.hsv_v_min)
    # 直接对三通道 HSV 做一次 inRange（H/S/V 同时判定），比分别对 H、S、V
    # 生成掩膜再 bitwise_and 少 3 次全图遍历，1280×720 下约快 3~4 倍。
    if cfg.is_blue:
        lo = max(0, int(cfg.blue_hue_range[0]) - (8 if relaxed else 0))
        hi = min(180, int(cfg.blue_hue_range[1]) + (8 if relaxed else 0))
        return cv2.inRange(
            hsv,
            np.array([lo, s_min, v_min], dtype=np.uint8),
            np.array([hi, 255, 255], dtype=np.uint8),
        )
    mask = None
    for lo, hi in cfg.red_hue_ranges:
        lo2 = max(0, int(lo) - (4 if relaxed and lo <= 5 else 0))
        hi2 = min(180, int(hi) + (4 if relaxed and hi >= 175 else 0))
        part = cv2.inRange(
            hsv,
            np.array([lo2, s_min, v_min], dtype=np.uint8),
            np.array([hi2, 255, 255], dtype=np.uint8),
        )
        mask = part if mask is None else cv2.bitwise_or(mask, part)
    return mask if mask is not None else np.zeros(hsv.shape[:2], dtype=np.uint8)


def _bar_from_contour(cnt: np.ndarray, cfg: DetectorConfig) -> Optional[BarDetection]:
    area = float(cv2.contourArea(cnt))
    if area < cfg.min_area_px or area > cfg.max_area_px:
        return None
    (cx, cy), (w, h), _ = cv2.minAreaRect(cnt)
    if w < 1e-6 or h < 1e-6:
        return None
    box = cv2.boxPoints(((cx, cy), (w, h), _)).astype(np.float32)
    # 用 box 的实际边长判定长/短边与长轴方向（避免不同 OpenCV 版本 minAreaRect 角度语义差异）
    edges = [box[(i + 1) % 4] - box[i] for i in range(4)]
    lengths = [float(np.hypot(e[0], e[1])) for e in edges]
    li = int(np.argmax(lengths))
    long_px = lengths[li]
    # 矩形两条短边分别位于长边的两侧（索引 li+1 与 li+3）
    short_px = 0.5 * (lengths[(li + 1) % 4] + lengths[(li + 3) % 4])
    if long_px < cfg.min_long_px or short_px < cfg.min_short_px:
        return None
    aspect = long_px / max(short_px, 1e-6)
    if aspect < cfg.aspect_min or aspect > cfg.aspect_max:
        return None
    rect_area = float(w * h)
    fill = area / max(rect_area, 1e-6)
    if fill < cfg.min_fill:
        return None
    hull = cv2.convexHull(cnt)
    hull_area = float(cv2.contourArea(hull))
    solidity = area / max(hull_area, 1e-6)
    if solidity < cfg.min_solidity:
        return None
    e = edges[li]
    angle = math.atan2(float(e[1]), float(e[0])) % math.pi
    # 弧度：灯条实际长宽比约 2.05
    fill_s = float(np.clip((fill - 0.50) / 0.40, 0.0, 1.0))
    solid_s = float(np.clip((solidity - 0.75) / 0.20, 0.0, 1.0))
    aspect_s = float(math.exp(-(((aspect - 2.05) / 1.15) ** 2)))
    conf = 0.40 * fill_s + 0.30 * solid_s + 0.30 * aspect_s
    conf = float(np.clip(conf, 0.0, 1.0))
    if conf < 0.15:
        return None
    return BarDetection(
        cx=float(cx), cy=float(cy), long_px=long_px, short_px=short_px,
        angle_rad=float(angle), area=area, fill=float(fill), solidity=float(solidity),
        aspect=float(aspect), confidence=conf, box=box,
    )


class OfficialDetector:
    """官方仿真场景灯效检测器（单帧无状态；多帧确认由控制器完成）。"""

    def __init__(self, cfg: DetectorConfig) -> None:
        self.cfg = cfg

    def _extract_bars_hsv(self, hsv: np.ndarray, cfg: DetectorConfig,
                          relaxed: bool = False) -> List[BarDetection]:
        mask = _team_mask(hsv, cfg, relaxed=relaxed)
        k = max(1, int(cfg.morph_kernel))
        if k >= 3:
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                    cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2, 2)))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        bars: List[BarDetection] = []
        for cnt in contours:
            bar = _bar_from_contour(cnt, cfg)
            if bar is not None:
                bars.append(bar)
        bars.sort(key=lambda b: b.confidence, reverse=True)
        return bars

    def extract_bars(self, frame_bgr: np.ndarray) -> List[BarDetection]:
        cfg = self.cfg
        if frame_bgr is None or frame_bgr.size == 0:
            return []
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        return self._extract_bars_hsv(hsv, cfg)

    def _cluster(self, bars: Sequence[BarDetection], cfg: Optional[DetectorConfig] = None) -> List[List[BarDetection]]:
        cfg = cfg or self.cfg
        n = len(bars)
        parent = list(range(n))

        def find(a: int) -> int:
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def union(a: int, b: int) -> None:
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[rb] = ra

        f = float(cfg.cluster_dist_factor)
        for i in range(n):
            for j in range(i + 1, n):
                d = math.hypot(bars[i].cx - bars[j].cx, bars[i].cy - bars[j].cy)
                lim = min(float(cfg.cluster_max_px), f * max(bars[i].long_px, bars[j].long_px))
                if d <= lim:
                    union(i, j)
        groups: dict[int, List[BarDetection]] = {}
        for i, b in enumerate(bars):
            groups.setdefault(find(i), []).append(b)
        return list(groups.values())

    @staticmethod
    def _order_cyclic(bars: Sequence[BarDetection]) -> np.ndarray:
        cx = float(np.mean([b.cx for b in bars]))
        cy = float(np.mean([b.cy for b in bars]))
        order = sorted(bars, key=lambda b: math.atan2(b.cy - cy, b.cx - cx))
        return np.array([[b.cx, b.cy] for b in order], dtype=np.float32)

    def _classify_group(self, group: List[BarDetection],
                        cfg: Optional[DetectorConfig] = None) -> Optional[TargetDetection]:
        cfg = cfg or self.cfg
        n = len(group)
        if n not in (2, 4):
            return None  # 1/3/≥5 条：遮挡或误检，本帧不产生目标（可被控制器多帧丢弃）
        xs = [b.cx for b in group] + [p[0] for b in group for p in b.box]
        ys = [b.cy for b in group] + [p[1] for b in group for p in b.box]
        x0, y0, x1, y1 = float(min(xs)), float(min(ys)), float(max(xs)), float(max(ys))
        bbox = (x0, y0, x1 - x0, y1 - y0)
        cx = float(np.mean([b.cx for b in group]))
        cy = float(np.mean([b.cy for b in group]))
        bar_quality = float(np.mean([b.confidence for b in group]))

        if n == 4:
            state = STATE_STANDBY
            corners = self._order_cyclic(group)
            radii = [math.hypot(float(p[0]) - cx, float(p[1]) - cy) for p in corners]
            mr = float(np.mean(radii))
            if mr < 4.0:
                return None
            # 径向均匀性（正方形四角到中心等距）
            cv_r = float(np.std(radii) / mr)
            radial_s = float(math.exp(-((cv_r / 0.20) ** 2)))
            # 相邻距离均匀且满足正方形比例：邻边 d、对角 sqrt2*d
            dists = []
            for i in range(4):
                p = corners[i]
                q = corners[(i + 1) % 4]
                dists.append(float(np.hypot(p[0] - q[0], p[1] - q[1])))
            md = float(np.mean(dists))
            adj_s = float(math.exp(-((np.std(dists) / max(md, 1e-6)) / 0.16) ** 2)) if md > 1e-6 else 0.0
            # 4 条灯条方向应呈现两组互相垂直（2 径向 + 2 切向），此处只做宽松校验
            geom_score = 0.55 * radial_s + 0.45 * adj_s
            count_s = 1.0
            conf = 0.45 * bar_quality + 0.35 * geom_score + 0.20 * count_s
            if conf < cfg.min_confidence:
                return None
            return TargetDetection(
                state=state, center=(cx, cy), bars=list(group), bbox=bbox,
                confidence=float(np.clip(conf, 0.0, 1.0)), geometry_score=geom_score,
                bar_quality=bar_quality, corners=corners,
            )

        # n == 2 -> 已激活（仅两切向灯条亮）
        state = STATE_ACTIVATED
        b1, b2 = group
        r1 = math.hypot(b1.cx - cx, b1.cy - cy)
        r2 = math.hypot(b2.cx - cx, b2.cy - cy)
        rr = max(r1, r2, 1e-6)
        sym = 1.0 - abs(r1 - r2) / rr
        # 两条灯条长轴应近似平行（均为切向灯）
        d_ang = abs(math.sin(b1.angle_rad - b2.angle_rad))
        par_s = float(math.exp(-((d_ang / 0.35) ** 2)))
        geom_score = 0.55 * max(sym, 0.0) + 0.45 * par_s
        count_s = 0.75
        conf = 0.45 * bar_quality + 0.35 * geom_score + 0.20 * count_s
        if conf < cfg.min_confidence:
            return None
        return TargetDetection(
            state=state, center=(cx, cy), bars=list(group), bbox=bbox,
            confidence=float(np.clip(conf, 0.0, 1.0)), geometry_score=geom_score,
            bar_quality=bar_quality, corners=None,
        )

    def _detect_from_hsv(self, hsv: np.ndarray, cfg: DetectorConfig,
                         relaxed: bool = False) -> List[TargetDetection]:
        bars = self._extract_bars_hsv(hsv, cfg, relaxed=relaxed)
        if not bars:
            return []
        targets: List[TargetDetection] = []
        for g in self._cluster(bars, cfg):
            td = self._classify_group(g, cfg)
            if td is not None:
                targets.append(td)
        targets.sort(key=lambda t: t.confidence, reverse=True)
        return targets[: max(1, int(cfg.max_candidates))]

    def detect(self, frame_bgr: np.ndarray) -> List[TargetDetection]:
        if frame_bgr is None or frame_bgr.size == 0:
            return []
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        targets = self._detect_from_hsv(hsv, self.cfg, relaxed=False)
        if any(t.state == STATE_STANDBY for t in targets) or not self.cfg.adaptive_fallback:
            return targets

        # 主阈值未发现待激活靶时启用鲁棒回退：放宽饱和度/亮度/填充率/
        # 长宽比门限，但保持灯条形状与四灯/两灯几何校验，减少误检。
        relaxed_cfg = replace(
            self.cfg,
            min_area_px=float(self.cfg.fallback_min_area_px),
            min_long_px=max(6.0, float(self.cfg.min_long_px) * 0.75),
            min_short_px=max(2.5, float(self.cfg.min_short_px) * 0.75),
            min_fill=float(self.cfg.fallback_min_fill),
            min_solidity=float(self.cfg.fallback_min_solidity),
            aspect_min=float(self.cfg.fallback_aspect_min),
            aspect_max=float(self.cfg.fallback_aspect_max),
            min_confidence=float(self.cfg.fallback_min_confidence),
        )
        fb = self._detect_from_hsv(hsv, relaxed_cfg, relaxed=True)
        if not any(t.state == STATE_STANDBY for t in fb):
            return targets

        # 合并：主检出的目标优先，回退结果只补充不重叠的候选
        merged = list(targets)
        for cand in fb:
            cx, cy = cand.center
            duplicate = False
            for cur in merged:
                d = math.hypot(cx - cur.center[0], cy - cur.center[1])
                if d <= 0.6 * max(cand.bbox[2], cand.bbox[3], cur.bbox[2], cur.bbox[3]):
                    duplicate = True
                    break
            if not duplicate:
                merged.append(cand)
        merged.sort(key=lambda t: (t.state != STATE_STANDBY, -t.confidence))
        return merged[: max(1, int(self.cfg.max_candidates))]

    def detect_standby(self, frame_bgr: np.ndarray) -> List[TargetDetection]:
        return [t for t in self.detect(frame_bgr) if t.state == STATE_STANDBY]
