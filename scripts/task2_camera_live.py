"""任务2：调用相机并实时显示画面（叠加灯效识别结果）。

几何/检测/标注全部使用官方 robomini_sim 适配包：`OfficialConfig`（1280×720@60Hz，
fx=fy=1108.513，hfov=60°）+ `OfficialDetector`（灯条 HSV 分割 → 聚簇 → 4/2 灯分类）。

用法：
  python scripts/task2_camera_live.py                     # 自动：优先真实摄像头 #0，打不开则回退仿真相机
  python scripts/task2_camera_live.py --source 0          # 指定摄像头编号
  python scripts/task2_camera_live.py --source sim --duration 9 --record demo/相机实时显示演示.mp4 --headless
  python scripts/task2_camera_live.py --source some.mp4   # 视频文件
界面按键：Q / ESC 退出，S 保存当前帧截图。
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "official_sim" / "scripts"))
sys.path.insert(0, str(ROOT))

import cv2

from scene_utils import axis_center_pitch, configure_sim, imwrite, mock
from ui import (RGB_ACCENT, RGB_ACTIVATED, RGB_DIM, RGB_GOOD, RGB_STANDBY, RGB_WHITE,
                UiPainter, draw_detections)
from robomini_aim.config import OfficialConfig
from robomini_aim.detector import STATE_ACTIVATED, STATE_STANDBY, OfficialDetector


class FpsMeter:
    """滑动窗口帧率估计（真实相机/视频源用）。"""

    def __init__(self, window: int = 20):
        self.ts = []
        self.window = int(window)

    def tick(self) -> float:
        now = time.perf_counter()
        self.ts.append(now)
        if len(self.ts) > self.window:
            self.ts.pop(0)
        if len(self.ts) < 2:
            return 0.0
        span = self.ts[-1] - self.ts[0]
        return (len(self.ts) - 1) / span if span > 1e-6 else 0.0


def open_capture(src):
    """打开真实摄像头编号或视频文件；返回 (cap | None, 描述)。"""
    if isinstance(src, int):
        backends = [cv2.CAP_DSHOW, cv2.CAP_ANY] if sys.platform.startswith("win") else [cv2.CAP_ANY]
        for backend in backends:
            cap = cv2.VideoCapture(src, backend)
            if cap.isOpened():
                ok, _ = cap.read()
                if ok:
                    return cap, f"摄像头 #{src}"
            cap.release()
        return None, f"无法打开摄像头 #{src}"
    p = Path(src)
    if not p.exists():
        return None, f"视频文件不存在：{src}"
    cap = cv2.VideoCapture(str(p))
    if not cap.isOpened():
        return None, f"无法解码视频文件：{src}"
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
    return cap, f"视频文件 {p.name}"


def make_live_sim(cfg: OfficialConfig, seed: int = 7):
    """构造与官方场景一致的“在线相机”：1 个待激活靶 + 2 个已激活靶，轮盘以 π/3 rad/s 转动。"""
    sim = mock.MockRuneSim(cfg, seed=seed)
    configure_sim(sim, cfg, pending=1, activated=(0, 3), hub_angle=0.55,
                  yaw=0.0, pitch=axis_center_pitch(cfg.geometry), mode="small")
    return sim


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="auto", help="auto | 摄像头编号(0) | sim | 视频文件路径")
    ap.add_argument("--team", default="red", choices=["red", "blue"])
    ap.add_argument("--duration", type=float, default=10.0, help="运行秒数，0 表示直到手动退出")
    ap.add_argument("--record", default=None, help="录制叠加结果视频的路径 (.mp4)")
    ap.add_argument("--headless", action="store_true", help="不弹窗，仅处理/录制（无显示环境时自动切换）")
    ap.add_argument("--snapshot", default=str(ROOT / "outputs" / "task2_相机实时画面截图.png"))
    ap.add_argument("--fps", type=float, default=30.0, help="显示/录制帧率（仿真相机为 60 Hz 降采样）")
    args = ap.parse_args()

    cfg = OfficialConfig.for_team(args.team)
    detector = OfficialDetector(cfg.detector)

    # ---------------- 选择视频源 ----------------
    cap = None
    sim = None
    src = args.source.strip().lower()
    if src == "sim":
        sim = make_live_sim(cfg)
        src_label = "离线协议验证台相机（MockRuneSim 渲染，非 Gazebo）"
    elif src == "auto":
        cap, desc = open_capture(0)
        if cap is None:
            print(f"[提示] 真实摄像头不可用（{desc}），自动回退到离线仿真渲染（非 Gazebo）。")
            sim = make_live_sim(cfg)
            src_label = "离线协议验证台相机（无硬件相机回退，非 Gazebo）"
        else:
            src_label = desc
    elif src.isdigit():
        cap, desc = open_capture(int(src))
        if cap is None:
            print(f"[提示] {desc}，自动回退到离线仿真渲染（非 Gazebo）。")
            sim = make_live_sim(cfg)
            src_label = "离线协议验证台相机（无硬件相机回退，非 Gazebo）"
        else:
            src_label = desc
    else:
        cap, desc = open_capture(args.source.strip())
        if cap is None:
            raise SystemExit(desc)
        src_label = desc
    is_sim = sim is not None

    headless = bool(args.headless)
    win = "能量机关灯效识别 · 实时画面 (Q/ESC 退出, S 截图)"
    if not headless:
        try:
            cv2.namedWindow(win, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(win, 960, 540)
        except cv2.error:
            headless = True

    writer = None
    meter = FpsMeter()
    idx = 0
    det_frames = 0
    t_wall0 = time.perf_counter()
    snap_saved = False
    frozen_fps = 0.0

    try:
        while True:
            if is_sim:
                frame = sim.render()
                t_rel = idx / float(args.fps)
                fps_show = frozen_fps or args.fps
            else:
                ok, frame = cap.read()
                if not ok or frame is None:
                    break
                t_rel = time.perf_counter() - t_wall0
                fps_show = meter.tick()
                if fps_show > 0:
                    frozen_fps = fps_show
            if args.duration > 0 and t_rel >= args.duration:
                break

            H, W = frame.shape[:2]
            raw_dets = detector.detect(frame)

            out = frame.copy()
            painter = UiPainter(out)
            draw_detections(out, raw_dets, painter, label=True, show_bars=True, show_confidence=True)
            n_sb = sum(1 for d in raw_dets if d.state == STATE_STANDBY)
            n_act = sum(1 for d in raw_dets if d.state == STATE_ACTIVATED)
            if raw_dets:
                det_frames += 1
            team_cn = "红方" if args.team == "red" else "蓝方"
            lines = [
                (f"视频源：{src_label}", RGB_DIM),
                (f"分辨率 {W}×{H}    灯色：{team_cn}    帧号 {idx:05d}    时间 {t_rel:5.2f} s    帧率 {fps_show:4.1f} FPS", RGB_WHITE),
                (f"当前检出：待激活 {n_sb} 个 · 已激活 {n_act} 个    "
                 + ("存在有效目标（四灯全亮）" if n_sb else "暂无待激活靶"), RGB_GOOD if n_sb else RGB_ACCENT),
                ("操作：Q / ESC 退出 · S 保存截图", RGB_DIM),
            ]
            painter.panel(lines, x=18, y=14, size=18, line_gap=6, alpha=178,
                          title="任务2 · 相机实时画面 + 灯效识别叠加", title_size=24, accent=RGB_ACCENT, width=780)
            n_rows = []
            if raw_dets:
                n_rows.append(("实时检测列表", RGB_DIM))
                for k, d in enumerate(sorted(raw_dets, key=lambda x: (x.state != STATE_STANDBY, -x.confidence))):
                    is_sb = d.state == STATE_STANDBY
                    tag = "待激活（有效靶）" if is_sb else "已激活"
                    n_rows.append((f"#{k + 1} {tag}  中心 ({d.center[0]:.1f}, {d.center[1]:.1f})  "
                                   f"亮条 {len(d.bars)}  置信度 {d.confidence:.2f}",
                                   RGB_STANDBY if is_sb else RGB_ACTIVATED))
            else:
                n_rows.append(("实时检测列表", RGB_DIM))
                n_rows.append(("未检出高亮灯条，继续扫描画面…", RGB_DIM))
            painter.panel(n_rows, x=18, y=H - 176, size=17, line_gap=5, alpha=170, width=560)
            painter.chip("绿框 = 待激活（四灯全亮，当前唯一有效靶）   ·   琥珀框 = 已激活（仅左右两切向灯亮）   ·   白圈 = 灯条中心",
                         W // 2, H - 10, size=16, fg=(214, 220, 232), bg=(12, 15, 22), alpha=175,
                         anchor="cb", pad=(12, 6))
            out = painter.apply()

            if writer is None and args.record:
                rec_path = Path(args.record)
                rec_path.parent.mkdir(parents=True, exist_ok=True)
                fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                writer = cv2.VideoWriter(str(rec_path), fourcc, args.fps, (W, H))
                if not writer.isOpened():
                    raise RuntimeError(f"无法创建视频文件: {rec_path}")
            if writer is not None:
                writer.write(out)
            if not snap_saved and idx >= int(args.fps * 1.5) and raw_dets:
                imwrite(args.snapshot, out)
                snap_saved = True

            if not headless:
                try:
                    cv2.imshow(win, out)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord("q"), ord("Q")):
                        break
                    if key in (ord("s"), ord("S")):
                        p = ROOT / "outputs" / f"task2_snapshot_{idx:05d}.png"
                        imwrite(p, out)
                        print("已保存截图:", p)
                except cv2.error:
                    print("[提示] 当前环境无法弹窗显示，切换为无界面模式继续运行。")
                    headless = True
            if is_sim:
                # 仿真相机 60 Hz 推进，显示/录制降采样到 --fps
                sim.hub_angle += (math.pi / 3.0) / float(args.fps)
            idx += 1
    finally:
        if cap is not None:
            cap.release()
        if writer is not None:
            writer.release()
            print("已保存录制视频:", args.record)
        if not headless:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass

    print(f"完成：处理 {idx} 帧，其中 {det_frames} 帧检出目标；源 = {src_label}")
    if snap_saved:
        print("已保存截图:", args.snapshot)


if __name__ == "__main__":
    main()
