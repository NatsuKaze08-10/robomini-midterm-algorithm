"""任务1：灯效识别与标注（静态图像，官方 robomini_sim 几何/灯条外观）。

用法：
  python scripts/task1_detect_image.py                       # 红方灯色，官方几何离线渲染场景（非 Gazebo）
  python scripts/task1_detect_image.py --team blue           # 蓝方灯色
  python scripts/task1_detect_image.py --image some.png      # 标注任意真实图片/录像抽帧
输出（outputs/）：
  task1_输入图像[_蓝方].png、task1_标注结果[_蓝方].png、task1_对比图[_蓝方].png、task1_detection[_蓝方].json
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "official_sim" / "scripts"))

import numpy as np

from scene_utils import imread, imwrite, make_static_sim
from ui import (RGB_DIM, RGB_GOOD, RGB_STANDBY, RGB_WHITE, UiPainter, draw_detections)
from robomini_aim.config import DetectorConfig
from robomini_aim.detector import STATE_ACTIVATED, STATE_STANDBY, OfficialDetector


def annotate_static(frame: np.ndarray, dets, team: str, title: str) -> np.ndarray:
    out = frame.copy()
    H, W = out.shape[:2]
    painter = UiPainter(out)
    draw_detections(out, dets, painter, label=True, show_bars=True, show_confidence=True)

    n_sb = sum(1 for d in dets if d.state == STATE_STANDBY)
    n_act = sum(1 for d in dets if d.state == STATE_ACTIVATED)
    team_cn = "红方（红色灯条）" if team == "red" else "蓝方（蓝色灯条）"
    lines = [
        (f"队伍灯色：{team_cn}    方法：HSV 灯条分割 → 连通域几何筛选 → 同靶聚簇 → 4 灯 / 2 灯状态分类",
         RGB_DIM),
        (f"检出 {len(dets)} 个目标：待激活 {n_sb} 个（4 条灯全亮，当前唯一有效靶） · "
         f"已激活 {n_act} 个（仅 2 条切向灯亮，重复命中无效） · 未选中靶四灯全灭不检出", RGB_WHITE),
        ("标注：绿框=待激活 · 琥珀框=已激活 · 白点/白框=灯条中心与轮廓 · 十字圆环=靶心 · 标签=状态 + 置信度",
         RGB_STANDBY),
    ]
    painter.panel(lines, x=16, y=10, size=17, line_gap=4, title=title, title_size=22,
                  accent=RGB_GOOD, width=W - 56, pad=(14, 9))
    return painter.apply()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default=None, help="输入图片路径（缺省时渲染官方几何离线测试图，非 Gazebo）")
    ap.add_argument("--team", default="red", choices=["red", "blue"])
    ap.add_argument("--out-dir", default=str(ROOT / "outputs"))
    args = ap.parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    suffix = "" if args.team == "red" else "_蓝方"

    if args.image:
        frame = imread(args.image)
        det_cfg = DetectorConfig(team=args.team)
        meta = {"source": "image", "path": str(args.image)}
        source_desc = "任意输入图像"
    else:
        # 官方几何场景：靶位 1 待激活，靶位 0/3 已激活，其余四灯全灭；
        # 云台指向机关轴心，5 个靶均在 60°×35° 视场内。
        cfg, sim = make_static_sim(team=args.team, pending=1, activated=(0, 3),
                                   hub_angle=0.32, yaw=0.0, seed=7)
        frame = sim.render()
        det_cfg = cfg.detector
        meta = {
            "source": "official_geometry_offline_scene",
            "gimbal": {"yaw_rad": sim.yaw, "pitch_rad": round(sim.pitch, 5)},
            "hub_angle_rad": sim.hub_angle,
            "pending_idx": 1, "activated_idx": [0, 3], "inactive_idx": [2, 4],
            "camera": {"width": cfg.camera.width, "height": cfg.camera.height,
                       "fx": cfg.camera.fx, "fy": cfg.camera.fy,
                       "cx": cfg.camera.cx, "cy": cfg.camera.cy},
        }
        source_desc = "官方几何离线渲染场景（非 Gazebo）"

    dets = OfficialDetector(det_cfg).detect(frame)
    annotated = annotate_static(frame, dets, args.team, "任务1 · 能量机关灯效识别与标注")

    raw_path = out_dir / f"task1_输入图像{suffix}.png"
    res_path = out_dir / f"task1_标注结果{suffix}.png"
    comp_path = out_dir / f"task1_对比图{suffix}.png"
    json_path = out_dir / f"task1_detection{suffix}.json"
    imwrite(raw_path, frame)
    imwrite(res_path, annotated)
    imwrite(comp_path, np.vstack([frame, annotated]))

    team_cn = "红方" if args.team == "red" else "蓝方"
    n_sb = sum(1 for d in dets if d.state == STATE_STANDBY)
    n_act = sum(1 for d in dets if d.state == STATE_ACTIVATED)
    rec = {
        "team": args.team,
        "source": source_desc,
        "scene": meta,
        "summary": {"n_detected": len(dets), "n_standby": n_sb, "n_activated": n_act},
        "detections": [d.to_dict() for d in dets],
    }
    json_path.write_text(json.dumps(rec, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"[{team_cn}] 检出 {len(dets)} 个目标（待激活 {n_sb}、已激活 {n_act}）：")
    for d in dets:
        print(f"  - {d.state:9s} 中心=({d.center[0]:.1f},{d.center[1]:.1f})px "
              f"bbox={[round(v, 1) for v in d.bbox]} 置信度={d.confidence:.3f} 灯条数={len(d.bars)}")
    print("已保存：", raw_path)
    print("已保存：", res_path)
    print("已保存：", json_path)


if __name__ == "__main__":
    main()
