"""任务4：在官方 robomini_sim 协议离线验证台上自动完成四阶段击打并录制演示视频（非 Gazebo）。

运行环境：`official_sim/scripts/offline_mock_sim.py` 的 `MockRuneSim` —— 与官方
tianze-dev/robomini_sim 的相机内参/外参、靶灯几何、云台伺服、弹道命中、规则与分值一致
（纯 Python + OpenCV 软件在环，无需 ROS 2 / Gazebo；本脚本仅用于离线回归，真实 Gazebo 结果见 outputs/real_gazebo_result.*）。控制端为官方适配包
`robomini_aim.controller.OfficialAimController`：只吃图像 + 云台反馈 + `/rune/hit` 回执，
**不读取 /rune/state 等裁判真值**。

用法：
  python scripts/task4_run_sim.py                            # 四阶段完整运行 + 录制视频
  python scripts/task4_run_sim.py --seed 7 --team red --record demo/算法演示视频.mp4
  python scripts/task4_run_sim.py --no-record --max-seconds 30   # 快速冒烟
输出：demo/算法演示视频.mp4、outputs/sim_result.json、outputs/sim_stage{1..4}_帧.png
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "official_sim" / "scripts"))
sys.path.insert(0, str(ROOT))

import cv2
import numpy as np

from scene_utils import imwrite, mock
from ui import (RGB_ACCENT, RGB_ACTIVATED, RGB_DIM, RGB_GOOD, RGB_STANDBY, RGB_WARN,
                RGB_WHITE, UiPainter, draw_detections)
from robomini_aim.config import OfficialConfig
from robomini_aim.controller import OfficialAimController
from robomini_aim.detector import STATE_ACTIVATED, STATE_STANDBY
from robomini_aim.geometry import project_world

MODE_CN = {"fixed": "固定靶", "random_fixed": "随机固定靶", "small": "小能量机关", "big": "大能量机关"}
MODE_DESC = {
    "fixed": "不旋转；待激活靶持续显示，命中后随机换下一个（不超时换靶）",
    "random_fixed": "不旋转；3 s 未命中自动切换待激活靶",
    "small": "匀速旋转 ω = π/3 rad/s ≈ 60°/s；3 s 未命中切换",
    "big": "周期变速 spd(t)=a·sin(ωt)+2.090−a（a∈[0.780,1.045]，ω∈[1.884,2.000]）；3 s 未命中切换",
}
STATE_CN = {
    "SEARCH": "SEARCH · 搜索待激活靶（四灯全亮）",
    "LOCK": "LOCK · 连续帧确认目标",
    "AIM": "AIM · 位姿解算 · ω 估计 · 预测 · 云台跟踪",
    "VERIFY": "VERIFY · 开火后等待 /rune/hit 回执",
}
STATE_COLOR = {"SEARCH": RGB_DIM, "LOCK": RGB_ACCENT, "AIM": RGB_ACCENT, "VERIFY": RGB_STANDBY}
HITS_REQUIRED = 5
STAGES_TOTAL = 4
ASSESS_MAX = 10 * STAGES_TOTAL


def put_toast(toast_holder: list, text: str, rgb, t: float, ttl: float) -> None:
    toast_holder[0] = {"text": text, "rgb": rgb, "t0": t, "ttl": ttl}


def draw_overlay(frame: np.ndarray, cfg: OfficialConfig, sim: mock.MockRuneSim,
                 ctrl: OfficialAimController, out, toast_holder: list, t: float) -> np.ndarray:
    img = frame.copy()
    H, W = img.shape[:2]
    geom = cfg.geometry
    dbg = out.debug or {}
    painter = UiPainter(img)

    # 检测标注（官方 TargetDetection：四角靶框 / 灯条轮廓与中心 / 待激活-已激活标签）
    dets = ctrl.last_targets
    draw_detections(img, dets, painter, label=True, show_bars=True, show_confidence=True)

    # 预测开火瞬间靶心（黄色 ×）
    P_pred = dbg.get("P_pred")
    if P_pred is not None:
        P_pred = np.asarray(P_pred, dtype=np.float64)
        u, v, zc = project_world(geom, sim.yaw, sim.pitch, P_pred, sim.K)
        if zc > 0.2 and math.isfinite(u) and math.isfinite(v) and 0 <= u < W and 0 <= v < H:
            px, py = int(round(u)), int(round(v))
            yc = (60, 220, 255)  # BGR 黄
            cv2.drawMarker(img, (px, py), yc, cv2.MARKER_TILTED_CROSS, 16, 2, cv2.LINE_AA)
            cv2.circle(img, (px, py), 8, yc, 1, cv2.LINE_AA)

    # 枪管光轴中心（屏幕中心附近）
    cx, cy = int(round(sim.K[0, 2])), int(round(sim.K[1, 2]))
    cv2.drawMarker(img, (cx, cy), (230, 230, 230), cv2.MARKER_CROSS, 14, 1, cv2.LINE_AA)
    if out.state == "VERIFY" or out.fire:
        cv2.circle(img, (cx, cy), 30, (80, 235, 255), 3, cv2.LINE_AA)
        cv2.circle(img, (cx, cy), 18, (255, 255, 255), 2, cv2.LINE_AA)

    # ---------------- 左侧 HUD ----------------
    n_sb = sum(1 for d in dets if d.state == STATE_STANDBY)
    n_act = sum(1 for d in dets if d.state == STATE_ACTIVATED)
    team_cn = "红方" if geom.team == "red" else "蓝方"
    mode_cn = MODE_CN.get(sim.mode, sim.mode)
    st_col = STATE_COLOR.get(out.state, RGB_WHITE)
    stage_no = min(sim.stage_idx + 1, STAGES_TOTAL)
    lines = [
        (f"阶段 {stage_no}/{STAGES_TOTAL} · {mode_cn}    官方分 {sim.score}/{5 * sum(sim.scores.values())}", RGB_ACCENT),
        (STATE_CN.get(out.state, out.state), st_col, 19),
        (f"待激活 {n_sb} · 已激活 {n_act} · 本阶段命中 {min(sim.stage_hits, HITS_REQUIRED)}/{HITS_REQUIRED}", RGB_WHITE),
        (f"发射 {sim.shots_fired} · 有效命中 {sim.hits_total} · 脱靶 {sim.misses_total} · {team_cn}", RGB_DIM),
    ]
    pose = dbg.get("pose") if dbg.get("pose_ok") else None
    yaw_deg = math.degrees(sim.yaw)
    pitch_deg = math.degrees(sim.pitch)
    if pose is not None:
        P = pose["center_world"]
        lines.append(("─" * 28, (70, 82, 100)))
        lines.append((f"靶心 x={P[0]:+.3f} y={P[1]:+.3f} z={P[2]:.3f} m  重投影 {pose['reproj_px']:.2f}px", RGB_WHITE))
        if out.state == "AIM" and dbg.get("aim_err") is not None:
            ydes = math.degrees(dbg["yaw_des"])
            pdes = math.degrees(dbg["pitch_des"])
            if sim.mode in ("small", "big"):
                lines.append((f"ω={dbg.get('omega', 0.0):+.3f} rad/s  T_hit={dbg.get('t_hit', 0.0) * 1000:.0f} ms  "
                              f"超前 {math.degrees(dbg.get('omega_use', 0.0) * dbg.get('t_hit', 0.0)):+.2f}°", RGB_WHITE))
            else:
                lines.append(("固定靶：ω 门限内视为 0，不启用提前量", RGB_DIM))
            lines.append((f"yaw   {yaw_deg:+.2f}° → {ydes:+.2f}°   (Δ {math.degrees(dbg['yaw_err']):+.2f}°)", RGB_STANDBY))
            lines.append((f"pitch {pitch_deg:+.2f}° → {pdes:+.2f}°   (Δ {math.degrees(dbg['pitch_err']):+.2f}°)", RGB_STANDBY))
            ff = dbg.get("ff", [0.0, 0.0])
            lines.append((f"前馈 yaw {ff[0]:+.2f} / pitch {ff[1]:+.2f} rad/s  瞄准误差 {dbg.get('aim_err', 0.0):.4f} rad", RGB_DIM))
    else:
        lines.append((f"枪管 yaw {yaw_deg:+.2f}°   pitch {pitch_deg:+.2f}°", RGB_DIM))
        if out.state in ("SEARCH", "LOCK"):
            lines.append(("搜索/确认中：云台保持指向机关轴心，等待新待激活靶出现", RGB_DIM))
    painter.panel(lines, x=16, y=12, size=17, line_gap=5, width=470, alpha=180,
                  title="机甲杯 · 离线协议验证台（非 Gazebo）", title_size=22, accent=st_col)

    # ---------------- 右侧：四阶段进度 ----------------
    prog = [("四阶段进度（每阶段 5 靶各有效命中一次）", RGB_DIM)]
    recs = {int(r["stage"]): r for r in sim.stage_records}
    for k, mode in enumerate(mock.MODES):
        name = f"阶段{k + 1} {MODE_CN[mode]}"
        if k in recs:
            r = recs[k]
            prog.append((f"√ {name}  +10 分  {r['hits']}/{HITS_REQUIRED} 靶  {r['duration_s']:.2f}s", RGB_GOOD))
        elif k == sim.stage_idx and not sim.all_done:
            prog.append((f"● {name}  {min(sim.stage_hits, HITS_REQUIRED)}/{HITS_REQUIRED} 进行中", RGB_ACCENT))
        else:
            prog.append((f"○ {name}  待开始", RGB_DIM))
    assess_score = 10 * len(recs)
    prog.append((f"考核折算 {assess_score}/{ASSESS_MAX}    官方 auto 分 {sim.score}", RGB_WHITE))
    painter.panel(prog, x=W - 16, y=12, size=17, line_gap=6, width=360, alpha=180, anchor="rt",
                  title="阶段进度", title_size=21, title_color=RGB_WHITE)

    # ---------------- 底部图例 ----------------
    painter.chip("绿框 = 待激活（四灯全亮，唯一有效靶）  ·  琥珀框 = 已激活（仅两切向灯亮）  ·  黄 × = 提前量预测开火瞬间靶心  ·  中心十字 = 枪管光轴",
                 W // 2, H - 10, size=15, fg=(214, 220, 232), bg=(12, 15, 22), alpha=175,
                 anchor="cb", pad=(12, 5))

    # ---------------- 事件提示 toast ----------------
    tt = toast_holder[0] if toast_holder else None
    if tt is not None:
        age = t - tt["t0"]
        if 0 <= age <= tt["ttl"]:
            painter.chip(tt["text"], W // 2, 14, size=22, fg=RGB_WHITE, bg=tt["rgb"], alpha=238,
                         anchor="ct", pad=(16, 8), bold=True)
    return painter.apply()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--team", default="red", choices=["red", "blue"])
    ap.add_argument("--record", default=str(ROOT / "demo" / "算法演示视频.mp4"))
    ap.add_argument("--no-record", action="store_true")
    ap.add_argument("--result", default=str(ROOT / "outputs" / "sim_result.json"))
    ap.add_argument("--snapshot-dir", default=str(ROOT / "outputs"))
    ap.add_argument("--max-seconds", type=float, default=120.0)
    ap.add_argument("--freeze-seconds", type=float, default=1.5, help="全部完成后保持画面的时长")
    args = ap.parse_args()

    cfg = OfficialConfig.for_team(args.team)
    sim = mock.MockRuneSim(cfg, seed=args.seed, control_mode="auto")
    ctrl = OfficialAimController(cfg)
    dt = sim.dt

    result_path = Path(args.result)
    snap_dir = Path(args.snapshot_dir)
    snap_dir.mkdir(parents=True, exist_ok=True)
    record_path = None if args.no_record else Path(args.record)
    if record_path is not None:
        record_path.parent.mkdir(parents=True, exist_ok=True)

    writer = None
    frames = 0
    freeze_frames = 0
    freeze_need = int(round(args.freeze_seconds / dt))
    hit_seen = 0
    toast_holder: list = [None]
    saved_stages = set()
    done_toast = False
    last_out = None
    last_state = ""
    t_wall0 = time.time()

    while not sim.all_done and sim.t < args.max_seconds:
        frame = sim.render()
        out = ctrl.step(frame, sim.t, sim.gimbal_state())
        last_out = out
        sim.apply_command(out, sim.t)
        n_ev0 = len(sim.hit_events)
        sim.integrate(sim.t)
        # 裁判回执：仅 /rune/hit 事件（有效命中 valid=True 才通知；漏靶/脱靶无事件）
        for ev in sim.hit_events[n_ev0:]:
            if ev.get("valid"):
                ctrl.notify_hit(True, int(ev["target"]), int(ev["score"]))
                put_toast(toast_holder, f"有效命中！靶位 #{int(ev['target']) + 1} +{ev['score']} 分", RGB_GOOD, sim.t, 0.85)
                if ev.get("stage_completed"):
                    put_toast(toast_holder, f"{MODE_CN[ev['mode']]} 完成！本阶段 +50 考核分", RGB_STANDBY, sim.t, 1.6)
            elif ev.get("reason") in ("already_active", "not_pending"):
                ctrl.notify_hit(False, int(ev["target"]), 0)
                put_toast(toast_holder, "无效命中（非待激活靶），重新搜索…", RGB_WARN, sim.t, 0.9)
        sim.t += dt

        if out.state != last_state:
            last_state = out.state
        img = draw_overlay(frame, cfg, sim, ctrl, out, toast_holder, sim.t)

        if writer is None and record_path is not None:
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            writer = cv2.VideoWriter(str(record_path), fourcc, 1.0 / dt, (img.shape[1], img.shape[0]))
            if not writer.isOpened():
                raise RuntimeError(f"无法创建视频: {record_path}")
        if writer is not None:
            writer.write(img)
        frames += 1

        # 每阶段保存一张带完整 HUD 的截图（AIM 稳定跟踪 + 本阶段已有命中）
        k = sim.stage_idx
        if (k not in saved_stages and sim.stage_hits >= 2 and out.state == "AIM"
                and out.debug.get("pose_ok") and out.debug.get("omega_ready")
                and out.debug.get("aim_err") is not None and out.debug["aim_err"] < 0.02):
            p = snap_dir / f"sim_stage{k + 1}_帧.png"
            imwrite(p, img)
            saved_stages.add(k)

    if sim.all_done:
        put_toast(toast_holder, f"四阶段全部完成！考核折算 {ASSESS_MAX}/{ASSESS_MAX} 分 · 官方 auto 分 {sim.score}",
                  RGB_GOOD, sim.t, 1.5)
        # 定格收尾
        frame = sim.render()
        while freeze_frames < freeze_need:
            img = draw_overlay(frame, cfg, sim, ctrl, last_out, toast_holder, sim.t)
            if writer is not None:
                writer.write(img)
            frames += 1
            sim.t += dt
            freeze_frames += 1

    if writer is not None:
        writer.release()

    wall = time.time() - t_wall0
    recs = list(sim.stage_records)
    stage_records = []
    for r in recs:
        stage_records.append({
            "stage": int(r["stage"]) + 1,
            "mode": r["mode"],
            "name": MODE_CN.get(r["mode"], r["mode"]),
            "desc": MODE_DESC.get(r["mode"], ""),
            "hits": int(r["hits"]),
            "hits_required": HITS_REQUIRED,
            "shots_fired": int(r["shots"]),
            "misses": int(r.get("misses", 0)),
            "duration_s": round(float(r["duration_s"]), 3),
            "official_score": int(r["score"]),
            "assessment_score": 10,
            "completed": int(r["hits"]) >= HITS_REQUIRED,
        })
    valid_res = [e["residual_m"] for e in sim.hit_events if e.get("valid") and e.get("residual_m") is not None]
    result = {
        "generated_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "team": args.team,
        "seed": args.seed,
        "control_mode": "auto",
        "environment": "official_protocol_mock (official_sim/scripts/offline_mock_sim.py)",
        "is_real_gazebo": False,
        "environment_note": "纯 Python/OpenCV 离线协议验证台；仅用于离线回归，真实 Gazebo 结果见 outputs/real_gazebo_result.json 与 outputs/real_gazebo_20261218/。",
        "sim_setup": {
            "dt_s": round(dt, 6),
            "camera": {"width": cfg.camera.width, "height": cfg.camera.height,
                       "fx": cfg.camera.fx, "fy": cfg.camera.fy,
                       "cx": cfg.camera.cx, "cy": cfg.camera.cy, "hfov_deg": 60.0},
            "target_radius_m": cfg.geometry.target_radius_m,
            "axis": list(cfg.geometry.axis),
            "bar_ring_radius_m": cfg.geometry.bar_ring_radius_m,
            "hit_radius_m": cfg.geometry.hit_radius_m,
            "ball_speed_mps": cfg.geometry.ball_speed_mps,
            "gravity_mps2": cfg.geometry.gravity_mps2,
            "per_hit_scores": sim.scores,
            "stages": [{"stage": k + 1, "mode": m, "name": MODE_CN[m], "desc": MODE_DESC[m]}
                       for k, m in enumerate(mock.MODES)],
        },
        "assessment": {
            "score": 10 * len(recs),
            "score_max": ASSESS_MAX,
            "rule": "每阶段 5 个不同靶各有效命中一次即完成，10 分/阶段",
        },
        "official_auto": {
            "score": int(sim.score),
            "score_max": 5 * int(sum(sim.scores.values())),
        },
        "totals": {
            "stages_completed": len(recs),
            "stages_total": STAGES_TOTAL,
            "shots_fired": int(sim.shots_fired),
            "shots_hit": int(sim.hits_total),
            "invalid_hits": int(sim.invalid_hits),
            "misses": int(sim.misses_total),
            "accuracy": round(sim.hits_total / max(1, sim.shots_fired), 4),
            "sim_time_s": round(sim.t, 2),
            "video_frames": frames,
            "video_fps": round(1.0 / dt, 1),
            "render_wall_time_s": round(wall, 1),
            "all_done": bool(sim.all_done),
        },
        "hit_residual_m": {
            "mean": round(float(np.mean(valid_res)), 4) if valid_res else None,
            "max": round(float(np.max(valid_res)), 4) if valid_res else None,
            "note": "弹丸过靶面时距靶心径向距离，命中门限 0.1175 m",
        },
        "stage_records": stage_records,
        "events": sim.hit_events,
        "video": None if record_path is None else str(record_path),
    }
    result_path.parent.mkdir(parents=True, exist_ok=True)
    result_path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    print("=" * 78)
    print(f"离线协议验证台结束（非 Gazebo）：考核折算 {result['assessment']['score']}/{ASSESS_MAX} | 官方 auto {sim.score}/{result['official_auto']['score_max']} | "
          f"阶段 {len(recs)}/{STAGES_TOTAL} | 发射 {sim.shots_fired}，命中 {sim.hits_total}，脱靶 {sim.misses_total} | "
          f"仿真 {sim.t:.2f} s | 实际耗时 {wall:.1f} s | 视频 {frames} 帧")
    for r in stage_records:
        print(f"  阶段{r['stage']} {r['name']:<10s} 命中 {r['hits']}/{r['hits_required']}  发射 {r['shots_fired']}  "
              f"用时 {r['duration_s']:.2f} s  官方分 {r['official_score']}  考核 +{r['assessment_score']}")
    if valid_res:
        print(f"  命中落点残差：均值 {np.mean(valid_res) * 1000:.1f} mm / 最大 {np.max(valid_res) * 1000:.1f} mm（门限 117.5 mm）")
    if record_path is not None:
        print("演示视频:", record_path)
    print("结果文件:", result_path)
    print("=" * 78)


if __name__ == "__main__":
    main()
