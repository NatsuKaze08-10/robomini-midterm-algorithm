"""任务3：待激活靶位姿解算 + 枪管 yaw/pitch 转角计算（官方 robomini_sim 几何）。

流程：官方相机图像 → 待激活靶 4 灯条中心 PnP(IPPE+LM) → 靶面 6DoF 位姿与靶心世界坐标
→ 计入枪口偏移与重力下坠解算期望云台角 → 相对当前朝向给出枪管需转 Δyaw / Δpitch。

用法：python scripts/task3_pose.py [--team blue|red] [--samples 30]
输出：outputs/task3_位姿标注图.png、outputs/task3_pose.json、outputs/task3_accuracy.json
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "official_sim" / "scripts"))

import numpy as np

from scene_utils import (axis_center_pitch, configure_sim, imwrite, look_at_angles,
                         make_static_sim, scene_target_center)
from ui import (RGB_ACCENT, RGB_DIM, RGB_GOOD, RGB_STANDBY, RGB_WHITE, UiPainter,
                draw_detections, draw_pose_axes)
from robomini_aim.config import OfficialConfig
from robomini_aim.detector import STATE_STANDBY, OfficialDetector
from robomini_aim.geometry import solve_aim_to_point, wrap_pi
from robomini_aim.pose import solve_target_pose


def _los_err_deg(geom, a, b):
    ya, pa = look_at_angles(geom, a)
    yb, pb = look_at_angles(geom, b)
    return abs(math.degrees(wrap_pi(ya - yb))), abs(math.degrees(pa - pb))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--team", default="blue", choices=["blue", "red"])
    ap.add_argument("--seed", type=int, default=21)
    ap.add_argument("--samples", type=int, default=30)
    args = ap.parse_args()
    out_dir = ROOT / "outputs"
    out_dir.mkdir(parents=True, exist_ok=True)

    cfg = OfficialConfig.for_team(args.team)
    geom = cfg.geometry
    K = cfg.camera.K()
    detector = OfficialDetector(cfg.detector)

    # ---------------- 1) 单帧完整演示 ----------------
    pending_idx = 2
    hub_angle = 0.42
    gt = scene_target_center(geom, pending_idx, hub_angle)
    # 云台大致指向该靶但留一点偏角，便于展示"当前朝向 → 期望朝向"的转角
    yaw0, pitch0 = look_at_angles(geom, gt)
    # 云台比目标略偏左/略低：画面中轮盘整体右移，左侧留给 HUD，同时展示非零转角
    yaw = max(-geom.yaw_limit_rad + 0.05, min(geom.yaw_limit_rad - 0.05, yaw0 - 0.215))
    pitch = max(geom.pitch_min_rad + 0.03, min(geom.pitch_max_rad - 0.03, pitch0 - 0.018))
    cfg, sim = make_static_sim(team=args.team, pending=pending_idx, activated=(0, 3),
                               hub_angle=hub_angle, yaw=yaw, pitch=pitch, seed=7)
    frame = sim.render()

    dets = detector.detect(frame)
    standby = [d for d in dets if d.state == STATE_STANDBY]
    if not standby:
        raise RuntimeError("演示帧未检出待激活靶")
    det = max(standby, key=lambda d: d.confidence)
    pose = solve_target_pose(det, K, geom, yaw, pitch, max_reproj_px=2.5)
    if not pose.ok:
        raise RuntimeError(f"PnP 解算失败: {pose.reason}")

    err_vec = pose.center_world - gt
    err_mm = float(np.linalg.norm(err_vec) * 1000.0)
    speed = float(geom.ball_speed_mps)
    yaw_des, pitch_des = solve_aim_to_point(geom, pose.center_world, speed=speed,
                                            init_yaw=yaw, init_pitch=pitch)
    yaw_gt, pitch_gt = solve_aim_to_point(geom, gt, speed=speed,
                                          init_yaw=yaw, init_pitch=pitch)
    delta_yaw = wrap_pi(yaw_des - yaw)
    delta_pitch = pitch_des - pitch
    aim_yaw_err = abs(math.degrees(wrap_pi(yaw_des - yaw_gt)))
    aim_pitch_err = abs(math.degrees(pitch_des - pitch_gt))
    los_yaw_err, los_pitch_err = _los_err_deg(geom, pose.center_world, gt)

    # ---------------- 2) 标注图 ----------------
    img = frame.copy()
    painter = UiPainter(img)
    draw_detections(img, dets, painter, label=True, show_bars=True, show_confidence=True)
    draw_pose_axes(img, pose.rvec, pose.t_cam, K, axis_len=0.075, thickness=2)
    H, W = img.shape[:2]
    P = pose.center_world
    lines = [
        ("PnP：4 灯条中心 → IPPE + LM，输出靶面 6DoF 位姿", RGB_DIM),
        (f"t_cam = [{pose.t_cam[0]:+.4f}, {pose.t_cam[1]:+.4f}, {pose.t_cam[2]:+.4f}] m   "
         f"reproj {pose.reproj_px:.3f} px", RGB_WHITE),
        (f"P_world = ({P[0]:+.4f}, {P[1]:+.4f}, {P[2]:+.4f}) m", RGB_WHITE),
        (f"与真值误差 {err_mm:.2f} mm   （靶面坐标系见图中 RGB 三轴）", RGB_GOOD),
        (f"当前枪管： yaw = {math.degrees(yaw):+.2f}°   pitch = {math.degrees(pitch):+.2f}°", RGB_WHITE),
        (f"期望枪管： yaw = {math.degrees(yaw_des):+.2f}°   pitch = {math.degrees(pitch_des):+.2f}°",
         RGB_ACCENT),
        ("（期望角含枪口偏移与重力下坠补偿）", RGB_DIM),
        (f"枪管需转： Δyaw = {math.degrees(delta_yaw):+.2f}°    Δpitch = {math.degrees(delta_pitch):+.2f}°",
         RGB_STANDBY),
    ]
    painter.panel(lines, x=16, y=14, size=15, line_gap=4,
                  title="任务3 · 待激活靶位姿解算与枪管转角", title_size=21,
                  accent=RGB_GOOD, width=440, pad=(13, 9))
    painter.chip("坐标轴：X 红 / Y 绿(下) / Z 蓝(垂直靶面向里) · 绿框=待激活 · 琥珀框=已激活",
                 16, H - 12, size=15, fg=RGB_DIM, bg=(14, 18, 26), anchor="lb", pad=(10, 6))
    painter.apply()
    imwrite(out_dir / "task3_位姿标注图.png", img)

    result = {
        "team": args.team,
        "scene": {"yaw_deg": round(math.degrees(yaw), 4), "pitch_deg": round(math.degrees(pitch), 4),
                  "hub_angle_rad": hub_angle, "pending_idx": pending_idx, "activated_idx": [0, 3]},
        "detection": {"center_px": [round(float(det.center[0]), 2), round(float(det.center[1]), 2)],
                      "confidence": round(float(det.confidence), 4),
                      "n_bars": len(det.bars)},
        "pose": {
            "center_cam_m": [round(float(v), 5) for v in pose.t_cam],
            "center_world_m": [round(float(v), 5) for v in pose.center_world],
            "theta_rad": round(float(pose.theta), 5),
            "radius_m": round(float(pose.radius_m), 5),
            "reproj_px": round(float(pose.reproj_px), 4),
            "R_cam": [[round(float(v), 5) for v in row] for row in pose.R_cam],
            "rvec": [round(float(v), 5) for v in pose.rvec],
        },
        "ground_truth_center_world_m": [round(float(v), 5) for v in gt],
        "aim": {
            "current_yaw_deg": round(math.degrees(yaw), 4),
            "current_pitch_deg": round(math.degrees(pitch), 4),
            "desired_yaw_deg": round(math.degrees(yaw_des), 4),
            "desired_pitch_deg": round(math.degrees(pitch_des), 4),
            "delta_yaw_deg": round(math.degrees(delta_yaw), 4),
            "delta_pitch_deg": round(math.degrees(delta_pitch), 4),
            "true_desired_yaw_deg": round(math.degrees(yaw_gt), 4),
            "true_desired_pitch_deg": round(math.degrees(pitch_gt), 4),
            "ball_speed_mps": speed,
        },
        "error": {"position_err_mm": round(err_mm, 3),
                  "aim_yaw_err_deg": round(aim_yaw_err, 4),
                  "aim_pitch_err_deg": round(aim_pitch_err, 4),
                  "los_yaw_err_deg": round(los_yaw_err, 4),
                  "los_pitch_err_deg": round(los_pitch_err, 4)},
    }
    (out_dir / "task3_pose.json").write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                             encoding="utf-8")

    print("=== 任务3 单帧解算（官方几何） ===")
    print(f"  检测: 待激活靶中心 ({det.center[0]:.1f}, {det.center[1]:.1f}) px  conf={det.confidence:.3f}  bars={len(det.bars)}")
    print(f"  PnP: t_cam = {np.round(pose.t_cam, 4).tolist()} m  重投影 {pose.reproj_px:.3f} px")
    print(f"  世界系: {np.round(pose.center_world, 4).tolist()} m | 真值 {np.round(gt, 4).tolist()} m | 误差 {err_mm:.2f} mm")
    print(f"  当前 yaw={math.degrees(yaw):+.2f}° pitch={math.degrees(pitch):+.2f}°")
    print(f"  期望 yaw={math.degrees(yaw_des):+.2f}° pitch={math.degrees(pitch_des):+.2f}° "
          f"→ Δyaw={math.degrees(delta_yaw):+.2f}° Δpitch={math.degrees(delta_pitch):+.2f}°")
    print(f"  期望角误差(相对真值): yaw {aim_yaw_err:.4f}° pitch {aim_pitch_err:.4f}°")

    # ---------------- 3) 多姿态精度统计 ----------------
    rng = random.Random(args.seed)
    # 复用同一渲染器（噪声库/暗角缓存），每次只改场景参数
    _, loop_sim = make_static_sim(team=args.team, pending=0, activated=(), hub_angle=0.0,
                                  yaw=0.0, pitch=axis_center_pitch(geom), seed=11)
    pos_errs, z_errs, los_yaws, los_pitches, aim_yaws, aim_pitches, reprojs = [], [], [], [], [], [], []
    missed = 0
    for _ in range(args.samples):
        ai = rng.randrange(5)
        wa = rng.uniform(-math.pi, math.pi)
        n_act = rng.randrange(0, 3)
        others = [i for i in range(5) if i != ai]
        rng.shuffle(others)
        gtp = scene_target_center(geom, ai, wa)
        y0, p0 = look_at_angles(geom, gtp)
        y = max(-geom.yaw_limit_rad + 0.02, min(geom.yaw_limit_rad - 0.02, y0 + rng.uniform(-0.055, 0.055)))
        p = max(geom.pitch_min_rad + 0.02, min(geom.pitch_max_rad - 0.02, p0 + rng.uniform(-0.045, 0.045)))
        configure_sim(loop_sim, cfg, pending=ai, activated=others[:n_act],
                      hub_angle=wa, yaw=y, pitch=p)
        fr = loop_sim.render()
        sb = [d for d in detector.detect(fr) if d.state == STATE_STANDBY]
        if not sb:
            missed += 1
            continue
        d = max(sb, key=lambda x: x.confidence)
        pr = solve_target_pose(d, K, geom, y, p, max_reproj_px=2.5)
        if not pr.ok:
            missed += 1
            continue
        e = pr.center_world - gtp
        pos_errs.append(float(np.linalg.norm(e) * 1000.0))
        z_errs.append(float(e[1] * 1000.0))  # 世界系深度方向为 Y
        ly, lp = _los_err_deg(geom, pr.center_world, gtp)
        los_yaws.append(ly)
        los_pitches.append(lp)
        yd, pd = solve_aim_to_point(geom, pr.center_world, speed=speed, init_yaw=y, init_pitch=p)
        yt, pt = solve_aim_to_point(geom, gtp, speed=speed, init_yaw=y, init_pitch=p)
        aim_yaws.append(abs(math.degrees(wrap_pi(yd - yt))))
        aim_pitches.append(abs(math.degrees(pd - pt)))
        reprojs.append(float(pr.reproj_px))

    acc = {
        "team": args.team,
        "samples_requested": args.samples,
        "samples_valid": len(pos_errs),
        "missed": missed,
        "position_err_mm": {"mean": round(float(np.mean(pos_errs)), 3),
                            "max": round(float(np.max(pos_errs)), 3)},
        "depth_err_y_mm": {"mean": round(float(np.mean(z_errs)), 3),
                           "std": round(float(np.std(z_errs)), 3)},
        "aim_yaw_err_deg": {"mean": round(float(np.mean(aim_yaws)), 4),
                            "max": round(float(np.max(aim_yaws)), 4)},
        "aim_pitch_err_deg": {"mean": round(float(np.mean(aim_pitches)), 4),
                              "max": round(float(np.max(aim_pitches)), 4)},
        "los_yaw_err_deg": {"mean": round(float(np.mean(los_yaws)), 4),
                            "max": round(float(np.max(los_yaws)), 4)},
        "los_pitch_err_deg": {"mean": round(float(np.mean(los_pitches)), 4),
                              "max": round(float(np.max(los_pitches)), 4)},
        "reproj_err_px": {"mean": round(float(np.mean(reprojs)), 3),
                          "max": round(float(np.max(reprojs)), 3)},
    }
    (out_dir / "task3_accuracy.json").write_text(json.dumps(acc, ensure_ascii=False, indent=2),
                                                 encoding="utf-8")
    print(f"=== 任务3 多姿态精度（{args.samples} 组随机位姿，官方几何） ===")
    print(f"  有效 {acc['samples_valid']}/{args.samples}（漏检/失败 {missed}）")
    print(f"  三维位置误差   平均 {acc['position_err_mm']['mean']:.2f} mm  最大 {acc['position_err_mm']['max']:.2f} mm"
          f"（深度方向 Y 均值 {acc['depth_err_y_mm']['mean']:+.2f} mm，标准差 {acc['depth_err_y_mm']['std']:.2f} mm）")
    print(f"  视线角误差     yaw 平均 {acc['los_yaw_err_deg']['mean']:.4f}° 最大 {acc['los_yaw_err_deg']['max']:.4f}°；"
          f"pitch 平均 {acc['los_pitch_err_deg']['mean']:.4f}° 最大 {acc['los_pitch_err_deg']['max']:.4f}°")
    print(f"  期望枪管角误差 yaw 平均 {acc['aim_yaw_err_deg']['mean']:.4f}° 最大 {acc['aim_yaw_err_deg']['max']:.4f}°；"
          f"pitch 平均 {acc['aim_pitch_err_deg']['mean']:.4f}° 最大 {acc['aim_pitch_err_deg']['max']:.4f}°")
    print(f"  重投影误差     平均 {acc['reproj_err_px']['mean']:.3f} px  最大 {acc['reproj_err_px']['max']:.3f} px")


if __name__ == "__main__":
    main()
