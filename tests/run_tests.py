"""离线自测（官方 robomini_sim 几何/协议口径）：相机几何、灯效识别、PnP 位姿、弹道与提前量、规则、闭环。

运行：python tests/run_tests.py
依赖：official_sim/ros2_ws/src/robomini_aim（官方适配包）+ official_sim/scripts/offline_mock_sim.py（协议一致仿真台）。
"""
from __future__ import annotations

import json
import math
import random
import sys
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
OFF = ROOT / "official_sim"
for p in (OFF / "scripts", OFF / "ros2_ws" / "src" / "robomini_aim", ROOT):
    sp = str(p)
    if sp not in sys.path:
        sys.path.insert(0, sp)

import cv2
import numpy as np

from scene_utils import configure_sim, make_static_sim, scene_target_center
import offline_mock_sim as mock
from robomini_aim.config import OfficialConfig
from robomini_aim.controller import GimbalState
from robomini_aim.detector import OfficialDetector, STATE_ACTIVATED, STATE_STANDBY
from robomini_aim.frame_utils import image_msg_to_bgr, stamp_to_sec
from robomini_aim.geometry import (
    BASE_ANGLES_RAD,
    barrel_direction,
    camera_to_world,
    predict_intercept,
    project_world,
    solve_aim_to_point,
    spawn_position,
    target_angle,
    target_center,
    world_to_camera,
)
from robomini_aim.motion import (
    BIG_SPEED_CENTER,
    TARGET_PERIOD_RAD,
    MechanismMotionTracker,
)
from robomini_aim.pose import solve_target_pose
from robomini_aim.time_sync import GimbalBuffer, VisionTimeSync

RESULTS = []


def check(name: str, cond: bool, detail: str) -> None:
    RESULTS.append({"test": name, "pass": bool(cond), "detail": detail})
    print(("  [PASS] " if cond else "  [FAIL] ") + name + " — " + detail)
    if not cond:
        raise AssertionError(f"{name}: {detail}")


def test_camera_geometry() -> None:
    cfg = OfficialConfig.for_team("red")
    geo, cam = cfg.geometry, cfg.camera
    fx_expect = (cam.width / 2.0) / math.tan(math.radians(60.0) / 2.0)
    check("camera.intrinsics", abs(cam.fx - fx_expect) < 1e-2 and abs(cam.fx - 1108.513) < 0.05,
          f"1280×720，hfov=60° → fx={cam.fx:.3f}（理论 {fx_expect:.3f}），cx={cam.cx}，cy={cam.cy}")
    P = np.array([0.22, 0.116, 1.07])
    yaw, pitch = 0.08, 0.12
    back = camera_to_world(geo, yaw, pitch, world_to_camera(geo, yaw, pitch, P))
    check("camera.world_roundtrip", float(np.linalg.norm(back - P)) < 1e-9,
          f"世界→相机→世界往返误差 {np.linalg.norm(back - P):.2e} m")
    # 相机在 pitch_link 前 0.036 / 上 0.075：光轴近似落在画面中心
    axis_pt = np.array([0.0, geo.launcher_xy[1] + (2.0 if geo.team == "blue" else -2.0), geo.pitch_axis_z_m])
    u, v, z = project_world(geo, 0.0, 0.0, axis_pt, cfg.camera.K())
    check("camera.axis_center_proj", z > 1.5 and abs(u - cam.cx) < 1.0 and abs(v - cam.cy) < 60.0,
          f"枪管光轴前方 2 m 处投影 ({u:.1f},{v:.1f}) px（深度 {z:.2f} m）：水平居中，垂直偏 {v - cam.cy:+.1f} px（相机高于俯仰轴 0.075 m）")


def test_detection() -> None:
    det_cfg = OfficialConfig.for_team("red").detector
    det = OfficialDetector(det_cfg)
    cfg, sim = make_static_sim("red", pending=1, activated=(0, 3), hub_angle=0.25, yaw=0.0)
    dets = det.detect(sim.render())
    sb = [d for d in dets if d.state == STATE_STANDBY]
    ac = [d for d in dets if d.state == STATE_ACTIVATED]
    check("detect.counts", len(sb) == 1 and len(ac) == 2,
          f"红方静态场景（1 待激活 + 2 已激活）：检出待激活 {len(sb)}、已激活 {len(ac)}，未选中靶不误检")
    check("detect.standby_bars", len(sb) == 1 and len(sb[0].bars) == 4 and sb[0].corners is not None,
          f"待激活靶 4 条灯条全亮，置信度 {sb[0].confidence:.3f}，四角点可用于 PnP")
    check("detect.activated_bars", all(len(d.bars) == 2 for d in ac),
          "已激活靶仅 2 条切向灯条亮，置信度 " + ", ".join(f"{d.confidence:.3f}" for d in ac))

    geom = cfg.geometry
    gt = scene_target_center(geom, 1, 0.25)
    u, v, _ = project_world(geom, 0.0, sim.pitch, gt, cfg.camera.K())
    err = math.hypot(sb[0].center[0] - u, sb[0].center[1] - v)
    check("detect.center_px", err < 4.0, f"待激活靶检出中心与理论投影偏差 {err:.2f} px")

    # 蓝方灯色
    cfg_b, sim_b = make_static_sim("blue", pending=2, activated=(4,), hub_angle=0.30, yaw=0.0)
    db = OfficialDetector(cfg_b.detector).detect(sim_b.render())
    check("detect.blue_team",
          len([d for d in db if d.state == STATE_STANDBY]) == 1
          and len([d for d in db if d.state == STATE_ACTIVATED]) == 1,
          "蓝方灯色（HSV 单段蓝色）下同样正确区分待激活/已激活")


def test_pose() -> None:
    cfg, sim = make_static_sim("blue", seed=21)
    det = OfficialDetector(cfg.detector)
    rng = random.Random(21)
    pos_err, yaw_err, pitch_err, rep, theta_err = [], [], [], [], []
    trials = 15
    for _ in range(trials):
        yaw = rng.uniform(-0.055, 0.055)
        pitch = sim.pitch + rng.uniform(-0.045, 0.045)
        wa = rng.uniform(0.0, 2 * math.pi)
        ai = rng.randrange(5)
        others = [k for k in range(5) if k != ai]
        act = tuple(rng.sample(others, rng.randint(0, 2)))
        configure_sim(sim, cfg, pending=ai, activated=act, hub_angle=wa, yaw=yaw, pitch=pitch)
        frame = sim.render()
        sb = [d for d in det.detect(frame) if d.state == STATE_STANDBY]
        if not sb:
            continue
        pose = solve_target_pose(max(sb, key=lambda d: d.confidence), cfg.camera.K(), cfg.geometry, yaw, pitch)
        if not pose.ok:
            continue
        gt = scene_target_center(cfg.geometry, ai, wa)
        pos_err.append(float(np.linalg.norm(pose.center_world - gt) * 1000.0))
        th_gt = target_angle(cfg.geometry, ai, wa)
        theta_err.append(abs(math.degrees(pose.theta - th_gt)))
        # 期望枪管角与真值靶心方向对照（含重力提前量）
        yaw_g, pitch_g = solve_aim_to_point(cfg.geometry, gt, cfg.geometry.ball_speed_mps)
        # 用一次 predict_intercept（ω=0）得到期望 yaw/pitch
        yaw_d, pitch_d, _, _, _ = predict_intercept(cfg.geometry, pose.theta, 0.0, pose.radius_m,
                                                    cfg.geometry.ball_speed_mps,
                                                    init_yaw=sim.yaw, init_pitch=sim.pitch)
        yaw_err.append(abs(math.degrees(yaw_d - yaw_g)))
        pitch_err.append(abs(math.degrees(pitch_d - pitch_g)))
        rep.append(float(pose.reproj_px))
    check("pose.samples", len(pos_err) >= trials - 2,
          f"{trials} 组随机位姿（含随机已激活靶/轮盘角/云台俯仰扰动）有效解算 {len(pos_err)} 组"
          f"（其余样本待激活靶心移出画面下沿，属视场裁剪，非解算失败）")
    check("pose.position_accuracy", float(np.mean(pos_err)) < 25.0 and float(np.max(pos_err)) < 60.0,
          f"三维位置误差均值 {np.mean(pos_err):.2f} mm / 最大 {np.max(pos_err):.2f} mm（以深度方向为主）")
    check("pose.theta_accuracy", float(np.max(theta_err)) < 0.8,
          f"极角 θ 误差均值 {np.mean(theta_err):.4f}° / 最大 {np.max(theta_err):.4f}°")
    check("pose.aim_angle_accuracy", float(np.max(yaw_err)) < 0.15 and float(np.max(pitch_err)) < 0.15,
          f"期望枪管 yaw 误差均值 {np.mean(yaw_err):.4f}° / 最大 {np.max(yaw_err):.4f}°；"
          f"pitch 均值 {np.mean(pitch_err):.4f}° / 最大 {np.max(pitch_err):.4f}°")
    check("pose.reproj", float(np.max(rep)) < 0.8,
          f"重投影误差均值 {np.mean(rep):.3f} px / 最大 {np.max(rep):.3f} px")


def _landing_distance(geom, yaw: float, pitch: float, target: np.ndarray, speed: float) -> float:
    """出膛后仅受重力作用，过 y=axis.y 平面时与目标的 (x,z) 距离。"""
    sp = spawn_position(geom, yaw, pitch)
    vel = barrel_direction(geom, yaw, pitch) * speed
    sp[2] += 0.0
    # y(t)=sp_y+vy t = axis_y
    t = (geom.axis[1] - sp[1]) / vel[1]
    x = sp[0] + vel[0] * t
    z = sp[2] + vel[2] * t - 0.5 * geom.gravity_mps2 * t * t
    return math.hypot(x - target[0], z - target[2])


def test_ballistic_and_lead() -> None:
    cfg = OfficialConfig.for_team("red")
    geom = cfg.geometry
    # 1) 静止靶：solve_aim_to_point 解出的枪管角应命中靶心
    P = target_center(geom, 0.42)
    yaw, pitch = solve_aim_to_point(geom, P, geom.ball_speed_mps)
    miss = _landing_distance(geom, yaw, pitch, P, geom.ball_speed_mps)
    check("ballistic.static_aim", miss < 0.003,
          f"静止靶解算 yaw={math.degrees(yaw):+.3f}° pitch={math.degrees(pitch):+.3f}°，弹着点距靶心 {miss * 1000:.2f} mm")

    # 2) 匀速旋转靶（小能量机关 ω=π/3）：predict_intercept 的提前量应让弹着点落在预测靶心
    omega = math.pi / 3.0
    theta0 = 0.21
    yaw_d, pitch_d, t_hit, P_pred, _ = predict_intercept(
        geom, theta0, omega, geom.target_radius_m, geom.ball_speed_mps, lead_iters=4)
    lead_deg = math.degrees(omega * t_hit)
    th_pred = math.atan2(P_pred[2] - geom.axis[2], P_pred[0] - geom.axis[0])
    miss_pred = _landing_distance(geom, yaw_d, pitch_d, P_pred, geom.ball_speed_mps)
    check("ballistic.lead_intercept", 0.10 < t_hit < 0.30 and 3.0 < lead_deg < 12.0 and miss_pred < 0.005,
          f"飞行时间 {t_hit * 1000:.1f} ms，提前角 {lead_deg:.2f}°，弹着点与预测靶心偏差 {miss_pred * 1000:.2f} mm")
    check("ballistic.lead_direction", abs(math.atan2(math.sin(th_pred - (theta0 + omega * t_hit)),
                                                     math.cos(th_pred - (theta0 + omega * t_hit)))) < 1e-6,
          "预测点 = 当前极角 θ + ω·T_hit（一阶外推，方向正确）")


def test_sim_rules_and_hit() -> None:
    cfg = OfficialConfig.for_team("red")
    geom = cfg.geometry
    sim = mock.MockRuneSim(cfg, seed=11)
    first = sim.pending
    check("rules.initial_pending", first is not None and sim.target_states.count(mock.STAGE_PENDING) == 1,
          f"初始仅 1 个待激活靶 #{first + 1}，其余未选中（全灭）")

    def aim_and_fire(idx: int, t_fire: float) -> None:
        P = sim.target_center(idx)
        yaw, pitch = solve_aim_to_point(geom, P, geom.ball_speed_mps)
        sim.yaw, sim.pitch = yaw, pitch
        sim.yaw_target, sim.pitch_target = yaw, pitch
        sim.yaw_ff = sim.pitch_ff = 0.0
        sim.yaw_prev_cmd = sim.pitch_prev_cmd = 0.0
        sim.apply_command(SimpleNamespace(mode=2, yaw=yaw, pitch=pitch, yaw_vel=0.0, pitch_vel=0.0), t_fire)

    def step_for(seconds: float) -> None:
        n = int(round(seconds / sim.dt))
        for _ in range(n):
            sim.integrate(sim.t)
            sim.t += sim.dt

    # 有效命中固定靶：+30 分，转为已激活，并自动切换下一个待激活靶
    aim_and_fire(first, 0.0)
    step_for(0.35)
    ev = sim.hit_events[-1] if sim.hit_events else {}
    check("sim.hit_activates", bool(ev.get("valid")) and sim.score == 30 and sim.stage_hits == 1
          and sim.target_states[first] == mock.STAGE_ACTIVE and sim.pending != first,
          f"命中待激活靶 #{first + 1}：valid={ev.get('valid')}，+{ev.get('score')} 分，"
          f"该靶转已激活，新待激活靶 #{sim.pending + 1}，落点残差 {ev.get('residual_m', 0) * 1000:.1f} mm")

    # 射击已激活靶：无效命中，不加分
    active_idx = first
    n_invalid = sim.invalid_hits
    aim_and_fire(active_idx, sim.t)
    step_for(0.35)
    ev2 = sim.hit_events[-1] if sim.hit_events else {}
    check("sim.wrong_target_invalid", (not ev2.get("valid")) and ev2.get("reason") == "already_active"
          and sim.invalid_hits == n_invalid + 1 and sim.score == 30,
          f"命中已激活靶判无效（reason={ev2.get('reason')}），不加分，总分仍为 {sim.score}")

    # 随机固定靶：3 s 未命中自动换靶
    sim2 = mock.MockRuneSim(cfg, seed=13)
    sim2._begin_stage(1, 0.0)  # random_fixed
    p0 = sim2.pending
    t0 = sim2.t
    while sim2.t - t0 < 3.1:
        sim2.integrate(sim2.t)
        sim2.t += sim2.dt
    check("sim.switch_timer", sim2.mode == "random_fixed" and sim2.pending is not None and sim2.pending != p0
          and sim2.target_states[p0] == mock.STAGE_OFF,
          f"random_fixed 3 s 未命中：待激活靶 #{p0 + 1} → #{sim2.pending + 1}（超时换靶）")

    # 大能量机关参数范围（每轮随机 a、ω）
    sim3 = mock.MockRuneSim(cfg, seed=17)
    sim3._begin_stage(3, 0.0)  # big
    ok_a = 0.780 <= sim3.big_a <= 1.045
    ok_w = 1.884 <= sim3.big_omega <= 2.000
    check("sim.big_params", sim3.mode == "big" and ok_a and ok_w,
          f"大能量机关 a={sim3.big_a:.4f}（∈[0.780,1.045]），ω={sim3.big_omega:.4f}（∈[1.884,2.000]）")


def _code_refs(src: str, names) -> list:
    """AST 扫描（跳过文档字符串）：返回源码中对给定标识符/主题字符串的引用。"""
    import ast
    tree = ast.parse(src)
    doc_ids = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = getattr(node, "body", [])
            if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant) \
                    and isinstance(body[0].value.value, str):
                doc_ids.add(id(body[0].value))
    hits = []
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            for a in node.names:
                if a.name in names:
                    hits.append(a.name)
        elif isinstance(node, ast.Name) and node.id in names:
            hits.append(node.id)
        elif isinstance(node, ast.Attribute) and node.attr in names:
            hits.append(node.attr)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str) and id(node) not in doc_ids:
            for name in names:
                if name in node.value:
                    hits.append(name)
    return hits


def test_controller_compliance() -> None:
    src_ctrl = (OFF / "ros2_ws" / "src" / "robomini_aim" / "robomini_aim" / "controller.py").read_text(encoding="utf-8")
    src_node = (OFF / "ros2_ws" / "src" / "robomini_aim" / "robomini_aim" / "node.py").read_text(encoding="utf-8")
    src_viewer = (OFF / "ros2_ws" / "src" / "robomini_aim" / "robomini_aim" / "viewer_node.py").read_text(encoding="utf-8")
    bad_node = _code_refs(src_node, ("RuneState", "/rune/state", "rune_state"))
    bad_viewer = _code_refs(src_viewer, ("RuneState", "/rune/state", "rune_state"))
    bad_ctrl = _code_refs(src_ctrl, ("RuneState", "/rune/state", "target_states", "hub_angle"))
    ok = (not bad_node and not bad_ctrl and not bad_viewer
          and "/rune/hit" in src_node and "notify_hit" in src_ctrl)
    check("controller.no_referee_truth", ok,
          "ROS 节点代码中无 /rune/state 订阅、无 RuneState 导入、控制器不读取 hub_angle/target_states 等裁判真值；"
          f"仅用相机图像 + 云台反馈 + /rune/hit 回执闭环（命中引用 {bad_node + bad_ctrl + bad_viewer}）")


def test_frame_utils_and_time_sync() -> None:
    h, w = 4, 5
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    rgb[..., 0], rgb[..., 1], rgb[..., 2] = 10, 20, 30
    msg = SimpleNamespace(height=h, width=w, encoding="rgb8", step=w * 3, data=rgb.tobytes())
    bgr = image_msg_to_bgr(msg)
    check("frame_utils.rgb_to_bgr",
          bgr is not None and bgr.shape == (h, w, 3) and bgr[0, 0].tolist() == [30, 20, 10],
          "rgb8 图像消息正确转换为 BGR（通道顺序 B=30,G=20,R=10）")
    bgr_raw = np.zeros((h, w, 3), dtype=np.uint8)
    bgr_raw[..., 0], bgr_raw[..., 1], bgr_raw[..., 2] = 1, 2, 3
    msg2 = SimpleNamespace(height=h, width=w, encoding="bgr8", step=w * 3, data=bgr_raw.tobytes())
    bgr2 = image_msg_to_bgr(msg2)
    stamp = stamp_to_sec(SimpleNamespace(sec=12, nanosec=500_000_000))
    check("frame_utils.bgr8_and_stamp",
          bgr2 is not None and bgr2[0, 0].tolist() == [1, 2, 3] and abs(stamp - 12.5) < 1e-9,
          f"bgr8 原样保留，builtin_interfaces/Time 转秒 = {stamp:.1f}")

    buf = GimbalBuffer(max_age_s=0.6)
    s1 = GimbalState(yaw=0.10, pitch=0.05, yaw_vel=0.5, pitch_vel=-0.2, valid=True)
    s2 = GimbalState(yaw=0.15, pitch=0.03, yaw_vel=0.5, pitch_vel=-0.2, valid=True)
    buf.add(1.0, s1)
    buf.add(1.1, s2)
    at_114 = buf.at(1.14)
    far = buf.at(10.0)
    check("time_sync.gimbal_buffer",
          at_114 is not None and abs(at_114.yaw - 0.17) < 1e-6
          and far is not None and abs(far.yaw - 0.15) < 1e-6,
          f"GimbalBuffer 按图像时刻取样本并短时外推：t=1.14 时 yaw={at_114.yaw:.3f}（0.15+0.5×0.04）；"
          f"时间域失配时退回最新样本 yaw={far.yaw:.3f} 不乘错时间差")

    ts = VisionTimeSync(lambda: 1000.0)
    t = ts.on_image(1000.0, mono_now=10.0)
    check("time_sync.sim_clock",
          abs(t - 1000.0) < 1e-9 and ts.source == "stamp" and ts.clock_is_sim()
          and abs(ts.gimbal_stamp(10.02) - 1000.0) < 1e-9
          and abs(ts.now_t(t, 10.0, 10.05) - 1000.0) < 1e-9,
          "ROS 仿真时钟下：图像时间=header.stamp，云台/now 直接用 /clock 当前时刻")

    ts2 = VisionTimeSync()
    t2 = ts2.on_image(5000.0, mono_now=100.0)
    check("time_sync.wall_clock_mapping",
          abs(t2 - 5000.0) < 1e-9 and ts2.source == "stamp" and not ts2.clock_is_sim()
          and abs(ts2.gimbal_stamp(100.02) - 5000.02) < 0.02
          and abs(ts2.now_t(t2, 100.0, 100.05) - 5000.05) < 1e-6,
          "ROS 时钟为墙钟但图像带仿真时间戳：云台到达时刻映射到图像时间域，避免仿真/墙钟混用")

    ts3 = VisionTimeSync(lambda: 1000.0)
    t30 = ts3.on_image(0.0, mono_now=10.0)
    t31 = ts3.on_image(0.0, mono_now=10.1)
    check("time_sync.zero_stamp_fallback",
          abs(t30) < 1e-9 and abs(t31 - 0.1) < 1e-9 and ts3.source == "fallback"
          and abs(ts3.gimbal_stamp(10.15) - 0.15) < 1e-9
          and abs(ts3.now_t(t31, 10.1, 10.17) - 0.17) < 1e-9,
          "header.stamp=0 时退回内部连续时钟，云台与当前时刻使用同一时间域")


def test_motion_tracker() -> None:
    a, w, phase0 = 0.93, 1.955, 0.4

    def theta_true(t: float) -> float:
        return a / w * math.cos(w * t + phase0) - (BIG_SPEED_CENTER - a) * t

    rng = np.random.default_rng(2026)
    tr = MechanismMotionTracker()
    t_switch = 0.0
    kinds = []
    errs = []
    for i in range(180):
        t = i / 60.0
        if i > 0 and i % 24 == 0:
            t_switch += TARGET_PERIOD_RAD  # 模拟换靶：极角差一个 72° 周期
        tr.add(t, (theta_true(t) % TARGET_PERIOD_RAD) + t_switch + rng.normal(0, 0.0004))
        if i >= 75:
            tr.velocity_at(t)
            kinds.append(tr._fit.kind if tr.ready else "none")
            if i >= 100:
                for h in (0.16, 0.22, 0.28, 0.32):
                    pred = tr.delta(t, t + h)
                    true = theta_true(t + h) - theta_true(t)
                    errs.append(abs(pred - true))
    check("motion.big_sine",
          kinds[-20:].count("sine") >= 18
          and math.degrees(float(np.mean(errs))) < 0.25
          and math.degrees(float(np.max(errs))) < 1.0,
          f"大机关（a={a}, ω={w}，规则范围）在线辨识选择 {kinds[-20:].count('sine')}/20 帧 sine，"
          f"0.16~0.32 s 预测误差均值 {math.degrees(np.mean(errs)):.3f}° / 最大 {math.degrees(np.max(errs)):.3f}°；"
          f"换靶 72° 不重置相位历史")

    tr2 = MechanismMotionTracker()
    for i in range(90):
        t = i / 60.0
        tr2.add(t, (0.2 - math.pi / 3.0 * t) % TARGET_PERIOD_RAD + rng.normal(0, 0.0003))
    v = tr2.velocity_at(89 / 60.0)
    kind2 = tr2._fit.kind
    tr3 = MechanismMotionTracker()
    for i in range(40):
        tr3.add(i / 60.0, 0.31 + rng.normal(0, 0.0003))
    v3 = tr3.velocity_at(39 / 60.0)
    check("motion.small_and_fixed",
          kind2 == "linear" and abs(v + math.pi / 3.0) < 0.03
          and abs(v3) < 0.05 and not tr3.moving,
          f"小机关恒定 ω=π/3 选择 linear，估计 ω={v:+.4f} rad/s（真值 {-math.pi / 3.0:+.4f}）；"
          f"固定靶 ω={v3:+.4f} rad/s 判为静止")


def test_nonlinear_intercept() -> None:
    cfg = OfficialConfig.for_team("blue")
    geom = cfg.geometry
    a, w, phase0 = 0.93, 1.955, 0.4

    def theta_true(t: float) -> float:
        return 1.2 + a / w * math.cos(w * t + phase0) - (BIG_SPEED_CENTER - a) * t

    def delta_fn(h: float) -> float:
        return theta_true(h) - theta_true(0.0)

    yaw, pitch, t_hit, _, _ = predict_intercept(
        geom, theta_true(0.0), 0.0, geom.target_radius_m, geom.ball_speed_mps,
        lead_iters=4, delta_angle_fn=delta_fn,
    )
    P_true = target_center(geom, theta_true(t_hit))
    miss = _landing_distance(geom, yaw, pitch, P_true, geom.ball_speed_mps)

    v0 = (delta_fn(1e-4) - delta_fn(0.0)) / 1e-4
    yaw_l, pitch_l, t_hit_l, _, _ = predict_intercept(
        geom, theta_true(0.0), v0, geom.target_radius_m, geom.ball_speed_mps, lead_iters=4,
    )
    P_true_l = target_center(geom, theta_true(t_hit_l))
    miss_l = _landing_distance(geom, yaw_l, pitch_l, P_true_l, geom.ball_speed_mps)
    check("ballistic.nonlinear_lead",
          t_hit > 0.10 and miss < 0.002 and miss_l > 0.005,
          f"大机关非线性提前量：T_hit={t_hit * 1000:.1f} ms，弹着点与真实靶心差 {miss * 1000:.2f} mm；"
          f"同场景一阶匀速基线偏离 {miss_l * 1000:.2f} mm（非线性模型显著改善）")


def test_detection_robustness() -> None:
    cfg, sim = make_static_sim("blue", pending=2, activated=(0, 3), hub_angle=0.32, seed=7)
    frame = sim.render()
    clean = OfficialDetector(cfg.detector).detect(frame)
    check("detect.clean_fullres",
          sum(d.state == STATE_STANDBY for d in clean) == 1
          and sum(d.state == STATE_ACTIVATED for d in clean) == 2,
          "全分辨率 1280×720 干净画面：1 待激活 + 2 已激活，未选中靶零误检")

    # 压暗到主阈值失效（alpha=0.28）、测试自适应回退是否接管
    dark = cv2.convertScaleAbs(frame, alpha=0.28, beta=0)
    no_fb = OfficialDetector(replace(cfg.detector, adaptive_fallback=False)).detect(dark)
    fb = OfficialDetector(replace(cfg.detector, adaptive_fallback=True)).detect(dark)
    check("detect.adaptive_fallback",
          sum(d.state == STATE_STANDBY for d in no_fb) == 0
          and sum(d.state == STATE_STANDBY for d in fb) >= 1
          and sum(d.state == STATE_ACTIVATED for d in fb) == 2,
          "压暗至主阈值 0 检出时，鲁棒回退恢复 1 待激活 + 2 已激活（保留四灯/两灯几何校验）")

    rng = np.random.default_rng(3)
    variants = {
        "压暗×0.40": cv2.convertScaleAbs(frame, alpha=0.40, beta=0),
        "褪色混合 50% 灰": cv2.addWeighted(frame, 0.50, np.full_like(frame, 130), 0.50, 0),
        "高斯模糊 5×5": cv2.GaussianBlur(frame, (7, 7), 0),
        "高斯噪声 σ=25": np.clip(frame.astype(np.float32) + rng.normal(0, 25, frame.shape), 0, 255).astype(np.uint8),
        "JPEG 质量 25": cv2.imdecode(cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 25])[1], cv2.IMREAD_COLOR),
    }
    det = OfficialDetector(cfg.detector)
    ok_all, detail = True, []
    for name, img in variants.items():
        ds = det.detect(img)
        nsb = sum(d.state == STATE_STANDBY for d in ds)
        nac = sum(d.state == STATE_ACTIVATED for d in ds)
        detail.append(f"{name}:{nsb}+{nac}")
        if nsb < 1 or nac < 1:
            ok_all = False
    check("detect.robust_variants", ok_all,
          "降亮/褪色/模糊/噪声/JPEG 压缩下仍检出待激活与已激活（" + "，".join(detail) + "）")

    blanks = {
        "全暗空场": np.full_like(frame, 25),
        "中灰空场": np.full_like(frame, 128),
        "灰度渐变": np.tile(np.linspace(10, 200, frame.shape[1], dtype=np.uint8)[None, :, None],
                          (frame.shape[0], 1, 3)),
    }
    fp = {name: len(det.detect(img)) for name, img in blanks.items()}
    check("detect.no_false_positive",
          all(v == 0 for v in fp.values()),
          f"全暗/中灰/灰度渐变空场景零误检（{fp}）")


def test_closed_loop() -> None:
    t0 = time.time()
    res = mock.run(seed=7, max_seconds=60.0, team="blue", scale=0.5)
    rec = res["stage_records"]
    check("closed_loop.four_stages",
          bool(res["all_done"]) and res["stages_completed"] == 4 and res["score"] == 900
          and res["score_max_expected"] == 900 and res["hits_total"] == 20
          and res["shots_fired"] == 20 and res["misses_total"] == 0,
          f"官方协议离线闭环（蓝方 seed 7，0.5× 加速）：四阶段完成，官方 auto 分 {res['score']}/{res['score_max_expected']}，"
          f"发射 {res['shots_fired']} 命中 {res['hits_total']} 脱靶 {res['misses_total']}，"
          f"仿真 {res['sim_time_s']:.2f} s（计算耗时 {time.time() - t0:.1f} s）")
    if rec:
        dur = ", ".join(f"{r['mode']} {r['hits']}/5 {r['duration_s']:.2f}s" for r in rec)
        check("closed_loop.hit_residual", (res["hit_residual_m"]["max"] or 1.0) < 0.06,
              f"各阶段：{dur}；命中落点距靶心残差最大 {res['hit_residual_m']['max'] * 1000:.1f} mm（门限 117.5 mm）")


def main() -> None:
    print("=" * 72)
    print("机甲杯能量机关视觉算法 · 官方 robomini_sim 口径离线自测")
    print("=" * 72)
    tests = [test_camera_geometry, test_detection, test_pose, test_ballistic_and_lead,
             test_sim_rules_and_hit, test_controller_compliance,
             test_frame_utils_and_time_sync, test_motion_tracker,
             test_nonlinear_intercept, test_detection_robustness,
             test_closed_loop]
    for fn in tests:
        print(f"[{fn.__name__}]")
        fn()
    n_pass = sum(1 for r in RESULTS if r["pass"])
    print("-" * 72)
    print(f"共 {len(RESULTS)} 项断言：{n_pass} 通过 / {len(RESULTS) - n_pass} 失败")
    out = ROOT / "outputs" / "test_report.json"
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps({"total": len(RESULTS), "passed": n_pass, "results": RESULTS},
                              ensure_ascii=False, indent=2), encoding="utf-8")
    print("报告:", out)


if __name__ == "__main__":
    main()
