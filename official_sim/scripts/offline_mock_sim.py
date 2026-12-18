#!/usr/bin/env python3
"""离线复现官方 robomini_sim 协议与物理的闭环验证台（纯 Python + OpenCV，无需 ROS）。

用途：在没有 Ubuntu/ROS 2/Gazebo 的机器上验证 robomini_aim 适配包：
* 相机：官方外参/内参（1280x720，fx=1108.51，HFOV 60°，pitch_link 前 0.036m 上 0.075m）
* 云台伺服：与 gz 插件 ServoAxis 相同（Kp=12, 死区 0.2°, yaw 180°/s, pitch 120°/s,
  加速度 300 rad/s², 位置目标 + 速度前馈）
* 弹道：出膛点 = muzzle link + 0.025 m * 枪管方向，v=12 m/s，g=9.81 m/s^2
* 命中：与插件 DetectHit 相同——过 y=axis.y 平面且到靶心径向距离 ≤ 0.1175 m
* 规则：5 靶、3 s 换靶、五靶全亮完成一轮、fixed→random_fixed→small→big、
  auto 分值 30/40/50/60 每靶（官方 rune_state_machine.py）

注意：这是「协议一致」的离线验证环境，不是 Gazebo 图像级复刻；真实官方环境以
Gazebo 渲染为准（检测阈值可在 ros2 参数中整定）。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "robomini_aim"))

from robomini_aim.config import OfficialConfig  # noqa: E402
from robomini_aim.controller import (  # noqa: E402
    GimbalState,
    OfficialAimController,
)
from robomini_aim.detector import STATE_ACTIVATED, STATE_STANDBY, OfficialDetector  # noqa: E402
from robomini_aim.geometry import (  # noqa: E402
    BASE_ANGLES_RAD,
    barrel_direction,
    muzzle_position,
    project_world,
    spawn_position,
    wrap_pi,
)
from robomini_aim.visual import draw_debug  # noqa: E402

MODES = ("fixed", "random_fixed", "small", "big")
MODE_CN = {"fixed": "固定靶", "random_fixed": "随机固定靶", "small": "小能量机关", "big": "大能量机关"}
SCORE_AUTO = {"fixed": 30, "random_fixed": 40, "small": 50, "big": 60}
SCORE_MANUAL = {"fixed": 15, "random_fixed": 20, "small": 25, "big": 30}
STAGE_OFF, STAGE_PENDING, STAGE_ACTIVE = 0, 1, 2


class MockRuneSim:
    """官方规则 + 插件物理的离线复现。"""

    def __init__(self, cfg: OfficialConfig, seed: int = 7, control_mode: str = "auto") -> None:
        self.cfg = cfg
        self.geom = cfg.geometry
        self.K = cfg.camera.K()
        self.rng = random.Random(seed)
        self.dt = 1.0 / 60.0
        self.t = 0.0
        self.control_mode = control_mode
        self.scores = SCORE_AUTO if control_mode == "auto" else SCORE_MANUAL

        # 云台（插件 ServoAxis 状态）
        self.yaw = 0.0
        self.pitch = 0.0
        self.yaw_vel = 0.0
        self.pitch_vel = 0.0
        self.yaw_prev_cmd = 0.0
        self.pitch_prev_cmd = 0.0
        self.yaw_target = 0.0
        self.pitch_target = 0.0
        self.yaw_ff = 0.0
        self.pitch_ff = 0.0
        self.have_prev_joints = False
        # 官方插件默认值
        self.kp = 12.0
        self.tol = math.radians(0.2)
        self.yaw_vmax = math.radians(180.0)
        self.pitch_vmax = math.radians(120.0)
        self.yaw_amax = 300.0
        self.pitch_amax = 300.0
        self.yaw_limit = math.radians(90.0)
        self.pitch_min = math.radians(-10.0)
        self.pitch_max = math.radians(45.0)

        # 机关状态
        self.stage_idx = 0
        self.mode = MODES[0]
        self.hub_angle = 0.0
        self.hub_speed = 0.0
        self.big_a: Optional[float] = None
        self.big_omega: Optional[float] = None
        self.big_t0 = 0.0
        self.target_states = [STAGE_OFF] * 5
        self.pending: Optional[int] = None
        self.pending_since = 0.0
        self.stage_hits = 0
        self.score = 0
        self.penalty = 0
        self.round = 0
        self.all_done = False

        # 统计/事件
        self.shots_fired = 0
        self.hits_total = 0
        self.invalid_hits = 0
        self.misses_total = 0
        self.stage_records: List[dict] = []
        self.hit_events: List[dict] = []
        self.shot_events: List[dict] = []
        self.balls: List[dict] = []
        self.last_fire_time = -1e9
        self.ball_pool = 24
        self.balls_in_flight = 0
        self._frame_noise = 0
        self._stage_start_t = 0.0
        self._stage_shots = 0
        self._stage_hits = 0
        self._stage_misses = 0

        # 渲染缓存
        yy, xx = np.mgrid[0 : self.cfg.camera.height, 0 : self.cfg.camera.width].astype(np.float32)
        cx, cy = self.cfg.camera.cx, self.cfg.camera.cy
        r2 = ((xx - cx) / cx) ** 2 + ((yy - cy) / cy) ** 2
        self._vignette = np.clip(1.0 - 0.22 * r2, 0.55, 1.0)[..., None].astype(np.float32)
        del yy, xx, r2
        rng_np = np.random.default_rng(12345)
        self._noise_bank = [
            rng_np.normal(0.0, 2.2, (self.cfg.camera.height, self.cfg.camera.width, 3)).astype(np.float32)
            for _ in range(6)
        ]

        self._pick_pending(0.0)

    # ------------------------------------------------------------------ 规则
    def target_angles(self) -> List[float]:
        base = BASE_ANGLES_RAD[self.geom.team]
        return [wrap_pi(b - self.hub_angle) for b in base]

    def target_center(self, i: int) -> np.ndarray:
        th = self.target_angles()[i]
        ax, ay, az = self.geom.axis
        return np.array(
            [ax + self.geom.target_radius_m * math.cos(th), ay,
             az + self.geom.target_radius_m * math.sin(th)],
            dtype=np.float64,
        )

    def _pick_pending(self, now: float, exclude: Optional[int] = None) -> None:
        cands = [i for i in range(5) if self.target_states[i] == STAGE_OFF and i != exclude]
        if not cands:
            self.pending = None
            return
        p = self.rng.choice(cands)
        self.target_states[p] = STAGE_PENDING
        self.pending = p
        self.pending_since = float(now)

    def _advance(self, now: float) -> None:
        if self.mode == "big":
            self.all_done = True
            return
        nxt = MODES[self.stage_idx + 1]
        self._begin_stage(self.stage_idx + 1, now)

    def _begin_stage(self, idx: int, now: float) -> None:
        self.stage_idx = idx
        self.mode = MODES[idx]
        self.target_states = [STAGE_OFF] * 5
        self.stage_hits = 0
        self._stage_shots = 0
        self._stage_hits = 0
        self._stage_misses = 0
        self._stage_start_t = float(now)
        if self.mode in ("small", "big"):
            self.round += 1
        if self.mode == "big":
            self.big_a = self.rng.uniform(0.780, 1.045)
            self.big_omega = self.rng.uniform(1.884, 2.000)
            self.big_t0 = float(now)
        self._pick_pending(now)

    def gimbal_state(self) -> GimbalState:
        return GimbalState(
            yaw=self.yaw, pitch=self.pitch, yaw_vel=self.yaw_vel, pitch_vel=self.pitch_vel,
            bullet_speed=self.cfg.geometry.ball_speed_mps, bullet_count=self.shots_fired,
            valid=True, stamp=self.t,
        )

    # ------------------------------------------------------------------ 云台伺服（与插件 ServoAxis 一致）
    def _servo_axis(self, err: float, vel_ff: float, acc_ff: float, vmax: float, amax: float,
                    prev_cmd: float, prev_ang: float) -> Tuple[float, float]:
        # 关节速度前馈在插件里由 Δp/dt 低通估计，这里直接积分后由位置差分体现
        if abs(err) < 0.5 * self.tol and abs(vel_ff) < 0.02:
            return 0.0, prev_ang
        target = max(-vmax, min(vmax, self.kp * err + vel_ff))
        a_limit = max(abs(acc_ff), amax)
        slew = a_limit * self.dt
        cmd = max(prev_cmd - slew, min(prev_cmd + slew, target))
        cmd = max(-vmax, min(vmax, cmd))
        new_ang = prev_ang + cmd * self.dt
        return cmd, new_ang

    def apply_command(self, out, now: float) -> None:
        """接收 VisionToGimbal：mode 0 忽略；mode 1 更新目标角；mode 2 更新并尝试开火。"""
        mode = int(out.mode)
        if mode == 0:
            return
        vals = (out.yaw, out.pitch, out.yaw_vel, out.pitch_vel)
        if not all(math.isfinite(float(v)) for v in vals):
            return
        self.yaw_target = max(-self.yaw_limit, min(self.yaw_limit, float(out.yaw)))
        self.pitch_target = max(self.pitch_min, min(self.pitch_max, float(out.pitch)))
        self.yaw_ff = float(out.yaw_vel)
        self.pitch_ff = float(out.pitch_vel)
        if mode == 2:
            self._try_fire(now)

    def _try_fire(self, now: float) -> None:
        if now - self.last_fire_time < 1.0 / 3.0 - 1e-9:
            self.shot_events.append({"t": now, "ok": False, "reason": "rate_limit"})
            return
        if self.balls_in_flight >= self.ball_pool:
            self.shot_events.append({"t": now, "ok": False, "reason": "no_parked_ball"})
            return
        self.last_fire_time = now
        dirv = barrel_direction(self.geom, self.yaw, self.pitch)
        spaw = spawn_position(self.geom, self.yaw, self.pitch)
        speed = self.cfg.geometry.ball_speed_mps
        self.balls.append({
            "pos": spaw.copy(), "vel": dirv * speed, "launch_t": now,
            "prev": spaw.copy(), "from_yaw": self.yaw, "from_pitch": self.pitch,
        })
        self.balls_in_flight += 1
        self.shots_fired += 1
        self._stage_shots += 1
        self.shot_events.append({"t": now, "ok": True, "yaw": self.yaw, "pitch": self.pitch})

    def _resolve_hit(self, target_idx: int, point: np.ndarray, now: float,
                     residual_m: float = -1.0) -> None:
        active = self.target_states[target_idx] == STAGE_ACTIVE
        if target_idx == self.pending and self.target_states[target_idx] == STAGE_PENDING:
            pts = self.scores[self.mode]
            self.target_states[target_idx] = STAGE_ACTIVE
            self.pending = None
            self.score += pts
            self.stage_hits += 1
            self._stage_hits += 1
            self.hits_total += 1
            done = self.stage_hits >= 5
            self.hit_events.append({
                "t": now, "target": target_idx, "valid": True, "score": pts,
                "stage_completed": done, "mode": self.mode,
                "residual_m": round(float(residual_m), 4) if residual_m >= 0 else None,
            })
            if done:
                self.stage_records.append({
                    "stage": self.stage_idx, "mode": self.mode, "name": MODE_CN[self.mode],
                    "hits": self._stage_hits, "shots": self._stage_shots,
                    "misses": self._stage_misses,
                    "score": self._stage_hits * pts,
                    "start_t": self._stage_start_t, "end_t": now,
                    "duration_s": now - self._stage_start_t,
                })
                self._advance(now)
            else:
                self._pick_pending(now)
        else:
            self.invalid_hits += 1
            self.hit_events.append({
                "t": now, "target": target_idx, "valid": False, "score": 0,
                "reason": "already_active" if active else "not_pending", "mode": self.mode,
                "residual_m": round(float(residual_m), 4) if residual_m >= 0 else None,
            })

    # ------------------------------------------------------------------ 物理步进
    def integrate(self, now: float) -> None:
        dt = self.dt
        # 1) 云台伺服（用步前的关节角计算）
        last_yaw, last_pitch = self.yaw, self.pitch
        err_yaw = self.yaw_target - self.yaw
        err_pitch = self.pitch_target - self.pitch
        cmd_yaw, new_yaw = self._servo_axis(err_yaw, self.yaw_ff, 0.0, self.yaw_vmax,
                                           self.yaw_amax, self.yaw_prev_cmd, self.yaw)
        cmd_pitch, new_pitch = self._servo_axis(err_pitch, self.pitch_ff, 0.0, self.pitch_vmax,
                                               self.pitch_amax, self.pitch_prev_cmd, self.pitch)
        # 关节限位
        new_yaw = max(-self.yaw_limit, min(self.yaw_limit, new_yaw))
        new_pitch = max(self.pitch_min, min(self.pitch_max, new_pitch))
        # 插件速度反馈：低通差分（供 /gimbal_to_vision）
        if self.have_prev_joints:
            self.yaw_vel = 0.8 * self.yaw_vel + 0.2 * (new_yaw - last_yaw) / dt
            self.pitch_vel = 0.8 * self.pitch_vel + 0.2 * (new_pitch - last_pitch) / dt
        self.yaw, self.pitch = new_yaw, new_pitch
        self.yaw_prev_cmd = 0.0 if (abs(err_yaw) < 0.5 * self.tol and abs(self.yaw_ff) < 0.02) else cmd_yaw
        self.pitch_prev_cmd = 0.0 if (abs(err_pitch) < 0.5 * self.tol and abs(self.pitch_ff) < 0.02) else cmd_pitch
        self.have_prev_joints = True

        # 2) 机关转动（刚体速度跟随目标；插件直接设关节速度）
        if self.mode == "small":
            self.hub_speed = math.pi / 3.0
        elif self.mode == "big" and self.big_a is not None and self.big_omega is not None:
            self.hub_speed = self.big_a * math.sin(self.big_omega * (now - self.big_t0)) + (2.090 - self.big_a)
        else:
            self.hub_speed = 0.0
        self.hub_angle += self.hub_speed * dt

        # 3) 3 s 换靶（random_fixed/small/big；fixed 不换）
        if (self.mode in ("random_fixed", "small", "big") and self.pending is not None
                and self.stage_hits < 5 and now - self.pending_since >= 3.0):
            old = self.pending
            self.target_states[old] = STAGE_OFF
            self.pending = None
            self._pick_pending(now, exclude=old)

        # 4) 球物理 + 命中扫描
        g = self.cfg.geometry.gravity_mps2
        new_balls = []
        for ball in self.balls:
            prev = ball["pos"].copy()
            ball["vel"][2] -= g * dt
            ball["pos"] = ball["pos"] + ball["vel"] * dt
            d0 = float(prev[1] - self.geom.axis[1])
            d1 = float(ball["pos"][1] - self.geom.axis[1])
            crossed = (d0 < 0.0 <= d1) or (d0 > 0.0 >= d1)
            resolved = False
            if crossed and abs(d0 - d1) > 1e-12:
                tt = d0 / (d0 - d1)
                point = prev + tt * (ball["pos"] - prev)
                best_i, best_r = -1, 1e9
                for i in range(5):
                    c = self.target_center(i)
                    r = math.hypot(float(point[0] - c[0]), float(point[2] - c[2]))
                    if r < best_r:
                        best_r, best_i = r, i
                if best_r <= self.geom.hit_radius_m:
                    self._resolve_hit(best_i, point, now, residual_m=best_r)
                else:
                    self._stage_misses += 1
                    self.misses_total += 1
                    self.hit_events.append({
                        "t": now, "target": -1, "valid": False, "score": 0,
                        "reason": f"miss(r={best_r*1000:.1f}mm)", "mode": self.mode,
                    })
                resolved = True
            if not resolved and ball["launch_t"] > now - 3.0:
                new_balls.append(ball)
            else:
                self.balls_in_flight -= 1
        self.balls = new_balls

    # ------------------------------------------------------------------ 渲染（官方外观近似）
    def render(self) -> np.ndarray:
        cfg = self.cfg
        w, h = cfg.camera.width, cfg.camera.height
        geom = self.geom
        K = self.K
        yaw, pitch = self.yaw, self.pitch
        img = np.zeros((h, w, 3), dtype=np.uint8)
        # 背景：暗色墙面渐变
        gy = np.linspace(22, 44, h, dtype=np.float32)[:, None]
        gx = np.linspace(-6, 6, w, dtype=np.float32)[None, :]
        base = np.clip(gy + gx, 10, 70).astype(np.uint8)
        img[:] = base[..., None]
        # 远端地面/场壁的微弱色块（低饱和，不影响颜色检测）
        cv2.rectangle(img, (0, int(h * 0.76)), (w, h), (38, 42, 46), -1)

        # 机关盘：轴心与轮辐（灰色，不产生高饱和色）
        ax, ay, az = geom.axis

        def P3(x: float, y: float, z: float) -> np.ndarray:
            return np.array([x, y, z], dtype=np.float64)

        def proj(P: np.ndarray) -> Tuple[float, float]:
            u, v, _ = project_world(geom, yaw, pitch, P, K)
            return u, v

        hub_u, hub_v = proj(P3(ax, ay, az))
        # 外环/轮辐近似（3D 圆投影为多边形）
        ring_pts = []
        for k in range(72):
            a = 2 * math.pi * k / 72
            ring_pts.append(proj(P3(ax + 0.205 * math.cos(a), ay + 0.02, az + 0.205 * math.sin(a))))
        ring_arr = np.array(ring_pts, dtype=np.int32)
        cv2.polylines(img, [ring_arr], True, (72, 76, 84), 3, cv2.LINE_AA)
        for i in range(5):
            c = self.target_center(i)
            p1 = tuple(np.round(proj(P3(ax, ay + 0.01, az))).astype(int))
            p2 = tuple(np.round(proj(P3(c[0], c[1] + 0.01, c[2]))).astype(int))
            cv2.line(img, p1, p2, (62, 66, 74), 5, cv2.LINE_AA)
        # 轮毂
        hub_pts = []
        for k in range(40):
            a = 2 * math.pi * k / 40
            hub_pts.append(proj(P3(ax + 0.085 * math.cos(a), ay - 0.03, az + 0.085 * math.sin(a))))
        cv2.fillPoly(img, [np.array(hub_pts, dtype=np.int32)], (58, 60, 68), cv2.LINE_AA)

        glow = np.zeros((h, w, 3), dtype=np.uint8)
        base_thickness = 0.0
        for i in range(5):
            st = self.target_states[i]
            th = self.target_angles()[i]
            cen = self.target_center(i)
            radial = np.array([math.cos(th), 0.0, math.sin(th)])
            tangent = np.array([-math.sin(th), 0.0, math.cos(th)])
            # 靶板：方形，随轮盘绕 Y 旋转
            ch, sh = math.cos(self.hub_angle), math.sin(self.hub_angle)
            ex = np.array([ch, 0.0, -sh])
            ez = np.array([sh, 0.0, ch])
            hs = geom.plate_size_m * 0.5
            corners_w = [
                cen - hs * ex - hs * ez, cen + hs * ex - hs * ez,
                cen + hs * ex + hs * ez, cen - hs * ex + hs * ez,
            ]
            plate_pts = np.array([proj(p + np.array([0.0, 0.0, 0.0])) for p in corners_w], dtype=np.float32)
            if np.all(np.isfinite(plate_pts)):
                cv2.fillConvexPoly(img, plate_pts.astype(np.int32), (98, 100, 106), cv2.LINE_AA)
                cv2.polylines(img, [plate_pts.astype(np.int32)], True, (60, 62, 68), 2, cv2.LINE_AA)

            r_ring = geom.bar_ring_radius_m
            hl = geom.bar_long_m * 0.5
            hw = geom.bar_width_m * 0.5
            front = np.array([0.0, -0.007 if geom.team == "blue" else 0.007, 0.0])
            layout = [
                ("radial_inner", cen - radial * r_ring + front, radial, hw),
                ("radial_outer", cen + radial * r_ring + front, radial, hw),
                ("tangential_1", cen - tangent * r_ring + front, tangent, hw),
                ("tangential_2", cen + tangent * r_ring + front, tangent, hw),
            ]
            for name, bc, ldir, hwid in layout:
                perp = np.cross(ldir, np.array([0.0, 1.0, 0.0]))
                perp = perp / max(np.linalg.norm(perp), 1e-9)
                quad_w = [
                    bc - hl * ldir - hwid * perp, bc + hl * ldir - hwid * perp,
                    bc + hl * ldir + hwid * perp, bc - hl * ldir + hwid * perp,
                ]
                pts = np.array([proj(p) for p in quad_w], dtype=np.float32)
                if not np.all(np.isfinite(pts)):
                    continue
                cv2.fillConvexPoly(img, pts.astype(np.int32), (16, 16, 18), cv2.LINE_AA)
                lit = st == STAGE_PENDING or (st == STAGE_ACTIVE and name.startswith("tangential"))
                if lit:
                    if geom.team == "blue":
                        col = (255, 110, 18)   # BGR，RGB(18,110,255) 近似官方 (0,0.25,1)
                    else:
                        col = (18, 24, 255)    # RGB(255,24,18) 近似官方 (1,0.08,0.05)
                    cv2.fillConvexPoly(img, pts.astype(np.int32), col, cv2.LINE_AA)
                    cv2.fillConvexPoly(glow, pts.astype(np.int32), tuple(int(c * 0.85) for c in col),
                                       cv2.LINE_AA)
                    # 灯条高光芯
                    core = (pts - pts.mean(axis=0)) * 0.55 + pts.mean(axis=0)
                    cv2.fillConvexPoly(img, core.astype(np.int32),
                                       tuple(min(255, int(c * 1.08)) for c in col), cv2.LINE_AA)

        glow = cv2.GaussianBlur(glow, (0, 0), 4.5)
        img = cv2.addWeighted(img, 1.0, glow, 0.45, 0)
        img = cv2.GaussianBlur(img, (3, 3), 0.45)
        out = img.astype(np.float32)
        out *= self._vignette
        out += self._noise_bank[self._frame_noise % len(self._noise_bank)]
        self._frame_noise += 1
        np.clip(out, 0, 255, out=out)
        return out.astype(np.uint8)


# --------------------------------------------------------------------------- #
# 调试 HUD / 主循环
# --------------------------------------------------------------------------- #
def draw_mock_hud(frame: np.ndarray, sim: MockRuneSim, out, controller: OfficialAimController,
                  shots_seen: int) -> np.ndarray:
    img = draw_debug(frame, controller.last_targets, out, sim.gimbal_state(), sim.K, sim.geom, hud=False)
    dbg = out.debug
    lines = [
        f"OFFICIAL-PROTOCOL MOCK (NOT GAZEBO)  stage {sim.stage_idx + 1}/4 {sim.mode}  score {sim.score}",
        f"hits {sim.hits_total}  shots {sim.shots_fired}  misses {sim.misses_total}",
    ]
    if out.state == "AIM":
        th = dbg.get("t_hit") or 0.0
        lines.append(
            f"omega {dbg.get('omega', 0.0):+.2f} rad/s   T_hit {th:.3f}s   "
            f"lead {math.degrees(dbg.get('omega_use', 0.0) * th):+.1f} deg"
        )
        ff = dbg.get("ff", [0.0, 0.0])
        lines.append(
            f"aim_err {dbg.get('aim_err', 0):.4f} rad   ff ({ff[0]:+.2f}, {ff[1]:+.2f}) rad/s"
        )
    lines.append(
        f"gimbal yaw {sim.yaw:+.3f} pitch {sim.pitch:+.3f}   mode {out.mode}  {out.state}"
    )
    h, w = img.shape[:2]
    line_h = 22
    pad = 8
    box_w = min(w - 24, 640)
    box_h = pad * 2 + line_h * len(lines)
    y0 = h - box_h - 14
    x0 = 12
    roi = img[y0:y0 + box_h, x0:x0 + box_w]
    dark = np.zeros_like(roi)
    cv2.addWeighted(roi, 0.35, dark, 0.65, 0, roi)
    for k, line in enumerate(lines):
        col = (250, 250, 250) if k < 2 else (120, 235, 255)
        org = (x0 + pad, y0 + pad + 16 + k * line_h)
        cv2.putText(img, line, org, cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, line, org, cv2.FONT_HERSHEY_SIMPLEX, 0.52, col, 1, cv2.LINE_AA)
    return img


def scale_config(cfg: OfficialConfig, scale: float) -> OfficialConfig:
    if abs(scale - 1.0) < 1e-9:
        return cfg
    s = float(scale)
    cam = cfg.camera
    cam.width = int(round(1280 * s))
    cam.height = int(round(720 * s))
    cam.fx *= s
    cam.fy *= s
    cam.cx *= s
    cam.cy *= s
    det = cfg.detector
    det.min_area_px *= s * s
    det.max_area_px *= s * s
    det.min_long_px = max(5.0, det.min_long_px * s)
    det.min_short_px = max(2.0, det.min_short_px * s)
    det.cluster_max_px *= s
    return cfg


def run(seed: int = 7, max_seconds: float = 90.0, team: str = "blue", record: str = "",
        snapshot_dir: str = "", out_json: str = "", verbose: bool = False,
        scale: float = 1.0) -> dict:
    cfg = scale_config(OfficialConfig.for_team(team), scale)
    sim = MockRuneSim(cfg, seed=seed)
    ctrl = OfficialAimController(cfg)
    os.makedirs(snapshot_dir, exist_ok=True) if snapshot_dir else None

    writer = None
    if record:
        Path(record).parent.mkdir(parents=True, exist_ok=True)
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(record, fourcc, 60.0, (cfg.camera.width, cfg.camera.height))
    snaps: Dict[int, str] = {}
    wall0 = time.perf_counter()
    frame_i = 0
    last_state = ""
    shots_seen = 0
    dt = sim.dt
    while not sim.all_done and sim.t < max_seconds:
        frame = sim.render()
        out = ctrl.step(frame, sim.t, sim.gimbal_state())
        if out.fire:
            shots_seen += 1
        # 命中回执在积分后产生，但先应用命令（含开火）
        sim.apply_command(out, sim.t)
        # 步进
        n_hits_before = len(sim.hit_events)
        sim.integrate(sim.t)
        if len(sim.hit_events) > n_hits_before:
            for ev in sim.hit_events[n_hits_before:]:
                if ev.get("valid"):
                    ctrl.notify_hit(True, int(ev["target"]), int(ev["score"]))
                elif "target" in ev and ev["reason"] in ("already_active", "not_pending"):
                    ctrl.notify_hit(False, int(ev["target"]), 0)
        sim.t += dt

        if out.state != last_state:
            if verbose:
                print(f"[t={sim.t:6.2f}] state {last_state or '-':6s} -> {out.state:6s} "
                      f"score={sim.score} shots={sim.shots_fired} hits={sim.hits_total}")
            last_state = out.state

        # 每阶段抓一张代表性运行截图（AIM 且仅有稳定锁定）
        if (snapshot_dir and sim.stage_idx not in snaps and out.state == "AIM"
                and out.debug.get("pose_ok") and out.debug.get("omega_ready")
                and out.debug.get("aim_err") is not None and out.debug.get("aim_err") < 0.02):
            annotated = draw_mock_hud(frame, sim, out, ctrl, shots_seen)
            pth = os.path.join(snapshot_dir, f"mock_stage{sim.stage_idx + 1}.jpg")
            ok, buf = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
            if ok:
                buf.tofile(pth)
            snaps[sim.stage_idx] = pth

        if writer is not None:
            writer.write(draw_mock_hud(frame, sim, out, ctrl, shots_seen))
        frame_i += 1

    wall = time.perf_counter() - wall0
    if writer is not None:
        writer.release()

    stages = list(sim.stage_records)
    total_score = sum(r["score"] for r in stages)
    max_score = 5 * sum(sim.scores.values())
    result = {
        "is_real_gazebo": False,
        "note": "离线协议验证台 MockRuneSim 结果，非真实 Gazebo",
        "team": team,
        "seed": seed,
        "control_mode": sim.control_mode,
        "per_hit_scores": sim.scores,
        "all_done": bool(sim.all_done),
        "sim_time_s": round(sim.t, 3),
        "wall_time_s": round(wall, 2),
        "frames": frame_i,
        "stages_completed": len(stages),
        "stage_records": [
            {k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()} for r in stages
        ],
        "score": sim.score,
        "score_max_expected": max_score,
        "hits_total": sim.hits_total,
        "invalid_hits": sim.invalid_hits,
        "shots_fired": sim.shots_fired,
        "misses_total": sim.misses_total,
        "hit_residual_m": {
            "mean": round(float(np.mean([e["residual_m"] for e in sim.hit_events
                                         if e.get("valid") and e.get("residual_m") is not None])), 4)
                    if any(e.get("valid") and e.get("residual_m") is not None for e in sim.hit_events)
                    else None,
            "max": round(float(max([e["residual_m"] for e in sim.hit_events
                                    if e.get("valid") and e.get("residual_m") is not None], default=0.0)), 4),
        },
        "fire_events": len([e for e in ctrl.events if e.get("kind") == "fire"]),
        "events_tail": (sim.hit_events + ctrl.events)[-20:],
        "snapshots": snaps,
    }
    if out_json:
        Path(out_json).parent.mkdir(parents=True, exist_ok=True)
        with open(out_json, "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
    return result


def main() -> None:
    ap = argparse.ArgumentParser(description="robomini_sim 官方协议离线闭环验证")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--max-seconds", type=float, default=90.0)
    ap.add_argument("--team", default="blue")
    ap.add_argument("--record", default="")
    ap.add_argument("--snapshot-dir", default="")
    ap.add_argument("--out-json", default="")
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--scale", type=float, default=1.0, help="调试用分辨率缩放（1.0=官方 1280x720）")
    args = ap.parse_args()
    res = run(args.seed, args.max_seconds, args.team, args.record, args.snapshot_dir,
              args.out_json, args.verbose, args.scale)
    print(json.dumps({k: v for k, v in res.items() if k not in ("events_tail", "snapshots")},
                     ensure_ascii=False, indent=2))
    for r in res["stage_records"]:
        print(f"  stage {r['stage'] + 1} {r['mode']:12s} hits {r['hits']}/5 shots {r['shots']} "
              f"score {r['score']} 用时 {r['duration_s']:.2f}s")


if __name__ == "__main__":
    main()
