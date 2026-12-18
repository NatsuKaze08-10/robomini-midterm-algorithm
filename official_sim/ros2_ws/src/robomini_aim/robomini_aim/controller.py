"""官方仿真自瞄控制器：SEARCH -> LOCK -> AIM -> FIRE -> VERIFY 状态机。

输入：1280x720 相机帧、回报的云台角（yaw/pitch 与角速度）、弹速。
输出：robomini_interfaces/VisionToGimbal 语义的目标云台角/角速度前馈与开火模式
      （mode 0 不控制 / 1 控云台 / 2 控云台并开火）。

要点
----
* 只用相机图像 + /camera/camera_info + /gimbal_to_vision + /rune/hit 回执：
  完全不订阅 /rune/state，不读取 hub_angle / target_angles / target_states 等任何真值。
* 位姿：4 灯条中心 PnP -> 相机光学系 -> 世界系（官方相机外参、官方靶面几何）。
* 运动模型：靶心极角 theta(t) 以 72° 等角相位解缠后，交给 MechanismMotionTracker
  在线辨识线性 / 二次 / 正弦模型（大机关按官方 speed(t)=a*sin(w(t-t0))+(2.090-a)）。
* 提前量：外推到实际发弹时刻（帧年龄 + fire_latency_s），按官方弹道方程（含重力下坠）
  迭代解算 yaw/pitch；T 与枪口随云台转动迭代收敛。
* 云台伺服在 gz 插件内（Kp=12）：本节点输出目标角 + 期望角速度前馈。
* 开火条件：连续帧误差进入死区，单帧发 mode=2 一次；随后进入 VERIFY，
  等裁判 /rune/hit 或超时后重新捕获（不信任上一帧）。
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, List, Optional, Sequence, Tuple

import numpy as np

from .config import OfficialConfig
from .detector import (
    STATE_STANDBY,
    OfficialDetector,
    TargetDetection,
)
from .geometry import (
    BASE_ANGLES_RAD,
    predict_intercept,
    solve_ballistic,
    wrap_pi,
)
from .motion import MechanismMotionTracker
from .pose import TargetPose, solve_target_pose

STATE_SEARCH = "SEARCH"
STATE_LOCK = "LOCK"
STATE_AIM = "AIM"
STATE_VERIFY = "VERIFY"


@dataclass
class GimbalState:
    """来自 /gimbal_to_vision 的云台反馈。"""
    yaw: float = 0.0
    pitch: float = 0.0
    yaw_vel: float = 0.0
    pitch_vel: float = 0.0
    bullet_speed: float = 12.0
    bullet_count: int = 0
    valid: bool = False
    stamp: float = 0.0


@dataclass
class ControlOutput:
    mode: int = 1
    yaw: float = 0.0
    yaw_vel: float = 0.0
    yaw_acc: float = 0.0
    pitch: float = 0.0
    pitch_vel: float = 0.0
    pitch_acc: float = 0.0
    state: str = STATE_SEARCH
    fire: bool = False
    debug: dict = field(default_factory=dict)


class OfficialAimController:
    def __init__(self, cfg: OfficialConfig) -> None:
        self.cfg = cfg
        self.geom = cfg.geometry
        self.ctrl = cfg.control
        self.detector = OfficialDetector(cfg.detector)
        self.K = cfg.camera.K()
        self.motion = MechanismMotionTracker(
            max_window_s=float(self.ctrl.motion_window_s),
            holdout_s=float(self.ctrl.motion_holdout_s),
            min_span_s=float(self.ctrl.motion_min_span_s),
            min_samples=int(self.ctrl.motion_min_samples),
            max_gap_s=float(self.ctrl.motion_max_gap_s),
            max_rmse_rad=float(self.ctrl.motion_max_rmse_rad),
        )

        # 初始/搜索指向：机关轴心（保证 5 个靶均在 60°×35° 视场内）
        self._center_yaw = 0.0
        self._center_pitch = math.atan2(
            float(self.geom.axis[2]) - self.geom.pitch_axis_z_m,
            abs(float(self.geom.axis[1]) - float(self.geom.launcher_xy[1])),
        )
        self._hold_yaw = self._center_yaw
        self._hold_pitch = self._center_pitch

        self.state = STATE_SEARCH
        self.shots_fired = 0
        self._last_shot_t = -1e9
        self.omega = 0.0
        self.omega_ready = False
        self._clear_tracking()
        self._last_t: Optional[float] = None
        self.events: List[dict] = []

    # ------------------------------------------------------------------ 外部事件
    def set_camera_info(self, K: np.ndarray, width: Optional[int] = None,
                        height: Optional[int] = None) -> None:
        K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        if abs(K[0, 0]) > 1.0 and abs(K[1, 1]) > 1.0:
            self.K = K.copy()
        if width:
            self.cfg.camera.width = int(width)
        if height:
            self.cfg.camera.height = int(height)

    def notify_hit(self, valid: bool = True, target: int = -1, score: int = 0) -> None:
        """裁判 /rune/hit 回调：结束 VERIFY 并清空跟踪，等待下一待激活靶。"""
        if self.state == STATE_VERIFY:
            self._finish_verify("hit" if valid else "invalid_hit")
        self.events.append({
            "kind": "hit", "valid": bool(valid), "target": int(target),
            "score": int(score),
        })

    # ------------------------------------------------------------------ 内部工具
    def _clear_tracking(self) -> None:
        self._hist: Deque[Tuple[float, float, float]] = deque(maxlen=64)  # (t, theta_unwrapped, r)
        self._omega_ema: Optional[float] = None
        self._omega_ready = False
        self.omega_ready = False
        self.omega = 0.0
        self._last_px: Optional[Tuple[float, float]] = None
        self._last_world: Optional[np.ndarray] = None
        self._lock_count = 0
        self._last_valid_t: Optional[float] = None
        self._missed = 0
        self._settle = 0
        self._prev_des: Optional[Tuple[float, float, float]] = None  # (t, yaw, pitch)
        self._ff_yaw = 0.0
        self._ff_pitch = 0.0
        self._last_pose: Optional[TargetPose] = None
        self._last_det: Optional[TargetDetection] = None
        self.last_targets: List[TargetDetection] = []

    def _finish_verify(self, reason: str = "") -> None:
        if reason:
            self.events.append({"kind": "verify_end", "reason": reason})
        # 重新捕获：清空角速度历史与锁定计数，转回轴心搜索（保证五靶全在视场内）
        self._clear_tracking()
        self._hold_yaw = self._center_yaw
        self._hold_pitch = self._center_pitch
        self.state = STATE_SEARCH

    def _pose_sane(self, P: Optional[np.ndarray]) -> bool:
        if P is None or not np.all(np.isfinite(P)):
            return False
        ax, ay, az = self.geom.axis
        if abs(float(P[1]) - ay) > 0.15:
            return False
        r = math.hypot(float(P[0]) - ax, float(P[2]) - az)
        if not (0.21 <= r <= 0.47):
            return False
        if abs(float(P[2]) - az) > 0.43:
            return False
        return True

    def _add_angle_sample(self, t: float, theta: float, r: float) -> None:
        if self._hist:
            t_last, theta_last, _ = self._hist[-1]
            dtheta = wrap_pi(theta - theta_last)
            if t - t_last > self.ctrl.history_gap_s or abs(dtheta) > self.ctrl.history_jump_rad:
                self._hist.clear()
                self._omega_ema = None
                self._omega_ready = False
            else:
                theta = theta_last + dtheta  # 解缠连续
        self._hist.append((float(t), float(theta), float(r)))

    def _estimate_omega(self, t: float) -> Tuple[float, bool]:
        samples = [h for h in self._hist if t - h[0] <= self.ctrl.omega_window_s + 1e-6]
        if len(samples) < self.ctrl.omega_min_samples:
            self._omega_ready = False
            return self.omega, False
        t0 = samples[0][0]
        span = samples[-1][0] - t0
        if span < self.ctrl.omega_min_span_s:
            self._omega_ready = False
            return self.omega, False
        ts = np.array([h[0] - t0 for h in samples], dtype=np.float64)
        th = np.array([h[1] for h in samples], dtype=np.float64)
        tbar = float(ts.mean())
        thbar = float(th.mean())
        den = float(np.sum((ts - tbar) ** 2))
        if den < 1e-9:
            self._omega_ready = False
            return self.omega, False
        slope = float(np.sum((ts - tbar) * (th - thbar)) / den)
        if not math.isfinite(slope) or abs(slope) > 4.0:
            self._omega_ready = False
            return self.omega, False
        a = float(self.ctrl.omega_ema_alpha)
        if self._omega_ema is None:
            self._omega_ema = slope
        else:
            self._omega_ema = a * slope + (1.0 - a) * self._omega_ema
        self.omega = float(self._omega_ema)
        self._omega_ready = True
        return self.omega, True

    def _update_ff(self, t: float, yaw_d: float, pitch_d: float) -> None:
        a = float(self.ctrl.ff_smooth_alpha)
        if self._prev_des is not None:
            t_prev, yaw_prev, pitch_prev = self._prev_des
            dt = t - t_prev
            if 0.002 < dt < 0.20:
                ry = wrap_pi(yaw_d - yaw_prev) / dt
                rp = (pitch_d - pitch_prev) / dt
                ry = float(np.clip(ry, -self.ctrl.max_ff_yaw, self.ctrl.max_ff_yaw))
                rp = float(np.clip(rp, -self.ctrl.max_ff_pitch, self.ctrl.max_ff_pitch))
                self._ff_yaw = a * ry + (1.0 - a) * self._ff_yaw
                self._ff_pitch = a * rp + (1.0 - a) * self._ff_pitch
            else:
                self._ff_yaw = 0.0
                self._ff_pitch = 0.0
        else:
            self._ff_yaw = 0.0
            self._ff_pitch = 0.0
        self._prev_des = (float(t), float(yaw_d), float(pitch_d))

    def _hold_output(self, debug: dict, state: Optional[str] = None) -> ControlOutput:
        return ControlOutput(
            mode=1, yaw=float(self._hold_yaw), yaw_vel=0.0, yaw_acc=0.0,
            pitch=float(self._hold_pitch), pitch_vel=0.0, pitch_acc=0.0,
            state=state or self.state, fire=False, debug=debug,
        )

    # ------------------------------------------------------------------ 主循环
    def step(self, frame_bgr: Optional[np.ndarray], t: float,
             gimbal: GimbalState,
             gimbal_now: Optional[GimbalState] = None,
             now_t: Optional[float] = None,
             processing_latency_s: Optional[float] = None) -> ControlOutput:
        """处理一帧图像并输出云台/开火指令。

        ``t`` 为图像采集时刻（header.stamp）；``gimbal`` 应与该时刻同步，用于
        PnP 世界坐标换算。``gimbal_now`` 为当前最新云台反馈，用于伺服误差判断；
        ``now_t``/``processing_latency_s`` 给出图像采集到当前处理的时延，用于
        把目标外推到实际开火时刻。缺省时退化为无时延调用（离线验证台即如此）。
        """
        t = float(t)
        if self._last_t is not None and t < self._last_t - 0.05:
            # 仿真重置导致时间回退：清空所有跨帧状态
            self.motion.reset()
            self._clear_tracking()
            self._last_t = None
        dt = 0.0 if self._last_t is None else max(0.0, min(0.2, t - self._last_t))
        self._last_t = t
        gimbal_capture = gimbal if gimbal is not None else GimbalState()
        gimbal_current = gimbal_now if gimbal_now is not None else gimbal_capture
        if now_t is not None and math.isfinite(float(now_t)):
            age = max(0.0, min(float(now_t) - t, float(self.ctrl.max_processing_latency_s)))
        elif processing_latency_s is not None and math.isfinite(float(processing_latency_s)):
            age = max(0.0, min(float(processing_latency_s), float(self.ctrl.max_processing_latency_s)))
        else:
            age = 0.0
        control_t = t + age
        speed = (float(gimbal_current.bullet_speed)
                 if gimbal_current.bullet_speed > 0.5 else float(self.geom.ball_speed_mps))

        # VERIFY 超时（弹着/裁判回执丢失时也能自恢复）
        if self.state == STATE_VERIFY:
            if control_t - self._last_shot_t >= self.ctrl.verify_timeout_s:
                self._finish_verify("timeout")

        debug: dict = {
            "state": self.state, "t": t, "shots": self.shots_fired,
            "detections": [], "pose_ok": False,
            "omega": 0.0, "omega_ready": False, "aim_err": None,
            "fire": False, "motion_model": "none", "omega_accel": 0.0,
            "processing_latency_s": round(age, 4),
        }

        # 1) 检测 + 候选选择（VERIFY 期间也检测，便于调试；但不用于控制）
        targets: List[TargetDetection] = []
        if frame_bgr is not None:
            targets = self.detector.detect(frame_bgr)
        self.last_targets = targets
        debug["detections"] = [d.to_dict() for d in targets]

        standby = [d for d in targets if d.state == STATE_STANDBY]
        if standby:
            if self._last_px is not None:
                lx, ly = self._last_px
                best = max(
                    standby,
                    key=lambda d: d.confidence
                    - 0.0025 * math.hypot(d.center[0] - lx, d.center[1] - ly),
                )
            else:
                best = max(standby, key=lambda d: d.confidence)
        else:
            best = None

        pose: Optional[TargetPose] = None
        if best is not None and frame_bgr is not None and gimbal_capture.valid:
            p = solve_target_pose(
                best, self.K, self.geom, gimbal_capture.yaw, gimbal_capture.pitch,
                max_reproj_px=self.ctrl.max_reproj_px * 2.0,
            )
            if p.ok and p.reproj_px <= self.ctrl.max_reproj_px and self._pose_sane(p.center_world):
                pose = p

        # 运动观测独立于靶编号：即使处于 VERIFY、换靶或尚未锁定，也持续
        # 送入 72° 相位跟踪器，作为后续大/小机关预测的数据源。
        if pose is not None and pose.center_world is not None:
            self.motion.add(t, pose.theta)

        # VERIFY：保持开火时指向，不更新控制
        if self.state == STATE_VERIFY:
            debug["pose_ok"] = pose is not None
            return self._hold_output(debug, STATE_VERIFY)

        # 2) 时间一致性锁定
        locked = False
        if pose is not None and best is not None:
            px = (float(best.center[0]), float(best.center[1]))
            consistent = False
            if self._lock_count > 0 and self._last_world is not None and pose.center_world is not None:
                # 用世界坐标做帧间一致性（云台运动会让像素大幅移动，但世界靶心不动）
                dist_w = float(np.linalg.norm(pose.center_world - self._last_world))
                consistent = dist_w <= self.ctrl.lock_gate_world_m
            if consistent:
                self._lock_count += 1
            else:
                # 目标切换或首帧：清空历史与锁定计数，从当前样本重新开始
                self._lock_count = 1
                self._hist.clear()
                self._omega_ema = None
                self._omega_ready = False
                self._settle = 0
            self._last_px = px
            self._last_world = None if pose.center_world is None else pose.center_world.copy()
            self._last_valid_t = t
            self._missed = 0
            self._last_pose = pose
            self._last_det = best
            locked = self._lock_count >= self.ctrl.lock_frames
        else:
            self._missed += 1
            if self._last_valid_t is None or t - self._last_valid_t > self.ctrl.lost_timeout_s:
                self._clear_tracking()
                self.state = STATE_SEARCH

        debug["pose_ok"] = pose is not None
        if pose is not None and pose.center_world is not None:
            debug["pose"] = {
                "center_world": [round(float(v), 5) for v in pose.center_world],
                "theta_rad": round(pose.theta, 5),
                "radius_m": round(pose.radius_m, 5),
                "reproj_px": round(pose.reproj_px, 4),
                "det_conf": round(best.confidence, 4) if best else None,
            }

        if not locked or pose is None:
            # 尚未稳定锁定：保持指向，等待多帧确认
            debug["lock_count"] = self._lock_count
            if self._lock_count == 0:
                self.state = STATE_SEARCH
            else:
                self.state = STATE_LOCK
            return self._hold_output(debug)

        # 3) 在线角运动模型（跨换靶 72° 相位跟踪，自动选择线性/二次/正弦模型）
        # 先触发拟合；ready 在拟合后才可知，不能提前短路。
        omega_hat = float(self.motion.velocity_at(t))
        ready = bool(self.motion.ready)
        omega_acc = float(self.motion.accel_at(t)) if ready else 0.0
        moving = bool(ready and self.motion.moving
                      and abs(omega_hat) >= self.ctrl.omega_zero_deadband)
        omega_use = omega_hat if moving else 0.0
        self.omega = omega_hat
        self.omega_ready = ready

        # 4) 预测拦截点：图像采集 -> 当前处理 -> 开火指令生效 -> 弹丸飞行
        #    全链路时延都叠加到运动模型的时间参数上；固定靶时退化为无提前量。
        delay_to_fire = age + float(self.ctrl.fire_latency_s)
        if moving:
            def _motion_delta(t_hit_from_fire: float) -> float:
                return self.motion.delta(t, t + delay_to_fire + max(0.0, float(t_hit_from_fire)))

            yaw_d, pitch_d, t_hit, P_pred, spawn = predict_intercept(
                self.geom, pose.theta, omega_hat, self.geom.target_radius_m, speed,
                init_yaw=gimbal_current.yaw, init_pitch=gimbal_current.pitch,
                lead_iters=self.ctrl.lead_iters,
                delta_angle_fn=_motion_delta,
            )
        else:
            yaw_d, pitch_d, t_hit, P_pred, spawn = predict_intercept(
                self.geom, pose.theta, 0.0, self.geom.target_radius_m, speed,
                init_yaw=gimbal_current.yaw, init_pitch=gimbal_current.pitch,
                lead_iters=self.ctrl.lead_iters,
            )
        yaw_d = float(np.clip(yaw_d, -self.geom.yaw_limit_rad, self.geom.yaw_limit_rad))
        pitch_d = float(np.clip(pitch_d, self.geom.pitch_min_rad, self.geom.pitch_max_rad))
        self._update_ff(control_t, yaw_d, pitch_d)

        # 5) 开火门限
        e_yaw = wrap_pi(yaw_d - gimbal_current.yaw)
        e_pitch = pitch_d - gimbal_current.pitch
        aim_err = max(abs(e_yaw), abs(e_pitch)) if gimbal_current.valid else float("inf")
        if gimbal_current.valid and ready and aim_err <= self.ctrl.aim_tol_rad:
            self._settle += 1
        else:
            self._settle = 0
        cooldown_ok = (control_t - self._last_shot_t) >= self.ctrl.cooldown_s
        limit_ok = self.ctrl.max_shots <= 0 or self.shots_fired < self.ctrl.max_shots
        # 位置解算残差小且本次目标连续可见时允许开火
        can_fire = (
            gimbal_current.valid and ready and cooldown_ok and limit_ok
            and self._settle >= self.ctrl.settle_frames
            and pose.reproj_px <= self.ctrl.max_reproj_px
        )

        self.state = STATE_AIM
        out = ControlOutput(
            mode=1, yaw=yaw_d, yaw_vel=self._ff_yaw, yaw_acc=0.0,
            pitch=pitch_d, pitch_vel=self._ff_pitch, pitch_acc=0.0,
            state=STATE_AIM, fire=False, debug=debug,
        )
        debug.update({
            "lock_count": self._lock_count,
            "theta_rad": round(pose.theta, 5),
            "omega": round(omega_hat, 4),
            "omega_accel": round(omega_acc, 4),
            "motion_model": getattr(self.motion._fit, "kind", "none"),
            "motion_rmse": round(float(getattr(self.motion._fit, "rmse_rad", 0.0)), 5),
            "omega_use": round(omega_use, 4),
            "omega_ready": bool(ready),
            "yaw_des": round(yaw_d, 5),
            "pitch_des": round(pitch_d, 5),
            "yaw_err": round(e_yaw, 5) if gimbal_current.valid else None,
            "pitch_err": round(e_pitch, 5) if gimbal_current.valid else None,
            "aim_err": round(aim_err, 5) if math.isfinite(aim_err) else None,
            "settle": self._settle,
            "ff": [round(self._ff_yaw, 4), round(self._ff_pitch, 4)],
            "t_hit": round(float(t_hit), 4),
            "delay_to_fire": round(delay_to_fire, 4),
            "P_pred": [round(float(v), 4) for v in P_pred],
        })

        if can_fire:
            self.shots_fired += 1
            self._last_shot_t = control_t
            self._hold_yaw = yaw_d
            self._hold_pitch = pitch_d
            self._settle = 0
            self.state = STATE_VERIFY
            out.mode = 2
            out.fire = True
            out.state = STATE_VERIFY
            debug["fire"] = True
            debug["state"] = STATE_VERIFY
            self.events.append({
                "kind": "fire", "t": round(control_t, 4), "t_image": round(t, 4),
                "shots": self.shots_fired,
                "yaw": round(yaw_d, 5), "pitch": round(pitch_d, 5),
                "omega": round(omega_hat, 4), "omega_accel": round(omega_acc, 4),
                "motion_model": getattr(self.motion._fit, "kind", "none"),
                "t_hit": round(float(t_hit), 4),
            })
        return out
