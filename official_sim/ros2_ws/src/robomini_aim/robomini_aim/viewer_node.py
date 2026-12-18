#!/usr/bin/env python3
"""实时相机查看节点：订阅官方仿真相机话题 /camera/image_raw，实时标注灯效并解算待激活靶位姿/枪管转角。

用途：在真实 Gazebo（robomini_sim）中完成考核任务 1~3 的实时演示与留证：
  * 任务 2：订阅 /camera/image_raw 并实时显示（支持弹窗或无头录制）；
  * 任务 1：在画面中标注“待激活 / 已激活”；
  * 任务 3：对每个待激活靶做 IPPE+LM PnP，叠加靶面坐标轴，并解算枪管所需 yaw/pitch
    与相对当前云台的转角 Δyaw/Δpitch（含重力下摆与在线角速度提前量）。

本节点只读相机/内参/云台反馈，不控制云台、不开火，也不读取裁判真值。
"""
from __future__ import annotations

import json
import math
import os
import signal
import threading
import time
from collections import deque
from typing import Dict, List, Optional

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from robomini_interfaces.msg import GimbalToVision

from .config import OfficialConfig
from .controller import GimbalState
from .detector import STATE_ACTIVATED, STATE_STANDBY, OfficialDetector
from .frame_utils import image_msg_to_bgr, stamp_to_sec
from .geometry import predict_intercept, wrap_pi
from .motion import MechanismMotionTracker
from .overlay import draw_scene, has_cjk_font
from .pose import solve_target_pose
from .time_sync import GimbalBuffer, VisionTimeSync


class FpsMeter:
    def __init__(self, window: int = 30) -> None:
        self._ts: deque = deque(maxlen=int(window))

    def tick(self) -> float:
        now = time.monotonic()
        self._ts.append(now)
        if len(self._ts) < 2:
            return 0.0
        span = self._ts[-1] - self._ts[0]
        return (len(self._ts) - 1) / span if span > 1e-6 else 0.0


class CameraViewerNode(Node):
    """任务 1~3 的 ROS 2 实时显示/录制节点。"""

    def __init__(self) -> None:
        super().__init__("robomini_camera_viewer")
        self.declare_parameter("side", "blue")
        side = str(self.get_parameter("side").value).lower()
        cfg = OfficialConfig.for_team(side)

        self.declare_parameter("headless", False)
        self.declare_parameter("show_window", True)
        self.declare_parameter("window_scale", 0.75)
        self.declare_parameter("output_video", "")
        self.declare_parameter("video_fps", 30.0)
        self.declare_parameter("snapshot_dir", "")
        self.declare_parameter("snapshot_interval_s", 2.0)
        self.declare_parameter("save_json", "")
        self.declare_parameter("max_frames", 0)
        self.declare_parameter("process_stride", 2)
        self.declare_parameter("jpeg_quality", 90)
        self.declare_parameter("show_pnp_axes", True)
        self.declare_parameter("d_s_min", int(cfg.detector.hsv_s_min))
        self.declare_parameter("d_v_min", int(cfg.detector.hsv_v_min))
        self.declare_parameter("d_min_confidence", float(cfg.detector.min_confidence))
        self.declare_parameter("d_min_area_px", float(cfg.detector.min_area_px))
        self.declare_parameter("d_min_fill", float(cfg.detector.min_fill))
        self.declare_parameter("d_min_solidity", float(cfg.detector.min_solidity))
        self.declare_parameter("d_aspect_min", float(cfg.detector.aspect_min))
        self.declare_parameter("d_aspect_max", float(cfg.detector.aspect_max))
        self.declare_parameter("adaptive_fallback", bool(cfg.detector.adaptive_fallback))

        cfg.detector.hsv_s_min = int(self.get_parameter("d_s_min").value)
        cfg.detector.hsv_v_min = int(self.get_parameter("d_v_min").value)
        cfg.detector.min_confidence = float(self.get_parameter("d_min_confidence").value)
        cfg.detector.min_area_px = float(self.get_parameter("d_min_area_px").value)
        cfg.detector.min_fill = float(self.get_parameter("d_min_fill").value)
        cfg.detector.min_solidity = float(self.get_parameter("d_min_solidity").value)
        cfg.detector.aspect_min = float(self.get_parameter("d_aspect_min").value)
        cfg.detector.aspect_max = float(self.get_parameter("d_aspect_max").value)
        cfg.detector.adaptive_fallback = bool(self.get_parameter("adaptive_fallback").value)

        self.cfg = cfg
        self.detector = OfficialDetector(cfg.detector)
        self.motion = MechanismMotionTracker(
            max_window_s=float(cfg.control.motion_window_s),
            holdout_s=float(cfg.control.motion_holdout_s),
            min_span_s=float(cfg.control.motion_min_span_s),
            min_samples=int(cfg.control.motion_min_samples),
            max_gap_s=float(cfg.control.motion_max_gap_s),
            max_rmse_rad=float(cfg.control.motion_max_rmse_rad),
        )
        self.K = cfg.camera.K()
        self._k_lock = threading.Lock()
        self._sync_lock = threading.Lock()
        self._time = VisionTimeSync(self._ros_clock_now)
        self.gimbal_buffer = GimbalBuffer(max_age_s=0.6)
        self._latest_gimbal: Optional[GimbalState] = None

        self.headless = bool(self.get_parameter("headless").value)
        self.show_window = bool(self.get_parameter("show_window").value) and not self.headless
        if self.show_window and os.name != "nt" and not os.environ.get("DISPLAY"):
            self.show_window = False
        self.window_scale = float(self.get_parameter("window_scale").value)
        self.output_video = str(self.get_parameter("output_video").value or "")
        self.video_fps = max(1.0, float(self.get_parameter("video_fps").value))
        self.snapshot_dir = str(self.get_parameter("snapshot_dir").value or "")
        self.snapshot_interval_s = max(0.0, float(self.get_parameter("snapshot_interval_s").value))
        self.save_json = str(self.get_parameter("save_json").value or "")
        self.max_frames = max(0, int(self.get_parameter("max_frames").value))
        self.process_stride = max(1, int(self.get_parameter("process_stride").value))
        self.jpeg_quality = int(self.get_parameter("jpeg_quality").value)
        self.show_axes = bool(self.get_parameter("show_pnp_axes").value)

        if self.snapshot_dir:
            os.makedirs(self.snapshot_dir, exist_ok=True)
        if self.save_json:
            parent = os.path.dirname(os.path.abspath(self.save_json))
            if parent:
                os.makedirs(parent, exist_ok=True)

        self._frame_idx = 0
        self._recv_idx = 0
        self._fps = FpsMeter()
        self._window_name = ("robomini_aim · 实时相机 / 灯效 / 位姿" if has_cjk_font()
                             else "robomini_aim | Live camera + detection + pose")
        self._window_ready = False
        self._writer: Optional[cv2.VideoWriter] = None
        self._video_written = 0
        self._last_snapshot = -1e9
        self._last_status_write = -1e9
        self._last_log = -1e9
        self._last_annotated: Optional[np.ndarray] = None
        self._stop_requested = False
        self._stop_timer = None

        self._image_group = MutuallyExclusiveCallbackGroup()
        self._camera_group = MutuallyExclusiveCallbackGroup()
        self._gimbal_group = ReentrantCallbackGroup()

        self.create_subscription(Image, "/camera/image_raw", self._on_image,
                                 qos_profile_sensor_data, callback_group=self._image_group)
        self.create_subscription(CameraInfo, "/camera/camera_info", self._on_camera_info,
                                 qos_profile_sensor_data, callback_group=self._camera_group)
        self.create_subscription(GimbalToVision, "/gimbal_to_vision", self._on_gimbal, 10,
                                 callback_group=self._gimbal_group)

        self.get_logger().info(
            f"robomini_camera_viewer 启动: side={side} window={self.show_window} "
            f"stride={self.process_stride} video={self.output_video or '-'} "
            f"snapshot_dir={self.snapshot_dir or '-'}"
        )

    # ------------------------------------------------------------------ 工具
    def _ros_clock_now(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _request_stop(self, reason: str) -> None:
        if self._stop_requested:
            return
        self._stop_requested = True
        self.get_logger().info(f"查看节点准备退出: {reason}")
        self._stop_timer = self.create_timer(0.05, self._do_shutdown)

    def _do_shutdown(self) -> None:
        if self._stop_timer is not None:
            self._stop_timer.cancel()
        if rclpy.ok():
            rclpy.shutdown()

    def close(self) -> None:
        writer = self._writer
        self._writer = None
        if writer is not None:
            try:
                writer.release()
            except Exception:  # noqa: BLE001
                pass
            try:
                self.get_logger().info(
                    f"已保存录像: {self.output_video}（{self._video_written} 帧 @ {self.video_fps:.1f} fps）")
            except Exception:  # noqa: BLE001
                pass
        if self._window_ready:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
            self._window_ready = False

    # ------------------------------------------------------------------ 回调
    def _on_camera_info(self, msg: CameraInfo) -> None:
        k = list(msg.k)
        if len(k) >= 9 and abs(k[0]) > 1.0 and abs(k[4]) > 1.0:
            K = np.array(k, dtype=np.float64).reshape(3, 3)
            with self._k_lock:
                self.K = K
            if not getattr(self, "_logged_K", False):
                self._logged_K = True
                self.get_logger().info(
                    f"相机内参: fx={K[0, 0]:.2f} fy={K[1, 1]:.2f} "
                    f"cx={K[0, 2]:.2f} cy={K[1, 2]:.2f} {msg.width}x{msg.height}"
                )

    def _on_gimbal(self, msg: GimbalToVision) -> None:
        try:
            yaw = float(msg.yaw)
            pitch = float(msg.pitch)
            yaw_vel = float(msg.yaw_vel)
            pitch_vel = float(msg.pitch_vel)
            bullet_speed = float(msg.bullet_speed)
            bullet_count = int(msg.bullet_count)
        except (TypeError, ValueError):
            return
        if not all(math.isfinite(v) for v in (yaw, pitch, yaw_vel, pitch_vel, bullet_speed)):
            return
        if bullet_speed <= 0.0:
            bullet_speed = float(self.cfg.geometry.ball_speed_mps)
        mono_now = time.monotonic()
        stamp = self._time.gimbal_stamp(mono_now)
        st = GimbalState(
            yaw=yaw, pitch=pitch, yaw_vel=yaw_vel, pitch_vel=pitch_vel,
            bullet_speed=bullet_speed, bullet_count=bullet_count,
            valid=True, stamp=float(stamp) if stamp is not None else 0.0,
        )
        with self._sync_lock:
            self._latest_gimbal = st
            if stamp is not None:
                self.gimbal_buffer.add(float(stamp), st)

    def _solve_and_draw(self, bgr: np.ndarray, t: float, mono_recv: float
                        ) -> tuple[np.ndarray, List, Dict[int, object], Dict[int, dict], dict]:
        t_start = time.perf_counter()
        with self._k_lock:
            K = self.K.copy()
        with self._sync_lock:
            g_cap = self.gimbal_buffer.at(t)
            if g_cap is None:
                g_cap = self._latest_gimbal
            g_now = self._latest_gimbal or self.gimbal_buffer.latest()
        if g_cap is None:
            g_cap = GimbalState(bullet_speed=self.cfg.geometry.ball_speed_mps, valid=False)
        if g_now is None:
            g_now = g_cap

        dets = self.detector.detect(bgr)
        poses: Dict[int, object] = {}
        aims: Dict[int, dict] = {}
        best_standby = None
        best_conf = -1.0
        for idx, det in enumerate(dets):
            if det.state != STATE_STANDBY:
                continue
            if not g_cap.valid:
                continue
            pose = solve_target_pose(det, K, self.cfg.geometry, g_cap.yaw, g_cap.pitch,
                                     max_reproj_px=self.cfg.control.max_reproj_px * 2.0)
            if pose.ok and pose.center_world is not None:
                poses[idx] = pose
                self.motion.add(t, pose.theta)
                if det.confidence > best_conf:
                    best_conf = det.confidence
                    best_standby = idx
        if best_standby is not None:
            pose = poses[best_standby]
            omega = float(self.motion.velocity_at(t))
            ready = bool(self.motion.ready)
            moving = bool(ready and self.motion.moving
                          and abs(omega) >= self.cfg.control.omega_zero_deadband)
            speed = float(g_cap.bullet_speed) if g_cap.bullet_speed > 0.5                 else float(self.cfg.geometry.ball_speed_mps)
            if moving:
                def _delta(t_hit: float) -> float:
                    return self.motion.delta(t, t + max(0.0, float(t_hit)))

                yaw_d, pitch_d, t_hit, P_pred, _ = predict_intercept(
                    self.cfg.geometry, pose.theta, omega, self.cfg.geometry.target_radius_m,
                    speed, init_yaw=g_cap.yaw, init_pitch=g_cap.pitch,
                    lead_iters=self.cfg.control.lead_iters, delta_angle_fn=_delta,
                )
            else:
                yaw_d, pitch_d, t_hit, P_pred, _ = predict_intercept(
                    self.cfg.geometry, pose.theta, 0.0, self.cfg.geometry.target_radius_m,
                    speed, init_yaw=g_cap.yaw, init_pitch=g_cap.pitch,
                    lead_iters=self.cfg.control.lead_iters,
                )
                omega = 0.0
            dyaw = wrap_pi(yaw_d - g_cap.yaw)
            dpitch = pitch_d - g_cap.pitch
            aims[best_standby] = {
                "index": int(best_standby), "theta_rad": float(pose.theta),
                "center_world": [float(v) for v in pose.center_world],
                "radius_m": float(pose.radius_m), "reproj_px": float(pose.reproj_px),
                "yaw_target_rad": float(yaw_d), "pitch_target_rad": float(pitch_d),
                "delta_yaw_rad": float(dyaw), "delta_pitch_rad": float(dpitch),
                "omega_rad_s": float(omega), "motion_model": getattr(self.motion._fit, "kind", "none"),
                "t_hit_s": float(t_hit),
                "P_pred": [float(v) for v in P_pred],
                "bullet_speed_mps": float(speed),
            }

        n_sb = sum(1 for d in dets if d.state == STATE_STANDBY)
        n_act = sum(1 for d in dets if d.state == STATE_ACTIVATED)
        fps = self._fps.tick()
        H, W = bgr.shape[:2]
        cjk = has_cjk_font()
        def _t(zh: str, en: str) -> str:
            return zh if cjk else en
        hud: List[str] = [
            _t(f"ROS 2 /camera/image_raw   {W}×{H}   处理帧率 {fps:4.1f} FPS   帧号 {self._frame_idx:05d}",
               f"ROS 2 /camera/image_raw  {W}x{H}  {fps:4.1f} FPS  frame {self._frame_idx:05d}"),
            _t(f"检出：待激活 {n_sb} 个 · 已激活 {n_act} 个",
               f"Detected: PENDING {n_sb} | ACTIVE {n_act}"),
        ]
        if best_standby is not None:
            p = poses[best_standby]
            a = aims[best_standby]
            c = a["center_world"]
            hud += [
                _t(f"[OK] 待激活靶 #{best_standby + 1}: P=({c[0]:+.3f}, {c[1]:+.3f}, {c[2]:+.3f}) m  "
                   f"θ={math.degrees(a['theta_rad']):+.2f}°  r={a['radius_m'] * 1000:.1f} mm  重投影 {a['reproj_px']:.2f} px",
                   f"[OK] PENDING #{best_standby + 1}: P=({c[0]:+.3f}, {c[1]:+.3f}, {c[2]:+.3f}) m  "
                   f"theta={math.degrees(a['theta_rad']):+.2f} deg  r={a['radius_m'] * 1000:.1f} mm  reproj={a['reproj_px']:.2f} px"),
                _t(f"枪管目标角：yaw={math.degrees(a['yaw_target_rad']):+.3f}°  "
                   f"pitch={math.degrees(a['pitch_target_rad']):+.3f}°（含重力下摆）",
                   f"Aim angle: yaw={math.degrees(a['yaw_target_rad']):+.3f} deg  "
                   f"pitch={math.degrees(a['pitch_target_rad']):+.3f} deg (with gravity)"),
                _t(f"所需转角：Δyaw={math.degrees(a['delta_yaw_rad']):+.3f}°  "
                   f"Δpitch={math.degrees(a['delta_pitch_rad']):+.3f}°",
                   f"Delta: dyaw={math.degrees(a['delta_yaw_rad']):+.3f} deg  "
                   f"dpitch={math.degrees(a['delta_pitch_rad']):+.3f} deg"),
                _t(f"运动模型：ω={a['omega_rad_s']:+.3f} rad/s  {a['motion_model']}  "
                   f"T_hit={a['t_hit_s'] * 1000:.1f} ms",
                   f"Motion: omega={a['omega_rad_s']:+.3f} rad/s  {a['motion_model']}  "
                   f"T_hit={a['t_hit_s'] * 1000:.1f} ms"),
            ]
        elif n_sb > 0 and not g_cap.valid:
            hud.append(_t("[!] 已检测到待激活靶，但尚未收到 /gimbal_to_vision，无法解算 PnP 位姿",
                          "[!] Pending target detected, waiting for /gimbal_to_vision (no PnP yet)"))
        elif n_sb > 0:
            hud.append(_t("[!] 已检测到待激活靶，但 PnP 位姿未通过校验（查看灯条/阈值）",
                          "[!] Pending target detected, PnP rejected (check bars/thresholds)"))
        else:
            hud.append(_t("扫描中：未发现待激活靶（四灯全亮）",
                          "Scanning: no pending target (4-bar pattern)"))
        hud.append(_t(f"云台反馈：yaw={g_cap.yaw:+.3f} rad  pitch={g_cap.pitch:+.3f} rad  "
                      f"弹速={g_cap.bullet_speed:.1f} m/s"
                      + ("" if g_cap.valid else "  [无效/等待中]"),
                      f"Gimbal: yaw={g_cap.yaw:+.3f} rad  pitch={g_cap.pitch:+.3f} rad  "
                      f"speed={g_cap.bullet_speed:.1f} m/s"
                      + ("" if g_cap.valid else "  [invalid/waiting]")))
        if self.output_video:
            hud.append(_t(f"录制到：{os.path.basename(self.output_video)}（{self.video_fps:.0f} fps 回放）",
                          f"Recording: {os.path.basename(self.output_video)} ({self.video_fps:.0f} fps playback)"))
        if self.show_window:
            hud.append(_t("操作：Q / ESC 退出 · S 保存当前截图",
                          "Keys: Q / ESC quit | S snapshot"))

        annotated = draw_scene(
            bgr.copy(), dets, poses, aims, K, hud, show_axes=self.show_axes,
            title=_t("任务 2/3 · 实时相机 + 灯效识别 + 位姿/转角",
                     "Task 2/3 | Live camera + light detection + pose/aim"),
        )
        info = {
            "t_image": t,
            "gimbal_capture": {"yaw": g_cap.yaw, "pitch": g_cap.pitch, "valid": g_cap.valid},
            "gimbal_now": {"yaw": g_now.yaw, "pitch": g_now.pitch, "valid": g_now.valid},
            "processing_ms": round((time.perf_counter() - t_start) * 1000.0, 2),
            "detections": [d.to_dict() for d in dets],
            "poses": [
                {"index": idx, "state": dets[idx].state,
                 "center_world": [round(float(v), 5) for v in poses[idx].center_world],
                 "theta_rad": round(float(poses[idx].theta), 5),
                 "radius_m": round(float(poses[idx].radius_m), 5),
                 "reproj_px": round(float(poses[idx].reproj_px), 4)}
                for idx in sorted(poses.keys())
            ],
            "aim": {str(k): {kk: vv for kk, vv in v.items()} for k, v in aims.items()},
        }
        return annotated, dets, poses, aims, info

    # ------------------------------------------------------------------ 主处理
    def _on_image(self, msg: Image) -> None:
        mono_recv = time.monotonic()
        self._recv_idx += 1
        # 查看节点与 aim_node 同机运行时默认隔帧处理（60 Hz -> 30 Hz），
        # 把 CPU 留给自瞄控制闭环；需要逐帧观察时设 process_stride:=1。
        if self.process_stride > 1 and (self._recv_idx % self.process_stride) != 0:
            return
        bgr = image_msg_to_bgr(msg)
        if bgr is None:
            self.get_logger().warn(
                f"不支持的图像编码 {msg.encoding!r} 或空数据", throttle_duration_sec=5.0
            )
            return
        prev_source = self._time.source
        stamp = stamp_to_sec(msg.header.stamp)
        t = self._time.on_image(stamp, mono_recv)
        if prev_source != "unknown" and prev_source != self._time.source:
            with self._sync_lock:
                self.gimbal_buffer.clear()
        if self._time.needs_fallback_warning:
            self.get_logger().warn("图像 header.stamp 为 0，查看节点改用内部连续时钟")
        if self._time.needs_wall_clock_warning:
            self.get_logger().warn(
                "ROS 时钟不是仿真时钟（use_sim_time 未生效？），云台时间由图像到达时刻映射到图像时间域"
            )

        self._frame_idx += 1
        annotated, dets, poses, aims, info = self._solve_and_draw(bgr, t, mono_recv)
        self._last_annotated = annotated

        # 录像：每个处理帧都写入，回放帧率由 video_fps 指定。
        # 这样在 GPU 实时环境（stride=2 时约 30 Hz）默认可 1:1 回放，
        # 在 WSL CPU 慢渲染下也不会因墙钟抖动而漏写或只写一帧。
        if self.output_video:
            if self._writer is None:
                path = os.path.abspath(self.output_video)
                os.makedirs(os.path.dirname(path), exist_ok=True)
                H, W = annotated.shape[:2]
                fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                self._writer = cv2.VideoWriter(path, fourcc, self.video_fps, (W, H))
                if not self._writer.isOpened():
                    self.get_logger().error(f"无法创建录像文件: {path}")
                    self._writer = None
                    self.output_video = ""
            if self._writer is not None:
                self._writer.write(annotated)
                self._video_written += 1

        # 周期截图 + JSON（真实 Gazebo 下的任务 1~3 留证）
        now_s = time.monotonic()
        if self.snapshot_dir and dets and (now_s - self._last_snapshot >= self.snapshot_interval_s):
            self._save_snapshot(annotated, info, prefix="viewer")
            self._last_snapshot = now_s
        if self.save_json and (now_s - self._last_status_write >= 0.5):
            try:
                with open(self.save_json, "w", encoding="utf-8") as f:
                    json.dump(info, f, ensure_ascii=False, indent=2)
            except OSError:
                pass
            self._last_status_write = now_s

        if dets and now_s - self._last_log >= 2.0:
            sb = [d for d in dets if d.state == STATE_STANDBY]
            act = [d for d in dets if d.state == STATE_ACTIVATED]
            msg_log = f"实时检出 待激活 {len(sb)} · 已激活 {len(act)}"
            if sb:
                a = next(iter(aims.values()), None)
                if a is not None:
                    msg_log += (f"；待激活靶 yaw={math.degrees(a['yaw_target_rad']):+.2f}° "
                                f"pitch={math.degrees(a['pitch_target_rad']):+.2f}°")
                else:
                    msg_log += "；PnP 未通过（检查灯条质量/阈值）"
            self.get_logger().info(msg_log)
            self._last_log = now_s

        if self.show_window:
            if not self._window_ready:
                try:
                    cv2.namedWindow(self._window_name, cv2.WINDOW_NORMAL)
                    H, W = annotated.shape[:2]
                    cv2.resizeWindow(self._window_name, int(W * self.window_scale), int(H * self.window_scale))
                    self._window_ready = True
                except cv2.error as exc:
                    self.get_logger().warn(f"无法创建窗口（转无头模式）: {exc}")
                    self.show_window = False
            if self._window_ready:
                try:
                    cv2.imshow(self._window_name, annotated)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord("q"), ord("Q")):
                        self._request_stop("按下 Q/ESC")
                        return
                    if key in (ord("s"), ord("S")):
                        self._save_snapshot(annotated, info, prefix="manual")
                except cv2.error:
                    self.show_window = False

        if self.max_frames > 0 and self._frame_idx >= self.max_frames:
            self._request_stop(f"达到 max_frames={self.max_frames}")

    def _save_snapshot(self, annotated: np.ndarray, info: dict, prefix: str = "viewer") -> None:
        if not self.snapshot_dir:
            return
        out_dir = os.path.abspath(self.snapshot_dir)
        os.makedirs(out_dir, exist_ok=True)
        base = os.path.join(out_dir, f"{prefix}_{self._frame_idx:06d}")
        ok, buf = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        if ok:
            try:
                buf.tofile(base + ".jpg")
            except OSError:
                return
        try:
            with open(base + ".json", "w", encoding="utf-8") as f:
                json.dump(info, f, ensure_ascii=False, indent=2)
        except OSError:
            pass
        self.get_logger().info(f"已保存截图与位姿 JSON: {base}.jpg/.json")

    def destroy_node(self) -> None:
        self.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraViewerNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 退出时先忽略重复 SIGINT/SIGTERM，确保 mp4 writer 一定 release 并写入 moov。
        try:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
        except (ValueError, OSError):
            pass
        node.close()
        try:
            executor.shutdown()
        except BaseException:  # noqa: BLE001
            pass
        try:
            node.destroy_node()
        except BaseException:  # noqa: BLE001
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except BaseException:  # noqa: BLE001
                pass


if __name__ == "__main__":
    main()

