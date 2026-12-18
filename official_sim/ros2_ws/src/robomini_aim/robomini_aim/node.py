#!/usr/bin/env python3
"""robomini_sim 官方仿真视觉节点：订阅相机/云台，发布 /vision_to_gimbal。

订阅：
  /camera/image_raw      sensor_msgs/Image       官方 1280x720@60Hz 相机（launcher pitch_link）
  /camera/camera_info    sensor_msgs/CameraInfo  在线更新内参
  /gimbal_to_vision      robomini_interfaces/GimbalToVision  云台实测角/角速度/弹速
  /rune/hit              robomini_interfaces/RuneHit         命中/无效命中回执（结束 VERIFY）
发布：
  /vision_to_gimbal      robomini_interfaces/VisionToGimbal  mode 1 控云台 / 2 开火一帧

说明：算法只使用相机图像、相机内参、云台反馈与 /rune/hit 回执，**不访问裁判内部状态**。
漏靶/脱靶由 VERIFY 超时自恢复，阶段切换与新待激活靶完全由图像检测得到。

线程模型：使用 MultiThreadedExecutor。图像与 CameraInfo 放在互斥回调组中，云台反馈与命中
回执放在可重入回调组中，并用锁保护控制器状态。这样云台 200 Hz 反馈不会被图像处理阻塞，
图像回调内部也不会重入。节点实测“图像采集 -> 发布指令”的链路时延并送入预测器补偿。
"""
from __future__ import annotations

import json
import math
import os
import signal
import threading
import time
from typing import Optional

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from robomini_interfaces.msg import GimbalToVision, RuneHit, VisionToGimbal

from .config import OfficialConfig
from .controller import GimbalState, OfficialAimController
from .frame_utils import image_msg_to_bgr, stamp_to_sec
from .time_sync import GimbalBuffer, VisionTimeSync
from .visual import draw_debug


class RobominiAimNode(Node):
    """能量机关自瞄 ROS 2 节点。"""

    def __init__(self) -> None:
        super().__init__("robomini_aim_node")
        self.declare_parameter("side", "blue")
        side = str(self.get_parameter("side").value).lower()
        cfg = OfficialConfig.for_team(side)

        # 检测/控制参数均可从命令行覆盖，便于在真实 Gazebo 渲染下整定
        self.declare_parameter("debug_dir", "")
        self.declare_parameter("debug_stride", 3)
        self.declare_parameter("aim_tol_rad", float(cfg.control.aim_tol_rad))
        self.declare_parameter("omega_zero_deadband", float(cfg.control.omega_zero_deadband))
        self.declare_parameter("fire_latency_s", float(cfg.control.fire_latency_s))
        self.declare_parameter("d_s_min", int(cfg.detector.hsv_s_min))
        self.declare_parameter("d_v_min", int(cfg.detector.hsv_v_min))
        self.declare_parameter("d_min_confidence", float(cfg.detector.min_confidence))
        self.declare_parameter("d_min_area_px", float(cfg.detector.min_area_px))
        self.declare_parameter("d_min_fill", float(cfg.detector.min_fill))
        self.declare_parameter("d_min_solidity", float(cfg.detector.min_solidity))
        self.declare_parameter("d_aspect_min", float(cfg.detector.aspect_min))
        self.declare_parameter("d_aspect_max", float(cfg.detector.aspect_max))
        self.declare_parameter("adaptive_fallback", bool(cfg.detector.adaptive_fallback))
        self.declare_parameter("max_shots", int(cfg.control.max_shots))
        self.declare_parameter("slow_frame_warn_ms", 15.0)
        self.declare_parameter("stale_frame_s", 0.12)
        self.declare_parameter("trace_path", "")

        cfg.control.aim_tol_rad = float(self.get_parameter("aim_tol_rad").value)
        cfg.control.omega_zero_deadband = float(self.get_parameter("omega_zero_deadband").value)
        cfg.control.fire_latency_s = float(self.get_parameter("fire_latency_s").value)
        cfg.control.max_shots = int(self.get_parameter("max_shots").value)
        cfg.detector.hsv_s_min = int(self.get_parameter("d_s_min").value)
        cfg.detector.hsv_v_min = int(self.get_parameter("d_v_min").value)
        cfg.detector.min_confidence = float(self.get_parameter("d_min_confidence").value)
        cfg.detector.min_area_px = float(self.get_parameter("d_min_area_px").value)
        cfg.detector.min_fill = float(self.get_parameter("d_min_fill").value)
        cfg.detector.min_solidity = float(self.get_parameter("d_min_solidity").value)
        cfg.detector.aspect_min = float(self.get_parameter("d_aspect_min").value)
        cfg.detector.aspect_max = float(self.get_parameter("d_aspect_max").value)
        cfg.detector.adaptive_fallback = bool(self.get_parameter("adaptive_fallback").value)
        self.slow_frame_warn_ms = float(self.get_parameter("slow_frame_warn_ms").value)
        self.stale_frame_s = max(0.02, float(self.get_parameter("stale_frame_s").value))
        self.trace_path = str(self.get_parameter("trace_path").value or "")

        self.debug_dir = str(self.get_parameter("debug_dir").value or "")
        self.debug_stride = max(1, int(self.get_parameter("debug_stride").value))
        if self.debug_dir:
            os.makedirs(self.debug_dir, exist_ok=True)
        self._trace_fp = None
        if self.trace_path:
            parent = os.path.dirname(os.path.abspath(self.trace_path))
            if parent:
                os.makedirs(parent, exist_ok=True)
            self._trace_fp = open(self.trace_path, "w", encoding="utf-8")
        self.cfg = cfg
        self.controller = OfficialAimController(cfg)
        self._ctrl_lock = threading.Lock()
        self._sync_lock = threading.Lock()
        self._stats_lock = threading.Lock()

        # 时间对齐：GimbalBuffer 按图像时刻取云台角；两个不同时间域绝不混用
        self._time = VisionTimeSync(self._ros_clock_now)
        self.gimbal_buffer = GimbalBuffer(max_age_s=0.6)
        self._latest_gimbal: Optional[GimbalState] = None

        self._frame_idx = 0
        self._state_prev = ""
        self._shots_seen = 0
        self._hits_seen = 0
        self._invalid_hits_seen = 0
        self._step_s_ema = 0.010
        self._stale_dropped = 0

        # 回调组：图像/CameraInfo 串行，云台/命中可并发
        self._image_group = MutuallyExclusiveCallbackGroup()
        self._camera_group = MutuallyExclusiveCallbackGroup()
        self._gimbal_group = ReentrantCallbackGroup()
        self._hit_group = ReentrantCallbackGroup()

        self.pub = self.create_publisher(VisionToGimbal, "/vision_to_gimbal", 10)
        self.create_subscription(Image, "/camera/image_raw", self._on_image,
                                 qos_profile_sensor_data, callback_group=self._image_group)
        self.create_subscription(CameraInfo, "/camera/camera_info", self._on_camera_info,
                                 qos_profile_sensor_data, callback_group=self._camera_group)
        self.create_subscription(GimbalToVision, "/gimbal_to_vision", self._on_gimbal, 10,
                                 callback_group=self._gimbal_group)
        self.create_subscription(RuneHit, "/rune/hit", self._on_hit, 10,
                                 callback_group=self._hit_group)

        self.get_logger().info(
            f"robomini_aim_node 启动: side={side} fx={cfg.camera.fx:.2f} "
            f"ball_speed={cfg.geometry.ball_speed_mps:.2f} "
            f"fire_latency={cfg.control.fire_latency_s * 1000:.1f}ms "
            f"adaptive_fallback={cfg.detector.adaptive_fallback} "
            f"debug_dir={self.debug_dir or '-'}"
        )

    # ------------------------------------------------------------------ 时钟
    def _ros_clock_now(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    # ------------------------------------------------------------------ 回调
    def _on_camera_info(self, msg: CameraInfo) -> None:
        k = list(msg.k)
        if len(k) >= 9 and abs(k[0]) > 1.0 and abs(k[4]) > 1.0:
            K = np.array(k, dtype=np.float64).reshape(3, 3)
            with self._ctrl_lock:
                self.controller.set_camera_info(K, width=int(msg.width), height=int(msg.height))
            if not getattr(self, "_logged_K", False):
                self._logged_K = True
                self.get_logger().info(
                    f"相机内参已更新: fx={K[0, 0]:.2f} fy={K[1, 1]:.2f} "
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
            self.get_logger().warn("忽略包含非有限值的 /gimbal_to_vision 消息",
                                   throttle_duration_sec=5.0)
            return
        if bullet_speed <= 0.0:
            bullet_speed = float(self.cfg.geometry.ball_speed_mps)
        # 仿真接口的 q 来自 pitch_link 上 200 Hz IMU，比 20 Hz 的关节状态新鲜得多。
        # PnP 世界坐标换算对云台角非常敏感（2 m 处 0.01 rad 云台角误差约造成
        # 0.057 rad 的靶极角误差），因此优先用 q 分解出当前 yaw/pitch；q 与状态角
        # 明显不一致时再回退到 msg.yaw/pitch。
        imu_yaw, imu_pitch, imu_ok = 0.0, 0.0, False
        try:
            q = [float(v) for v in msg.q]
        except (TypeError, ValueError):
            q = []
        if len(q) == 4 and all(math.isfinite(v) for v in q):
            n = math.sqrt(sum(v * v for v in q))
            if 0.5 < n < 1.5:
                w, x, y, z = (v / n for v in q)
                yaw_world = math.atan2(2.0 * (x * y + w * z), 1.0 - 2.0 * (y * y + z * z))
                imu_pitch = math.atan2(2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y))
                imu_yaw = math.atan2(math.sin(yaw_world - float(self.cfg.geometry.base_yaw_rad)),
                                     math.cos(yaw_world - float(self.cfg.geometry.base_yaw_rad)))
                if (abs(math.atan2(math.sin(imu_yaw - yaw), math.cos(imu_yaw - yaw))) < 0.35
                        and abs(imu_pitch - pitch) < 0.35):
                    imu_ok = True
        yaw_use = imu_yaw if imu_ok else yaw
        pitch_use = imu_pitch if imu_ok else pitch
        mono_now = time.monotonic()
        stamp = self._time.gimbal_stamp(mono_now)
        st = GimbalState(
            yaw=yaw_use, pitch=pitch_use, yaw_vel=yaw_vel, pitch_vel=pitch_vel,
            bullet_speed=bullet_speed, bullet_count=bullet_count,
            valid=True, stamp=float(stamp) if stamp is not None else 0.0,
            state_yaw=yaw, state_pitch=pitch,
            imu_yaw=imu_yaw, imu_pitch=imu_pitch, imu_ok=imu_ok,
        )
        with self._sync_lock:
            self._latest_gimbal = st
            if stamp is not None:
                self.gimbal_buffer.add(float(stamp), st)

    def _on_hit(self, msg: RuneHit) -> None:
        valid = bool(msg.valid)
        score = int(msg.score)
        with self._stats_lock:
            if valid:
                self._hits_seen += 1
            else:
                self._invalid_hits_seen += 1
            hits = self._hits_seen
            invalid = self._invalid_hits_seen
        self.get_logger().info(
            f"/rune/hit target={int(msg.target)} valid={valid} score={score} "
            f"was_pending={bool(msg.was_pending)} ball={msg.ball} speed={msg.speed:.2f} "
            f"累计有效命中={hits} 无效命中={invalid}"
        )
        with self._ctrl_lock:
            self.controller.notify_hit(valid, int(msg.target), score)

    # ------------------------------------------------------------------ 主处理
    def _on_image(self, msg: Image) -> None:
        mono_recv = time.monotonic()
        t_proc0 = time.perf_counter()
        prev_source = self._time.source
        stamp = stamp_to_sec(msg.header.stamp)
        t = self._time.on_image(stamp, mono_recv)
        if prev_source != "unknown" and prev_source != self._time.source:
            with self._sync_lock:
                self.gimbal_buffer.clear()
        if self._time.needs_fallback_warning:
            self.get_logger().warn(
                "图像 header.stamp 为 0，改用节点内部连续时钟（不与墙钟混用）；"
                "时间对齐精度会下降，请检查仿真/相机驱动是否填写时间戳"
            )
        if self._time.needs_wall_clock_warning:
            self.get_logger().warn(
                "ROS 时钟不是仿真时钟（use_sim_time 未生效？），云台时间由图像到达时刻映射到图像时间域"
            )

        # 丢帧保护：若图像在仿真时间域已经过旧（处理队列积压），跳过该帧，
        # 始终用最新画面闭环；否则移动靶的延迟会不断累积。
        now_sim = None
        if self._time.source == "stamp" and self._time.clock_is_sim():
            now_sim = self._time.now_t(t, mono_recv, time.monotonic())
            if now_sim - t > self.stale_frame_s:
                self._stale_dropped += 1
                self.get_logger().warn(
                    f"跳过过期图像帧 {self._stale_dropped} 帧：age={(now_sim - t) * 1000:.1f} ms",
                    throttle_duration_sec=3.0,
                )
                return

        bgr = image_msg_to_bgr(msg)
        if bgr is None:
            self.get_logger().warn(
                f"不支持的图像编码 {msg.encoding!r} 或空数据", throttle_duration_sec=5.0
            )
            return

        # 取曝光时刻的云台角（PnP 用）与当前最新云台角（伺服误差判断用）
        with self._sync_lock:
            g_cap = self.gimbal_buffer.at(t)
            if g_cap is None:
                g_cap = self._latest_gimbal
            g_now = self._latest_gimbal
            if g_now is None:
                g_now = self.gimbal_buffer.latest()
        if g_cap is None:
            g_cap = GimbalState(bullet_speed=self.cfg.geometry.ball_speed_mps, valid=False)
        if g_now is None:
            g_now = g_cap

        # 估计从图像采集到指令实际发出的链路时延，补偿检测/发布耗时
        mono_before = time.monotonic()
        age_before = max(0.0, mono_before - mono_recv)
        step_ema = max(0.0, float(self._step_s_ema))
        if self._time.source == "stamp" and self._time.clock_is_sim():
            # 仿真时钟下 now_t 已直接是当前仿真时刻；step_ema 是墙钟秒，不能直接加到
            # 仿真时间上（RTF<1 时会被放大约 1/RTF 倍，移动靶提前量会明显偏大）。
            now_t = self._time.now_t(t, mono_recv, mono_before)
        else:
            now_t = None
        proc_latency = min(age_before + step_ema,
                           float(self.cfg.control.max_processing_latency_s))

        with self._ctrl_lock:
            out = self.controller.step(
                bgr, t, g_cap,
                gimbal_now=g_now,
                now_t=now_t,
                processing_latency_s=proc_latency,
            )
            targets = list(self.controller.last_targets)
            K = self.controller.K.copy()

        cmd = VisionToGimbal()
        cmd.mode = int(out.mode)
        cmd.yaw = float(out.yaw)
        cmd.yaw_vel = float(out.yaw_vel)
        cmd.yaw_acc = float(out.yaw_acc)
        cmd.pitch = float(out.pitch)
        cmd.pitch_vel = float(out.pitch_vel)
        cmd.pitch_acc = float(out.pitch_acc)
        self.pub.publish(cmd)

        # 统计单帧耗时，60 Hz 预算 16.7 ms
        step_s = max(0.0, time.monotonic() - mono_before)
        self._step_s_ema = 0.85 * self._step_s_ema + 0.15 * step_s
        total_ms = (time.perf_counter() - t_proc0) * 1000.0
        if total_ms > self.slow_frame_warn_ms:
            self.get_logger().warn(
                f"单帧处理 {total_ms:.1f} ms 超过 {self.slow_frame_warn_ms:.1f} ms 预算"
                f"（step≈{step_s * 1000:.1f} ms），建议降低分辨率或检查 CPU 占用",
                throttle_duration_sec=2.0,
            )

        with self._stats_lock:
            self._frame_idx += 1
            frame_idx = self._frame_idx
            shots_seen = self._shots_seen
        # 日志：状态/开火/命中
        dbg = out.debug
        if out.fire:
            with self._stats_lock:
                self._shots_seen += 1
                shots_seen = self._shots_seen
            self.get_logger().info(
                f"开火 #{shots_seen}: yaw={out.yaw:+.4f} pitch={out.pitch:+.4f} "
                f"omega={dbg.get('omega', 0.0):+.3f} model={dbg.get('motion_model', '?')} "
                f"delay={dbg.get('delay_to_fire', 0.0) * 1000:.1f}ms "
                f"t_hit={dbg.get('t_hit')} aim_err={dbg.get('aim_err')}"
            )
        if out.state != self._state_prev:
            self.get_logger().info(
                f"状态 {self._state_prev or '-'} -> {out.state} "
                f"(发弹={shots_seen} 有效命中={self._hits_seen})"
            )
            self._state_prev = out.state

        if self._trace_fp is not None:
            rec = {
                "frame": frame_idx, "t": round(t, 4),
                "now": round(t + (now_t - t if now_t is not None else 0.0), 4),
                "state": out.state, "pose_ok": bool(dbg.get("pose_ok")),
                "lock_count": dbg.get("lock_count"),
                "theta": dbg.get("theta_rad"),
                "theta_used": dbg.get("theta_used"),
                "reproj": dbg.get("reproj_px"),
                "center": dbg.get("center_world"),
                "omega": dbg.get("omega"), "ready": dbg.get("omega_ready"),
                "static": dbg.get("static"), "motion_ok": dbg.get("motion_ok"),
                "model": dbg.get("motion_model"), "rmse": dbg.get("motion_rmse"),
                "aim_err": dbg.get("aim_err"), "settle": dbg.get("settle"),
                "fire": bool(out.fire),
                "g_cap": [round(g_cap.yaw, 4), round(g_cap.pitch, 4)] if g_cap.valid else None,
                "g_now": [round(g_now.yaw, 4), round(g_now.pitch, 4)] if g_now.valid else None,
                "g_state": [round(g_cap.state_yaw, 4), round(g_cap.state_pitch, 4)] if g_cap.valid else None,
                "g_imu": [round(g_cap.imu_yaw, 4), round(g_cap.imu_pitch, 4)] if g_cap.imu_ok else None,
                "cmd": [round(out.yaw, 4), round(out.pitch, 4)],
            }
            try:
                self._trace_fp.write(json.dumps(rec, ensure_ascii=False) + "\n")
                if frame_idx % 30 == 0:
                    self._trace_fp.flush()
            except OSError:
                pass

        if self.debug_dir:
            if frame_idx % self.debug_stride == 0 or out.fire:
                canvas = draw_debug(bgr, targets, out, g_cap, K, self.cfg.geometry)
                self._imwrite(
                    os.path.join(self.debug_dir, f"frame_{frame_idx:06d}.jpg"), canvas
                )
                if out.fire:
                    meta = {
                        "frame": frame_idx, "t_image": t, "shots": shots_seen,
                        "gimbal_capture": {
                            "yaw": g_cap.yaw, "pitch": g_cap.pitch,
                            "yaw_vel": g_cap.yaw_vel, "pitch_vel": g_cap.pitch_vel,
                            "stamp": g_cap.stamp, "valid": g_cap.valid,
                        },
                        "gimbal_now": {
                            "yaw": g_now.yaw, "pitch": g_now.pitch,
                            "stamp": g_now.stamp, "valid": g_now.valid,
                        },
                        "command": {"mode": out.mode, "yaw": out.yaw, "pitch": out.pitch,
                                    "yaw_vel": out.yaw_vel, "pitch_vel": out.pitch_vel},
                        "processing_ms": round(total_ms, 2),
                        "debug": {k: v for k, v in dbg.items() if k != "detections"},
                    }
                    try:
                        with open(os.path.join(self.debug_dir, f"fire_{shots_seen:03d}.json"),
                                  "w", encoding="utf-8") as f:
                            json.dump(meta, f, ensure_ascii=False, indent=2)
                    except OSError:
                        pass

    @staticmethod
    def _imwrite(path: str, img: np.ndarray) -> None:
        ext = os.path.splitext(path)[1] or ".jpg"
        ok, buf = cv2.imencode(ext, img, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
        if ok:
            try:
                buf.tofile(path)
            except OSError:
                pass

    def pre_shutdown(self) -> None:
        """在关闭执行器前刷新 trace 并向云台下发 mode=0。"""
        if getattr(self, "_trace_fp", None) is not None:
            try:
                self._trace_fp.flush()
                self._trace_fp.close()
            except OSError:
                pass
            self._trace_fp = None
        try:
            stop = VisionToGimbal()
            stop.mode = 0
            self.pub.publish(stop)
        except Exception:  # noqa: BLE001
            pass

    def destroy_node(self) -> None:
        self.pre_shutdown()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobominiAimNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
        except (ValueError, OSError):
            pass
        # 先关闭 trace 文件并下发 mode=0，再关闭执行器；退出期间重复信号不打断清理。
        try:
            node.pre_shutdown()
        except BaseException:  # noqa: BLE001
            pass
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

