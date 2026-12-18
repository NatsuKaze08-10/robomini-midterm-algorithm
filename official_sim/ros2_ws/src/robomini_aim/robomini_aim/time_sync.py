"""云台反馈与相机图像的时间对齐工具。

官方接口 ``/gimbal_to_vision`` 没有携带时间戳，而 ``/camera/image_raw`` 的
``header.stamp`` 是图像曝光时刻的仿真时间。节点用接收时刻给云台样本打上
仿真时间标签，再按图像时间戳取最近的云台样本，并用反馈角速度做短时外推，
让 PnP 的世界系换算使用“图像曝光那一刻”的云台角，而不是几十毫秒后的角。

``VisionTimeSync`` 统一维护图像/云台使用的时间域：

* ROS 时钟是仿真时钟（``use_sim_time:=true``）时，云台样本直接以 ``/clock``
  的当前时刻打标签，图像时延也由仿真时钟直接测得；
* 未启用仿真时钟但图像仍带仿真时间戳时，用图像到达时刻估计 ``stamp - monotonic``
  的偏移，把云台到达时刻映射到同一仿真时间域；
* 首帧时间戳为 0 时退回节点内部连续时钟，不与墙钟混用。
"""
from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import replace
from typing import Deque, Optional


class GimbalBuffer:
    """保存短期云台反馈并在任意时刻做速度外推。"""

    def __init__(self, max_age_s: float = 0.5) -> None:
        self.max_age_s = float(max_age_s)
        self._samples: Deque = deque(maxlen=160)  # (t, GimbalState)

    def clear(self) -> None:
        self._samples.clear()

    def add(self, t: float, state) -> None:
        t = float(t)
        if not math.isfinite(t):
            return
        if self._samples and t < self._samples[-1][0] - 1e-6:
            # 仿真重置，时间回退
            self._samples.clear()
        self._samples.append((t, state))
        while self._samples and t - self._samples[0][0] > self.max_age_s:
            self._samples.popleft()

    def latest(self):
        if not self._samples:
            return None
        return self._samples[-1][1]

    def at(self, t: float, max_extrap_s: float = 0.08):
        """返回 ``t`` 时刻的云台状态估计；无样本时返回 None。

        优先选时间最接近的样本，然后用它的角速度外推 ``t - t_sample``；
        外推量限制在 ±max_extrap_s，防止云台丢帧时发散。
        """
        if not self._samples:
            return None
        t = float(t)
        t_s, st = min(self._samples, key=lambda item: abs(item[0] - t))
        dt = float(t - t_s)
        if not math.isfinite(dt):
            return st
        if abs(dt) > 0.25:
            # 时间域不匹配（例如节点没有启用 use_sim_time）：退回最新样本，
            # 不把明显错误的时间差乘进角速度。
            return self._samples[-1][1]
        dt = max(-float(max_extrap_s), min(float(max_extrap_s), dt))
        yaw = float(st.yaw) + float(st.yaw_vel) * dt
        pitch = float(st.pitch) + float(st.pitch_vel) * dt
        # 接口限位：yaw ±pi/2，pitch -10°..45°（与外参一致的物理限位）
        yaw = max(-math.pi / 2.0, min(math.pi / 2.0, yaw))
        pitch = max(math.radians(-10.0), min(math.radians(45.0), pitch))
        if abs(dt) < 1e-5:
            return st
        return replace(st, yaw=yaw, pitch=pitch, stamp=float(t_s + dt))


class VisionTimeSync:
    """把图像 header 时间、云台到达时刻与当前处理时刻统一到同一时间域。"""

    SIM_CLOCK_TOLERANCE_S = 5.0

    def __init__(self, clock_fn=None) -> None:
        # clock_fn: 返回 ROS 当前时间（秒）；默认回退到 time.time()
        self._clock_fn = clock_fn or time.time
        self._clock_checked = False
        self._clock_is_sim = False
        self._source = "unknown"        # unknown / stamp / fallback
        self._image_epoch_offset = 0.0  # image_clock - monotonic
        self._fallback_t0 = 0.0
        self._last_mono = 0.0
        self._last_t = 0.0
        self._warned_fallback = False
        self._warned_wall = False

    # ------------------------------------------------------------ 时钟状态
    def _clock_now(self) -> float:
        try:
            return float(self._clock_fn())
        except Exception:  # noqa: BLE001
            return time.time()

    def clock_is_sim(self) -> bool:
        """ROS 当前时间与墙钟差异大于 5 s 时视为仿真时钟。"""
        if not self._clock_checked:
            now = self._clock_now()
            self._clock_is_sim = abs(now - time.time()) > self.SIM_CLOCK_TOLERANCE_S
            self._clock_checked = True
        return self._clock_is_sim

    @property
    def source(self) -> str:
        return self._source

    @property
    def needs_fallback_warning(self) -> bool:
        if self._source == "fallback" and not self._warned_fallback:
            self._warned_fallback = True
            return True
        return False

    @property
    def needs_wall_clock_warning(self) -> bool:
        if self._source == "stamp" and not self._clock_is_sim and not self._warned_wall:
            self._warned_wall = True
            return True
        return False

    # ------------------------------------------------------------ 更新
    def on_image(self, stamp_sec: float, mono_now: Optional[float] = None) -> float:
        """登记一帧图像，返回该帧在统一时间域里的时间（秒）。"""
        mono_now = time.monotonic() if mono_now is None else float(mono_now)
        stamp_sec = float(stamp_sec) if stamp_sec is not None else 0.0
        if math.isfinite(stamp_sec) and stamp_sec > 0.0:
            if self._source != "stamp":
                self._source = "stamp"
                # 图像时间域变化：云台缓冲由调用方清空
                self._image_epoch_offset = stamp_sec - mono_now
            elif self.clock_is_sim():
                # 同步仿真时钟下，用 header 时间作为基准；两者一致
                self._image_epoch_offset = stamp_sec - mono_now
            else:
                # 慢速平滑，避免单帧抖动影响云台映射
                measured = stamp_sec - mono_now
                if abs(measured - self._image_epoch_offset) > 1.0:
                    self._image_epoch_offset = measured
                else:
                    self._image_epoch_offset = 0.8 * self._image_epoch_offset + 0.2 * measured
            self._last_t = stamp_sec
        else:
            if self._source != "fallback":
                self._source = "fallback"
                self._fallback_t0 = mono_now
                self._last_t = 0.0
            self._last_t = max(0.0, mono_now - self._fallback_t0)
        self._last_mono = mono_now
        return float(self._last_t)

    def gimbal_stamp(self, mono_now: Optional[float] = None) -> Optional[float]:
        """给出云台样本应使用的时间标签；无法与图像时间域对齐时返回 None。"""
        mono_now = time.monotonic() if mono_now is None else float(mono_now)
        if self._source == "stamp":
            if self.clock_is_sim():
                return self._clock_now()
            return mono_now + self._image_epoch_offset
        if self._source == "fallback":
            return max(0.0, mono_now - self._fallback_t0)
        # 还没收到图像：若 ROS 时钟是仿真时钟可先按仿真时钟记录
        if self.clock_is_sim():
            return self._clock_now()
        return None

    def now_t(self, t_image: float, mono_image: float,
              mono_now: Optional[float] = None) -> float:
        """当前处理时刻，映射到与 ``t_image`` 相同的时间域。"""
        mono_now = time.monotonic() if mono_now is None else float(mono_now)
        if self._source == "stamp" and self.clock_is_sim():
            return self._clock_now()
        age = max(0.0, mono_now - float(mono_image))
        return float(t_image) + age

    def reset(self) -> None:
        self._source = "unknown"
        self._last_mono = 0.0
        self._last_t = 0.0


__all__ = ["GimbalBuffer", "VisionTimeSync"]
