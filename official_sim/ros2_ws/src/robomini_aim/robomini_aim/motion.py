"""能量机关角运动在线估计与预测。

五个靶位在机关圆周上严格等间隔 72°（2*pi/5），因此任意待激活靶的极角
``theta(t) = theta0_i - mechanism_phase(t)`` 对 72° 取模后都等于同一个机关相位
``-mechanism_phase(t)``（相差常数）。利用这一点，可以在换靶、命中回执等待期间
持续累积同一套运动观测，不必因为靶编号切换而清空历史。

预测器同时维护三个候选模型并用尾部留出验证选择：

* ``linear``  : 匀速模型（固定靶/小机关/短窗默认）
* ``quadratic``: 局部匀加速模型（捕捉瞬时角加速度）
* ``sine``    : 规则给定的大机关速度模型
  ``speed(t) = a*sin(omega*(t-t0)) + (2.090-a)``
  （a in [0.780, 1.045], omega in [1.884, 2.000] rad/s）

所有拟合只使用视觉解算出的靶心极角，不访问裁判内部状态。
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, List, Optional, Sequence, Tuple

import numpy as np

# 五个靶位等角分布：theta_i = theta0_0 + i * TARGET_PERIOD_RAD - mechanism_phase
TARGET_PERIOD_RAD = 2.0 * math.pi / 5.0

# 规则给定的大能量机关速度模型范围
BIG_SPEED_CENTER = 2.090
BIG_A_MIN = 0.780
BIG_A_MAX = 1.045
BIG_OMEGA_MIN = 1.884
BIG_OMEGA_MAX = 2.000


def wrap_period(angle: float, period: float = TARGET_PERIOD_RAD) -> float:
    """把角度映射到 [-period/2, period/2)。"""
    half = 0.5 * period
    return (float(angle) + half) % period - half


@dataclass
class MotionFit:
    kind: str = "none"
    t_ref: float = 0.0
    param_a: float = 0.0
    param_b: float = 0.0
    param_c: float = 0.0
    param_d: float = 0.0
    rmse_rad: float = float("inf")
    holdout_rad: float = float("inf")
    inlier_frac: float = 1.0

    def phase_at(self, t: float) -> float:
        tau = float(t) - self.t_ref
        if self.kind == "linear":
            # phase = a + b*tau
            return self.param_a + self.param_b * tau
        if self.kind == "quadratic":
            # phase = a + b*tau + 0.5*c*tau^2
            return self.param_a + self.param_b * tau + 0.5 * self.param_c * tau * tau
        if self.kind == "sine":
            # phase(tau) = d + (a/w)*cos(w*tau + psi) - (2.090-a)*tau
            # a=param_a, w=param_b, psi=param_c, d=param_d
            a = self.param_a
            w = max(self.param_b, 1e-6)
            psi = self.param_c
            d = self.param_d
            return d + (a / w) * math.cos(w * tau + psi) - (BIG_SPEED_CENTER - a) * tau
        raise ValueError(f"unknown model {self.kind!r}")

    def velocity_at(self, t: float) -> float:
        tau = float(t) - self.t_ref
        if self.kind == "linear":
            return self.param_b
        if self.kind == "quadratic":
            return self.param_b + self.param_c * tau
        if self.kind == "sine":
            a = self.param_a
            w = self.param_b
            psi = self.param_c
            return -(a * math.sin(w * tau + psi) + (BIG_SPEED_CENTER - a))
        return 0.0

    def accel_at(self, t: float) -> float:
        tau = float(t) - self.t_ref
        if self.kind == "quadratic":
            return self.param_c
        if self.kind == "sine":
            a = self.param_a
            w = self.param_b
            psi = self.param_c
            return -a * w * math.cos(w * tau + psi)
        return 0.0


def _robust_lstsq(A: np.ndarray, y: np.ndarray) -> Tuple[np.ndarray, float, float]:
    """带离群点剔除的最小二乘，返回 (系数, 内点 RMSE, 内点占比)。

    真实 Gazebo 中云台运动或 PnP 偶发跳变会产生少量坏点，普通最小二乘的
    RMSE 会被少数离群点抬高到门限以上，导致运动模型长时间处于未就绪。
    这里用中位绝对偏差 (MAD) 剔除离群点后再拟合，并返回内点占比供就绪判定。
    """
    n = len(y)
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    if n < 6:
        res = A @ coef - y
        return coef, float(np.sqrt(np.mean(res * res))), 1.0
    mask = np.ones(n, dtype=bool)
    for _ in range(3):
        res_all = A @ coef - y
        res = res_all[mask]
        med = float(np.median(res))
        mad = float(np.median(np.abs(res - med)))
        thresh = max(0.012, 4.5 * 1.4826 * mad)
        new_mask = np.abs(res_all - med) <= thresh
        if int(new_mask.sum()) < max(3, A.shape[1] + 1):
            break
        if bool(np.array_equal(new_mask, mask)):
            break
        mask = new_mask
        coef, *_ = np.linalg.lstsq(A[mask], y[mask], rcond=None)
    res = A[mask] @ coef - y[mask]
    rmse = float(np.sqrt(np.mean(res * res))) if len(res) else float("inf")
    return coef, rmse, float(mask.mean())


def _fit_linear(samples: Sequence[Tuple[float, float]]) -> Optional[MotionFit]:
    if len(samples) < 2:
        return None
    ts = np.array([s[0] for s in samples], dtype=np.float64)
    ph = np.array([s[1] for s in samples], dtype=np.float64)
    t_ref = float(ts[-1])
    tau = ts - t_ref
    A = np.column_stack([np.ones_like(tau), tau])
    try:
        coef, rmse, inlier_frac = _robust_lstsq(A, ph)
    except np.linalg.LinAlgError:
        return None
    return MotionFit(kind="linear", t_ref=t_ref, param_a=float(coef[0]),
                     param_b=float(coef[1]), rmse_rad=rmse, inlier_frac=inlier_frac)


def _fit_quadratic(samples: Sequence[Tuple[float, float]]) -> Optional[MotionFit]:
    if len(samples) < 4:
        return None
    ts = np.array([s[0] for s in samples], dtype=np.float64)
    ph = np.array([s[1] for s in samples], dtype=np.float64)
    t_ref = float(ts[-1])
    tau = ts - t_ref
    A = np.column_stack([np.ones_like(tau), tau, 0.5 * tau * tau])
    try:
        coef, rmse, inlier_frac = _robust_lstsq(A, ph)
    except np.linalg.LinAlgError:
        return None
    return MotionFit(kind="quadratic", t_ref=t_ref, param_a=float(coef[0]),
                     param_b=float(coef[1]), param_c=float(coef[2]),
                     rmse_rad=rmse, inlier_frac=inlier_frac)


def _sine_design(tau: np.ndarray, a: float, w: float, psi: float) -> np.ndarray:
    return (a / w) * np.cos(w * tau + psi) - (BIG_SPEED_CENTER - a) * tau


def _fit_sine(samples: Sequence[Tuple[float, float]],
              init_quad: Optional[MotionFit] = None,
              w_hint: Optional[float] = None) -> Optional[MotionFit]:
    """在规则参数范围内搜索大能量机关速度模型（网格 omega + 闭式/不动点 a）。

    规则模型（对相位积分）为
      ``phi(tau) = B + (a/omega)*cos(omega*tau + psi) - (2.090-a)*tau``
    固定 omega 后，先做 4 参数线性最小二乘 ``[B, c1, c2, a]`` 得到 a 的初值，
    再迭代满足规则约束 ``a = omega*hypot(c1, c2)``，因此既精确又只需几十次
    3x3 最小二乘；粗网格 25 个 omega + 局部 9 个 omega，单次拟合约几 ms。
    """
    if len(samples) < 8:
        return None
    ts = np.array([s[0] for s in samples], dtype=np.float64)
    ph = np.array([s[1] for s in samples], dtype=np.float64)
    t_ref = float(ts[-1])
    tau = ts - t_ref
    if float(tau[-1] - tau[0]) < 0.35:
        return None

    ones = np.ones_like(tau)
    u = ph + BIG_SPEED_CENTER * tau

    def solve_for_w(w: float):
        wt = float(w) * tau
        cw = np.cos(wt)
        sw = np.sin(wt)
        X3 = np.column_stack([ones, cw, sw])
        X4 = np.column_stack([X3, tau])
        try:
            coef4, *_ = np.linalg.lstsq(X4, u, rcond=None)
            pinv3 = np.linalg.pinv(X3)
        except np.linalg.LinAlgError:
            return None
        a = float(np.clip(coef4[3], BIG_A_MIN, BIG_A_MAX))
        psi = 0.0
        coef3 = pinv3 @ (ph + (BIG_SPEED_CENTER - a) * tau)
        for _ in range(4):
            c1, c2 = float(coef3[1]), float(coef3[2])
            amp = math.hypot(c1, c2)
            if amp < 1e-7:
                return None
            psi = math.atan2(-c2, c1)
            a_new = float(np.clip(float(w) * amp, BIG_A_MIN, BIG_A_MAX))
            if abs(a_new - a) < 2e-5:
                a = a_new
                break
            a = a_new
            coef3 = pinv3 @ (ph + (BIG_SPEED_CENTER - a) * tau)
        # 用最终 a 重算 B，并按规则约束模型计算真实残差
        design = _sine_design(tau, a, float(w), psi)
        B = float(np.mean(ph - design))
        resid = (B + (a / float(w)) * np.cos(wt + psi)
                 - (BIG_SPEED_CENTER - a) * tau - ph)
        rmse = float(np.sqrt(np.mean(resid * resid)))
        return rmse, a, float(w), psi, B

    best = None
    if w_hint is not None and math.isfinite(float(w_hint)):
        # 全部样本复核：只在训练集最优 omega 附近局部细化，避免重复全网格
        w0 = float(w_hint)
        for w in np.linspace(max(BIG_OMEGA_MIN, w0 - 0.010),
                             min(BIG_OMEGA_MAX, w0 + 0.010), 9):
            r = solve_for_w(float(w))
            if r is not None and (best is None or r[0] < best[0]):
                best = r
    else:
        for w in np.linspace(BIG_OMEGA_MIN, BIG_OMEGA_MAX, 25):
            r = solve_for_w(float(w))
            if r is not None and (best is None or r[0] < best[0]):
                best = r
        if best is None:
            return None
        w0 = best[2]
        for w in np.linspace(max(BIG_OMEGA_MIN, w0 - 0.012),
                             min(BIG_OMEGA_MAX, w0 + 0.012), 9):
            r = solve_for_w(float(w))
            if r is not None and r[0] < best[0]:
                best = r
    if best is None:
        return None
    rmse, a, w, psi, B = best
    fit = MotionFit(kind="sine", t_ref=t_ref, param_a=float(a), param_b=float(w),
                    param_c=float(psi), param_d=float(B), rmse_rad=float(rmse))
    return fit


class MechanismMotionTracker:
    """持续跟踪机关相位并预测未来角增量。"""

    def __init__(self, max_window_s: float = 1.35, holdout_s: float = 0.095,
                 min_span_s: float = 0.12, min_samples: int = 4,
                 max_gap_s: float = 0.35, max_rmse_rad: float = 0.045) -> None:
        self.max_window_s = float(max_window_s)
        self.holdout_s = float(holdout_s)
        self.min_span_s = float(min_span_s)
        self.min_samples = int(min_samples)
        self.max_gap_s = float(max_gap_s)
        self.max_rmse_rad = float(max_rmse_rad)
        self._samples: Deque[Tuple[float, float]] = deque(maxlen=220)
        self._fit: MotionFit = MotionFit()
        self._dirty = True
        self._last_fit_t = -1e9
        self._last_attempt_t = -1e9
        self.ready = False
        self.moving = False
        self.last_theta: Optional[float] = None
        self._innovation_count = 0

    # ------------------------------------------------------------------ 采样
    def reset(self) -> None:
        self._samples.clear()
        self._fit = MotionFit()
        self._dirty = True
        self._last_fit_t = -1e9
        self._last_attempt_t = -1e9
        self.ready = False
        self.moving = False
        self._innovation_count = 0

    def add(self, t: float, theta: float) -> None:
        """加入一帧视觉极角（theta 为靶极角，允许来自不同靶位）。"""
        t = float(t)
        theta = float(theta)
        if not (math.isfinite(t) and math.isfinite(theta)):
            return
        raw = theta % TARGET_PERIOD_RAD
        if self._samples:
            t_last, ph_last = self._samples[-1]
            dt = t - t_last
            if dt <= 1e-7:
                return
            if dt > self.max_gap_s or t < t_last:
                self._samples.clear()
                self._fit = MotionFit()
                self._last_attempt_t = -1e9
                self.ready = False
                self.moving = False
                ph = raw
            else:
                # 换靶时 theta 相差整数倍 72°，对 72° 取模后是连续的
                delta = wrap_period(raw - (ph_last % TARGET_PERIOD_RAD))
                max_step = 3.2 * dt + 0.12
                if abs(delta) > max_step:
                    self._samples.clear()
                    self._fit = MotionFit()
                    self._last_attempt_t = -1e9
                    self.ready = False
                    self.moving = False
                    ph = raw
                else:
                    ph = ph_last + delta
        else:
            ph = raw
        # 时间轴回退或突变时上面已经清空
        if self._samples and t <= self._samples[-1][0]:
            return
        # 运行模式切换（如 0 rad/s -> pi/3 rad/s）会让旧模型持续偏离；
        # 连续两帧创新超过约 4.5° 时丢弃旧历史，快速跟上新阶段。
        if self.ready and self._samples:
            pred = self._fit.phase_at(t)
            if math.isfinite(pred) and abs(ph - pred) > 0.08:
                self._innovation_count += 1
            else:
                self._innovation_count = 0
            if self._innovation_count >= 2:
                self._samples.clear()
                self._fit = MotionFit()
                self._last_attempt_t = -1e9
                self.ready = False
                self.moving = False
                self._innovation_count = 0
                ph = raw
        self._samples.append((t, float(ph)))
        self.last_theta = theta
        while self._samples and t - self._samples[0][0] > self.max_window_s:
            self._samples.popleft()
        self._dirty = True

    # ------------------------------------------------------------------ 拟合
    def _subset(self, samples: Sequence[Tuple[float, float]], window_s: float,
                end_t: Optional[float] = None) -> List[Tuple[float, float]]:
        if not samples:
            return []
        end = float(samples[-1][0] if end_t is None else end_t)
        return [s for s in samples if end - window_s <= s[0] <= end + 1e-9]

    def _choose_and_fit(self) -> None:
        samples = list(self._samples)
        if len(samples) < self.min_samples:
            self._fit = MotionFit()
            self.ready = False
            self.moving = False
            return
        span = samples[-1][0] - samples[0][0]
        if span < self.min_span_s:
            self.ready = False
            return

        t_last = samples[-1][0]
        hold_split = t_last - self.holdout_s
        train = [s for s in samples if s[0] <= hold_split + 1e-9]
        valid = [s for s in samples if s[0] > hold_split + 1e-9]

        def eval_holdout(fit: Optional[MotionFit]) -> float:
            if fit is None or len(valid) < 2:
                return float("inf")
            errs = [fit.phase_at(t) - ph for t, ph in valid]
            return float(np.sqrt(np.mean(np.square(errs))))

        has_holdout = len(train) >= 5 and len(valid) >= 2
        candidates = []
        # 线性：短窗口，快速响应换阶段
        lin_samples = self._subset(train if has_holdout else samples, 0.36)
        lin = _fit_linear(lin_samples)
        if lin is not None:
            lin.holdout_rad = eval_holdout(lin)
            candidates.append(lin)
        # 二次：局部加速度
        quad_samples = self._subset(train if has_holdout else samples, 0.58)
        quad = _fit_quadratic(quad_samples)
        if quad is not None:
            quad.holdout_rad = eval_holdout(quad)
            candidates.append(quad)
        # 正弦：只用足够长且连续的数据
        sine = None
        sine_train = self._subset(train if has_holdout else samples, self.max_window_s)
        if len(sine_train) >= 16 and (sine_train[-1][0] - sine_train[0][0]) >= 0.55:
            sine = _fit_sine(sine_train)
            if sine is not None:
                sine.holdout_rad = eval_holdout(sine)
                candidates.append(sine)

        if not candidates:
            self.ready = False
            return

        # 先按留出误差选，再按模型复杂度做保守回退
        lin_c = next((c for c in candidates if c.kind == "linear"), None)
        quad_c = next((c for c in candidates if c.kind == "quadratic"), None)
        sine_c = next((c for c in candidates if c.kind == "sine"), None)
        base_score = min(lin_c.holdout_rad if lin_c else 1e9,
                         quad_c.holdout_rad if quad_c else 1e9)
        chosen_kind = "linear" if lin_c is not None else candidates[0].kind

        # 大机关：正弦模型在留出窗口不逊于局部模型，且局部二次拟合已显示
        # 明显角加速度（恒定转速的小机关不会触发该门限）时启用。
        accel_evidence = (quad_c is not None and abs(quad_c.param_c) > 0.25)
        # 正弦模型有规则给定的物理形式（大机关速度模型），但参数更多；
        # 留出误差只需与局部模型同一量级即可，避免噪声下在两模型间来回跳。
        sine_tol = max(0.0025, 1.6 * max(base_score, 1e-6))
        if (sine_c is not None and math.isfinite(sine_c.holdout_rad)
                and sine_c.holdout_rad < min(0.012, sine_tol)
                and (sine_c.holdout_rad <= 0.90 * max(base_score, 1e-6) or accel_evidence)):
            chosen_kind = "sine"
        elif (quad_c is not None and math.isfinite(quad_c.holdout_rad)
              and abs(quad_c.param_c) > 0.22
              and quad_c.holdout_rad <= 0.88 * max(lin_c.holdout_rad if lin_c else 1e9, 1e-6)):
            chosen_kind = "quadratic"

        # 用全部样本重新拟合选定模型，避免浪费最新一帧
        if chosen_kind == "sine":
            fit = _fit_sine(self._subset(samples, self.max_window_s),
                            w_hint=(sine_c.param_b if sine_c is not None else None))
            if fit is None:
                fit = quad_c or lin_c
                chosen_kind = fit.kind if fit is not None else "none"
        elif chosen_kind == "quadratic":
            fit = _fit_quadratic(self._subset(samples, 0.58))
        else:
            fit = _fit_linear(self._subset(samples, 0.36))
        if fit is None:
            self.ready = False
            return
        self._fit = fit
        self._last_fit_t = t_last
        v_last = float(fit.velocity_at(t_last))
        stats_ok = bool(math.isfinite(fit.rmse_rad) and fit.rmse_rad <= self.max_rmse_rad
                        and fit.inlier_frac >= 0.60)
        # 规则给出的最高机关角速度约 2.09 rad/s；超过 2.35 rad/s 的拟合结果
        # 只能是视觉/PnP 噪声把斜率带偏，标记为未就绪，避免输出离谱的提前量。
        if stats_ok and abs(v_last) > 2.35:
            stats_ok = False
        self.ready = stats_ok
        self.moving = bool(self.ready and abs(v_last) > 0.055)

    def _ensure_fit(self) -> None:
        if not self._samples:
            self.ready = False
            return
        t_last = self._samples[-1][0]
        # 60 Hz 相机不需要每帧重做网格拟合；30 ms 更新一次足够，且无论
        # 上一轮是否拟合成功都按此节流，避免早期每帧重复尝试。
        if self._dirty and (t_last - self._last_attempt_t) >= 0.03:
            self._dirty = False
            self._last_attempt_t = t_last
            self._choose_and_fit()

    # ------------------------------------------------------------------ 查询
    def velocity_at(self, t: float) -> float:
        self._ensure_fit()
        if not self.ready:
            return 0.0
        return float(self._fit.velocity_at(t))

    def static_hint(self, t: float, window_s: float = 0.26,
                    max_slope: float = 0.30, max_mad_rad: float = 0.055) -> bool:
        """由最近一段视觉极角判断目标是否近似静止。

        固定靶阶段 PnP 偶发 1~3° 的离群点，用首尾差值会频繁误判为运动。
        这里改为对最近窗口内全部样本做 Theil-Sen 中位斜率估计，并检查残差
        中位绝对偏差：固定靶斜率接近 0；小机关恒为 1.047 rad/s，大机关在
        0~2.09 rad/s 之间，均明显高于门限，不会被误判为静止。
        """
        if not self._samples:
            return False
        t_last = self._samples[-1][0]
        if float(t) - t_last > 0.20 or t_last - float(t) > 0.25:
            return False
        recent = [s for s in self._samples if t_last - s[0] <= window_s + 1e-9]
        if len(recent) < 6:
            return False
        span = recent[-1][0] - recent[0][0]
        if span < 0.16:
            return False
        ts = np.array([s[0] for s in recent], dtype=np.float64)
        ph = np.array([s[1] for s in recent], dtype=np.float64)
        i, j = np.triu_indices(len(ts), k=1)
        dt = ts[j] - ts[i]
        ok = dt > 1e-4
        if not np.any(ok):
            return False
        slopes = (ph[j][ok] - ph[i][ok]) / dt[ok]
        slope = float(np.median(slopes))
        if abs(slope) > float(max_slope):
            return False
        t_mid = float(np.median(ts))
        p_mid = float(np.median(ph))
        resid = ph - (p_mid + slope * (ts - t_mid))
        return float(np.median(np.abs(resid))) <= float(max_mad_rad)

    def accel_at(self, t: float) -> float:
        self._ensure_fit()
        if not self.ready:
            return 0.0
        return float(self._fit.accel_at(t))

    def predict_phase(self, t: float) -> float:
        self._ensure_fit()
        if not self._samples or not self.ready:
            return 0.0
        t_last = self._samples[-1][0]
        # 预测窗口外不允许二次/正弦模型无限外推
        dt = max(-0.45, min(0.45, float(t) - t_last))
        return float(self._fit.phase_at(t_last + dt))

    def delta(self, t_from: float, t_to: float) -> float:
        """从时刻 t_from 到 t_to 的预测极角增量（rad）。"""
        self._ensure_fit()
        if not self.ready or not self.moving:
            return 0.0
        t_last = self._samples[-1][0]
        a = t_last + max(-0.45, min(0.45, float(t_from) - t_last))
        b = t_last + max(-0.45, min(0.45, float(t_to) - t_last))
        d = float(self._fit.phase_at(b) - self._fit.phase_at(a))
        # 规则最大转速约 2.09 rad/s，额外留 10% 余量防外推爆炸
        lim = 2.30 * abs(float(t_to) - float(t_from)) + 1e-6
        return float(np.clip(d, -lim, lim))


__all__ = [
    "TARGET_PERIOD_RAD",
    "BIG_SPEED_CENTER",
    "BIG_A_MIN",
    "BIG_A_MAX",
    "BIG_OMEGA_MIN",
    "BIG_OMEGA_MAX",
    "wrap_period",
    "MotionFit",
    "MechanismMotionTracker",
]

