"""Passive rotor-side mechanical fit from timed velocity, measured Iq and Id."""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from protocol import Didx

CHANNELS = (Didx.DATA_VELOCITY, Didx.DATA_CURRENT_Q, Didx.DATA_CURRENT_D)


@dataclass(frozen=True)
class Fit:
    j: float
    b: float
    residual: float
    directions: int


def _window(v, iq, dt, kt, width, sign):
    # Smooth torque and velocity with the same kernel before integration.
    n = round(width / dt)
    kernel = np.hanning(n + 1)
    kernel /= kernel.sum()
    speed = np.convolve(v, kernel, 'valid')
    torque = np.convolve(iq * kt, kernel, 'valid')
    weights = np.ones(n + 1) / n
    weights[[0, -1]] *= .5
    accel = (speed[n:] - speed[:-n]) / (n * dt)
    avg = np.convolve(speed, weights, 'valid')
    y = np.convolve(torque, weights, 'valid')
    # Keep each integration interval entirely in one direction. A separate
    # intercept absorbs constant load torque and directional Coulomb friction.
    valid = np.convolve((sign*v < 2).astype(float), np.ones(2*n+1), 'valid') == 0
    if valid.sum() * dt < .6:
        return None
    a, w, y = accel[valid], avg[valid], y[valid]
    span = np.percentile(w, 95) - np.percentile(w, 5)
    if span < 8 or min(np.sum(a > 20), np.sum(a < -20))*dt < .08:
        raise ValueError("速度变化不足，同向运行段需要同时包含加速和减速。")
    x = np.column_stack((a-a.mean(), w-w.mean()))
    scale = x.std(axis=0)
    y = y-y.mean()
    if np.min(scale) <= 0 or y.std() < 1e-6 or np.linalg.cond(x/scale) > 10:
        raise ValueError("激励不足，无法区分惯量与摩擦。")
    j, b = np.linalg.lstsq(x, y, rcond=None)[0]
    residual = np.linalg.norm(y-x @ (j, b))/np.linalg.norm(y)
    if not (1e-7 <= j <= 100 and b >= 0 and residual <= .25):
        raise ValueError("拟合残差过大或参数无效，请核对负载、速度和电流反馈。")
    return Fit(float(j), float(b), float(residual), 1)


def estimate(frames, dt, kt):
    if dt not in (.0005, .001) or not math.isfinite(kt) or kt <= 0:
        raise ValueError("需要 USB 定时采样和有效的转矩常数 Kt。")
    data = np.asarray(frames, dtype=float)
    if data.ndim != 2 or data.shape[1] != 3 or len(data)*dt < 1 or not np.isfinite(data).all():
        raise ValueError("需要至少 1 秒连续的速度、Iq 和 Id 反馈。")
    v, iq, id_ = data.T
    if np.sqrt(np.mean(id_**2)) > .1 or np.max(np.abs(id_)) > .5:
        raise ValueError("Id 偏大，请检查弱磁和电流反馈。")
    fits = []
    for sign in (1, -1):
        results = [_window(v, iq, dt, kt, width, sign) for width in (.06, .10)]
        if all(results):
            fits.extend(results)
        elif any(results):
            raise ValueError("同向运行段过短，无法完成双窗口验证。")
    if not fits:
        raise ValueError("同向有效数据不足，请避开零速并延长采样。")
    j = np.array([r.j for r in fits])
    b = np.array([r.b for r in fits])
    if np.ptp(j) > .15*j.mean() or np.ptp(b) > .3*b.mean():
        raise ValueError("不同时间窗或方向的 J、B 不一致，请在恒定负载下复测。")
    return Fit(float(j.mean()), float(b.mean()), max(r.residual for r in fits), len(fits)//2)


class Capture:
    """One continuous subscription. Never concatenate across losses or pauses."""
    def __init__(self):
        self.frames = deque(maxlen=30000)
        self.dt = self.kt = None
        self.error = ""
        self.ready = False

    def start(self, kt):
        if not math.isfinite(kt) or kt <= 0:
            raise ValueError("请先核对配置页的转矩常数 Kt。")
        self.__init__()
        self.kt = kt

    def invalidate(self, reason):
        self.__init__()
        self.error = reason

    def subscription(self, channels, timed, paired):
        if self.kt is None:
            return
        if not channels and self.dt:
            self.ready = True
        elif tuple(channels) != CHANNELS or not timed or self.dt:
            self.invalidate("订阅变化或设备不支持定时采样，请重新采集。")
        else:
            self.dt = .0005 if paired else .001

    def append(self, frames, dropped):
        if not self.dt or self.ready:
            return
        if dropped or len(self.frames)+len(frames) > self.frames.maxlen:
            self.invalidate("采样丢点或超过 30000 点，请重新采集。")
        else:
            self.frames.extend(frames)

    def fit(self, kt):
        if self.error:
            raise ValueError(self.error)
        if not self.ready:
            raise ValueError("请先完成采集，再暂停全部波形。")
        if kt != self.kt:
            raise ValueError("Kt 已变化，请重新采集。")
        return estimate(self.frames, self.dt, kt)
