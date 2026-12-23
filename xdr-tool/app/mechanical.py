"""Passive rotor-side mechanical fit from timed velocity, measured Iq and Id."""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from protocol import Didx

CHANNELS = (Didx.DATA_VELOCITY, Didx.DATA_CURRENT_Q, Didx.DATA_CURRENT_D)
LOW_SPEED_CHANNELS = (Didx.DATA_VELOCITY, Didx.DATA_CURRENT_Q, Didx.DATA_THETA_MECH)


@dataclass(frozen=True)
class Fit:
    j: float
    b: float
    residual: float
    directions: int


def _observations(v, iq, dt, kt, width, sign):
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
    return accel[valid], avg[valid], y[valid]


def _window(v, iq, dt, kt, width, sign):
    observations = _observations(v, iq, dt, kt, width, sign)
    if observations is None:
        return None
    return _regress(*observations, dt)


def _regress(a, w, y, dt):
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


@dataclass(frozen=True)
class SweepFit:
    j: float
    b: float
    residual: float
    prediction_error: float
    id_rms: float
    id_peak: float
    id_filtered_peak: float


def _record(frames, dt):
    data = np.asarray(frames, dtype=float)
    if (dt not in (.0005, .001) or data.ndim != 2 or data.shape[1] != 3 or
            not 4.1 <= len(data)*dt <= 4.5 or not np.isfinite(data).all()):
        raise ValueError("需要完整的 4.25 秒定时采样。")
    return data.T


def estimate_sweep(frames, dt, kt):
    """Use only the three one-second ramps. Hold out each cycle in turn."""
    v, iq, id_ = _record(frames, dt)
    if not math.isfinite(kt) or kt <= 0:
        raise ValueError("需要有效 Kt。")
    n = round(1/dt)
    # Id is a diagnostic, not an input to the torque model. Check for sustained
    # bias separately from AC ripple; reject spikes and dominant transverse current.
    size = round(.01/dt)
    filtered = np.convolve(id_, np.ones(size)/size, "valid")
    rms = float(np.sqrt(np.mean(id_**2)))
    peak = float(np.max(np.abs(id_)))
    bias = float(np.max(np.abs(filtered)))
    if (bias > .1 or rms > max(.1, np.sqrt(np.mean(iq**2))) or
            peak > max(.5, np.max(np.abs(iq)))):
        raise ValueError("Id 偏流或纹波过大，请检查电流反馈和换相。")
    fits, errors = [], []
    for width in (.06, .10):
        rows = []
        for cycle in range(3):
            start = round(.5/dt) + cycle*n
            s = slice(start, start+n)
            obs = _observations(v[s], iq[s], dt, kt, width, 1)
            if obs is None:
                raise ValueError("中速辨识未完成三轮连续正转。")
            _regress(*obs, dt)  # Each cycle must be independently identifiable.
            rows.append(np.column_stack(obs))
        fits.append(_regress(*np.vstack(rows).T, dt))
        for k, test in enumerate(rows):
            train = np.vstack(rows[:k]+rows[k+1:])
            fit = _regress(*train.T, dt)
            coeff = np.array([fit.j, fit.b])
            offset = np.mean(train[:, 2] - train[:, :2] @ coeff)
            err = test[:, 2] - test[:, :2] @ coeff - offset
            errors.append(float(np.sqrt(np.mean(err**2))/test[:, 2].std()))
    j, b = np.mean([(f.j, f.b) for f in fits], axis=0)
    if (abs(fits[0].j-fits[1].j) > .15*j or abs(fits[0].b-fits[1].b) > .3*b
            or max(errors) > .25):
        raise ValueError("双窗口或跨轮预测不一致，未应用参数。")
    return SweepFit(float(j), float(b), max(f.residual for f in fits),
                    max(errors), rms, peak, bias)


@dataclass(frozen=True)
class OrderFit:
    target: int
    order: int
    cosine: float
    sine: float
    spread: float


def _basis(theta, average, orders):
    harmonics = [average(f(k*theta)) for k in orders for f in (np.cos, np.sin)]
    return np.column_stack([np.ones_like(harmonics[0]), *harmonics])


def _discover_orders(records, average, direction):
    """Select on first halves only. The other halves check phase and amplitude."""
    training = []
    for _, theta, y in records:
        n = len(y)//2
        # Leave one integration window between training and validation.
        size = n - (len(theta)-len(y))
        span = direction*(theta[size-1]-theta[0])
        training.append((theta[:n], y[:size], span))
    selected = []
    for _ in range(2):
        best, gain = None, 0.
        for k in range(1, 65):
            if k in selected or any(k*span < 6*np.pi for _, _, span in training):
                continue
            score = 0.
            for theta, y, _ in training:
                x = _basis(theta, average, [*selected, k])
                if np.linalg.cond(x) > 10:
                    break
                def loss(matrix):
                    r = y - matrix @ np.linalg.lstsq(matrix, y, rcond=None)[0]
                    return r @ r
                score += (loss(x[:, :-2])-loss(x))/max(1e-12, len(y)*y.var())
            else:
                if score > gain:
                    best, gain = k, score
        # Require each new harmonic to explain at least 1% of original
        # variance on average. A single strong order needs no filler term.
        if best is None or gain < .01*len(training):
            if selected:
                break
            raise ValueError("未找到可验证的扰动阶次。")
        selected.append(best)
    return selected


def _speed_windows(hold):
    if hold is None:
        return [(.6, 5, 1.), (2.35, 10, 1.)]
    if type(hold) is not int or hold not in (1, 2, 3, 4, 5, 10):
        raise ValueError("恒速档仅支持 1～5 或 10 rad/s。")
    return [(.6, hold, 2.7)]


def order_fit(frames, dt, pole_pairs, kt, inertia, friction, *, direction=1, orders=None, hold=None):
    """Estimate equivalent load current in rotor coordinates, not time FFT bins."""
    v, iq, angle = _record(frames, dt)
    if (direction not in (-1, 1) or not all(map(math.isfinite, (kt, inertia, friction, pole_pairs))) or
            kt <= 0 or inertia <= 0 or friction < 0 or
            not 1 <= pole_pairs <= 16 or int(pole_pairs) != pole_pairs):
        raise ValueError("需要有效的极对数、Kt、J 和 B。")
    automatic = isinstance(orders, str) and orders == "auto"
    if orders is None:
        orders = (2*int(pole_pairs), 4*int(pole_pairs))
    elif not automatic and (not isinstance(orders, (tuple, list)) or len(orders) != 2 or
          any(type(k) is not int or not 1 <= k <= 64 for k in orders) or
          orders[0] == orders[1]):
        raise ValueError("Expected two distinct mechanical orders in 1..64")
    n = round(.005/dt)
    weights = np.ones(n+1)/n
    weights[[0, -1]] *= .5

    def average(x):
        return np.convolve(x, weights, 'valid')

    windows = _speed_windows(hold)
    records = []
    for start, target, duration in windows:
        sl = slice(round(start/dt), round((start+duration)/dt))
        theta = np.unwrap(angle[sl])
        velocity = v[sl]
        if (np.max(np.abs(np.diff(theta))) > .1 or
                abs(velocity.mean()-direction*target) > .1*target or
                abs(theta[-1]-theta[0]-velocity.mean()*duration) > .15*target*duration):
            raise ValueError("机械角度与速度不一致。")
        # Integrate both the disturbance model and the angular basis over
        # the same 5 ms. This avoids point differentiation and phase shifts.
        y = average(iq[sl] - friction/kt*velocity)
        y -= inertia/kt*(velocity[n:]-velocity[:-n])/(n*dt)
        records.append((target, theta, y))
    if automatic:
        orders = _discover_orders(records, average, direction)
    result = []
    for target, theta, y in records:
        x = _basis(theta, average, orders)
        coeff = []
        for part in np.array_split(np.arange(len(y)), 2):
            if (direction*(theta[part[-1]]-theta[part[0]])*min(orders) < 6*np.pi or
                    np.linalg.cond(x[part]) > 10):
                raise ValueError("角度覆盖不足，无法验证阶次。")
            coeff.append(np.linalg.lstsq(x[part], y[part], rcond=None)[0][1:].reshape(len(orders), 2))
        for order, a, b in zip(orders, *coeff):
            c, s = (a+b)/2
            result.append(OrderFit(target, order, float(c), float(s), float(np.linalg.norm(a-b))))
    if automatic:
        # Only report harmonics replicated on the unseen halves of all runs.
        valid = {k for k in orders if all(
            math.hypot(t.cosine, t.sine) >= .005 and
            t.spread <= .3*math.hypot(t.cosine, t.sine)
            for t in result if t.order == k)}
        result = [t for t in result if t.order in valid]
        if not result:
            raise ValueError("前后半段未发现可重复的扰动阶次。")
    return result


def compensation_candidate(terms):
    """Screen two plateaus and return a bounded, disabled RAM-map candidate."""
    if len(terms) not in (2, 4):
        raise ValueError("需要两档完整的阶次数据。")
    candidates = []
    half = len(terms)//2
    for left, right in zip(terms[:half], terms[half:]):
        if (left.order != right.order or (left.target, right.target) != (5, 10)
                or not 1 <= left.order <= 64):
            raise ValueError("阶次或验证速度不匹配。")
        a = np.array([left.cosine, left.sine])
        b = np.array([right.cosine, right.sine])
        low, high = sorted((np.linalg.norm(a), np.linalg.norm(b)))
        if (not np.isfinite([*a, *b, left.spread, right.spread]).all() or
                low < .005 or high > 1.5*low or max(left.spread, right.spread) > .3*low
                or a @ b < math.cos(math.radians(20))*low*high):
            continue
        candidates.append((left.order, (a+b)/2))
    if not candidates:
        raise ValueError("两档速度未发现相位和幅值可重复的分量。")
    return _quantize(candidates)


def band_candidate(terms):
    """Two paired orders at 5 and 10 rad/s with independent current budgets."""
    common = compensation_candidate(terms)
    if len(common) != 2 or common[0][0] == common[1][0]:
        raise ValueError("分档补偿需要两个可重复的不同阶次。")
    return [slot for band in (terms[:2], terms[2:])
            for slot in _quantize([(t.order, np.array([t.cosine, t.sine])) for t in band])]


def _quantize(candidates):
    # Start at half amplitude at most. Bound the sum of amplitudes before
    # quantization to avoid flat-topping the firmware's ±200 mA lookup table.
    gain = min(.5, .198/sum(np.linalg.norm(pair) for _, pair in candidates))
    result = []
    for order, pair in candidates:
        cosine, sine = np.rint(pair*gain*1000).astype(int)
        if cosine or sine:
            result.append((order, int(cosine), int(sine)))
    if not result:
        raise ValueError("系数小于补偿表分辨率。")
    return result


def low_speed_report(frames, dt, *, direction=1, hold=None):
    """Report speed along the commanded direction."""
    if direction not in (-1, 1):
        raise ValueError("无效方向。")
    v, _, _ = _record(frames, dt)
    v = direction * v
    result = []
    for start, target, duration in _speed_windows(hold):
        segment = v[round(start/dt):round((start+duration)/dt)]
        # Slide over every 100 ms interval so stalls cannot straddle two bins.
        n = round(.1/dt)
        blocks = np.convolve(segment, np.ones(n)/n, "valid")
        mean = float(segment.mean())
        ripple = float(segment.std())
        minimum = float(blocks.min())
        ok = abs(mean-target) <= .1*target and ripple <= .2*target and minimum > .5*target
        # Report the strongest non-DC component
        # as an approximate order, not a diagnosis of its physical source.
        spectrum = np.abs(np.fft.rfft((segment - mean)*np.hanning(len(segment))))
        freq = int(1 + np.argmax(spectrum[1:])) if ripple > 1e-6 else 0
        if hold is not None:
            freq /= len(segment)*dt
        order = 2*math.pi*freq/mean if mean > .5 else 0.
        result.append((target, mean, ripple, minimum, freq, order, ok))
    return result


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
        self.channels = CHANNELS
        self.frames = deque(maxlen=30000)
        self.dt = self.kt = None
        self.error = ""
        self.ready = False

    def start(self, kt, *, low_speed=False):
        if not math.isfinite(kt) or kt <= 0:
            raise ValueError("请先核对配置页的转矩常数 Kt。")
        self.__init__()
        self.kt = kt
        self.channels = LOW_SPEED_CHANNELS if low_speed else CHANNELS

    def invalidate(self, reason):
        self.__init__()
        self.error = reason

    def subscription(self, channels, timed, paired):
        if self.kt is None:
            return
        if not channels and self.dt:
            self.ready = True
        elif tuple(channels) != self.channels or not timed or self.dt:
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
        if self.channels != CHANNELS:
            raise ValueError("低速验证记录不能用于整定")
        return estimate_sweep(self.frames, self.dt, kt)
