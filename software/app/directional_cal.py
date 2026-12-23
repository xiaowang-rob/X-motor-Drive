"""V16.3 bidirectional 4-order speed ripple auto-calibration (E3 29B + E8 op 11).

Follows the five engineering guardrails:
1. Dual-speed (4 & 5 rad/s) geometric-mean speed-ripple ranking with <=60 deg phase consistency.
2. Regularized damped closed-loop refinement from measured dual-speed local responses.
3. L1 budget projection (<=600 mA or 12% rated current per direction, <=400 mA per axis).
4. Full-band RMS / tracking guard with automatic rollback if unimproved or degraded.
5. Strict forward/reverse independence and XDr-directional-v1 profile export.
"""
import math
import struct
import numpy as np

from app import ripple
from app.mechanical import _record, low_speed_report


def _window_slice(dt):
    return slice(round(0.6 / dt), round(3.3 / dt))


def _check_hold(frames, dt, speed, direction):
    if speed not in (1, 2, 3, 4, 5) or direction not in (-1, 1):
        raise ValueError("恒速档仅支持正反向 1~5 rad/s。")
    v, iq, angle = _record(frames, dt)
    sl = _window_slice(dt)
    if sl.stop > len(v):
        raise ValueError("采样时长不足 3.3 秒。")
    v_w = v[sl]
    th_w = np.unwrap(angle[sl])
    target = direction * speed
    if (np.max(np.abs(np.diff(th_w))) > 0.1 or
            abs(float(np.mean(v_w)) - target) > 0.1 * speed or
            abs(float(th_w[-1] - th_w[0]) - float(np.mean(v_w)) * 2.7) > 0.15 * speed * 2.7):
        raise ValueError("机械角度或平均速度跟踪异常。")
    return v_w, iq[sl], th_w


def evaluate_hold(frames, dt, speed, direction):
    """Return dict of full-band metrics over 0.6..3.3 s."""
    report, = low_speed_report(frames, dt, direction=direction, hold=speed)
    target, mean, std, min_100ms, dom_hz, dom_order, passed = report
    _, iq, _ = _record(frames, dt)
    sl = _window_slice(dt)
    return {
        "speed": speed,
        "direction": direction,
        "target": float(target),
        "mean": float(mean),
        "std": float(std),
        "ripple_pct": float(std / speed * 100.0),
        "min_100ms": float(min_100ms),
        "dominant_hz": float(dom_hz),
        "dominant_order": float(dom_order),
        "peak_iq": float(np.max(np.abs(iq[sl]))),
        "passed": bool(passed),
    }


def fit_phasors(frames, dt, speed, direction, orders):
    """Joint least-squares speed phasors c - j*s for given mechanical orders."""
    v_w, _, th_w = _check_hold(frames, dt, speed, direction)
    cols = [np.ones(len(th_w))]
    for k in orders:
        cols.append(np.cos(k * th_w))
        cols.append(np.sin(k * th_w))
    x = np.column_stack(cols)
    if np.linalg.cond(x) > 20.0:
        raise ValueError("角度覆盖不足，无法分离指定阶次。")
    coef = np.linalg.lstsq(x, v_w, rcond=None)[0][1:]
    # c*cos(k*th) + s*sin(k*th) = Re((c - j*s) * exp(j*k*th))
    return np.array([complex(coef[2 * i], -coef[2 * i + 1]) for i in range(len(orders))])


def project_terms(orders, phasors_ma, budget_ma=595.0, axis_cap_ma=400.0):
    """Project 4 complex current phasors (mA) into E8 op 11 integer bounds."""
    if len(orders) != 4 or len(set(orders)) != 4:
        raise ValueError("每方向需要 4 个独立阶次。")
    cap = min(float(budget_ma), 600.0)
    z = np.asarray(phasors_ma, dtype=complex).copy()
    # Respect per-axis cap first while preserving phase
    for i in range(4):
        m = max(abs(z[i].real), abs(z[i].imag))
        if m > axis_cap_ma:
            z[i] *= axis_cap_ma / m
    # Respect L1 sum of magnitudes <= cap (leave 2 mA rounding margin)
    total = float(np.sum(np.abs(z)))
    limit = max(0.0, cap - 2.0)
    if total > limit and total > 0:
        z *= limit / total
    terms = []
    for k, val in zip(orders, z):
        c = int(round(val.real))
        s = int(round(-val.imag))
        if c == 0 and s == 0:
            # E8 op 11 requires non-zero entry; nudge 1 mA along dominant axis
            if abs(val.real) >= abs(val.imag):
                c = 1 if val.real >= 0 else -1
            else:
                s = 1 if -val.imag >= 0 else -1
        c = max(-int(axis_cap_ma), min(int(axis_cap_ma), c))
        s = max(-int(axis_cap_ma), min(int(axis_cap_ma), s))
        terms.append((int(k), c, s))
    # Final safety shrink if integer rounding pushed L1 sum over 600 mA
    while sum(math.hypot(c, s) for _, c, s in terms) > cap:
        idx = max(range(4), key=lambda i: math.hypot(terms[i][1], terms[i][2]))
        k, c, s = terms[idx]
        if abs(c) >= abs(s) and abs(c) > 1:
            c += -1 if c > 0 else 1
        elif abs(s) > 1:
            s += -1 if s > 0 else 1
        else:
            break
        terms[idx] = (k, c, s)
    # Verify exact firmware format compliance (duplicate to 8 terms for pack(11))
    ripple.pack(11, terms + terms)
    return terms


def _budget_from_cfg(cfg, margin_ma=5.0):
    rated = float(cfg.get("motor_rated_current", 5.0))
    return max(20.0, min(600.0, 120.0 * rated) - margin_ma)


def select_initial_terms(base4, base5, dt, cfg, direction, *,
                         max_hz=75.0, max_phase_diff_deg=45.0,
                         delay_s=0.0007, init_scale=0.8,
                         fixed_orders=None):
    """Select Top-4 orders from 4 & 5 rad/s baselines and compute damped initial mA terms."""
    v4_w, _, th4_w = _check_hold(base4, dt, 4, direction)
    v5_w, _, th5_w = _check_hold(base5, dt, 5, direction)
    j = float(cfg["motor_j"])
    b = float(cfg["motor_b"])
    kt = float(cfg["motor_ke"])
    kp = float(cfg["vlkp"])
    ki = float(cfg["vlki"])
    if not all(math.isfinite(x) for x in (j, b, kt, kp, ki)) or kt <= 0 or j <= 0:
        raise ValueError("缺少有效的 J/B/Kt/速度环 PI 参数。")

    def single_phasor(v_w, th_w, k):
        x = np.column_stack((np.ones(len(th_w)), np.cos(k * th_w), np.sin(k * th_w)))
        c = np.linalg.lstsq(x, v_w, rcond=None)[0]
        return complex(c[1], -c[2])

    def impedance(speed, k):
        w = direction * k * float(speed)
        return ((kp + b / kt) + 1j * (j * w / kt - ki / w)) * np.exp(1j * w * delay_s)

    if fixed_orders is not None:
        orders = [int(k) for k in fixed_orders]
        if len(orders) != 4 or len(set(orders)) != 4 or any(not 1 <= k <= 192 for k in orders):
            raise ValueError("固定阶次必须是 4 个位于 1..192 的独立整数。")
        v4_vec = fit_phasors(base4, dt, 4, direction, orders)
        v5_vec = fit_phasors(base5, dt, 5, direction, orders)
        est = [0.5 * (-v4_vec[i] * impedance(4, k) - v5_vec[i] * impedance(5, k)) * 1000.0 * init_scale
               for i, k in enumerate(orders)]
        return project_terms(orders, est, budget_ma=_budget_from_cfg(cfg))

    candidates = []
    for k in range(1, 193):
        if k * 5.0 / (2.0 * math.pi) > max_hz:
            continue
        p4 = single_phasor(v4_w, th4_w, k)
        p5 = single_phasor(v5_w, th5_w, k)
        gmean = math.sqrt((abs(p4) / 4.0) * (abs(p5) / 5.0))
        i4 = -p4 * impedance(4, k) * 1000.0
        i5 = -p5 * impedance(5, k) * 1000.0
        if abs(i4) < 2.0 or abs(i5) < 2.0:
            continue
        dphi = abs(math.degrees(np.angle(i5 / i4)))
        if dphi <= max_phase_diff_deg:
            candidates.append((gmean, k, dphi))
    candidates.sort(reverse=True)
    if len(candidates) < 4:
        raise ValueError("未找到 4 个满足双速相位一致性的机械阶次。")
    orders = sorted(k for _, k, _ in candidates[:4])
    # Re-fit selected 4 orders jointly to eliminate cross-order leakage
    v4_vec = fit_phasors(base4, dt, 4, direction, orders)
    v5_vec = fit_phasors(base5, dt, 5, direction, orders)
    est = [0.5 * (-v4_vec[i] * impedance(4, k) - v5_vec[i] * impedance(5, k)) * 1000.0 * init_scale
           for i, k in enumerate(orders)]
    return project_terms(orders, est, budget_ma=_budget_from_cfg(cfg))


def refine_terms(base4, base5, trial4, trial5, dt, trial_terms, cfg, direction, *,
                 damping=0.75, reg_ratio=0.04, min_response_rad_s=0.03):
    """Regularized dual-speed closed-loop refinement from baseline + trial captures."""
    if len(trial_terms) != 4:
        raise ValueError("试补偿需要 4 项系数。")
    orders = [int(k) for k, _, _ in trial_terms]
    i_trial = np.array([complex(c, -s) for _, c, s in trial_terms], dtype=complex)
    v4_b = fit_phasors(base4, dt, 4, direction, orders)
    v5_b = fit_phasors(base5, dt, 5, direction, orders)
    v4_t = fit_phasors(trial4, dt, 4, direction, orders)
    v5_t = fit_phasors(trial5, dt, 5, direction, orders)

    updated = []
    for idx in range(4):
        it = i_trial[idx]
        if abs(it) < 1.0:
            updated.append(it)
            continue
        dv4 = v4_t[idx] - v4_b[idx]
        dv5 = v5_t[idx] - v5_b[idx]
        if abs(dv4) < min_response_rad_s and abs(dv5) < min_response_rad_s:
            updated.append(it)
            continue
        # Normalized sensitivity G = (dv / speed) / I_trial
        g4 = (dv4 / 4.0) / it
        g5 = (dv5 / 5.0) / it
        # Dual-speed joint Tikhonov solve: min |v4_t/4 + g4*dI|^2 + |v5_t/5 + g5*dI|^2 + lam*|dI|^2
        denom = abs(g4) ** 2 + abs(g5) ** 2
        lam = reg_ratio * denom + 1e-12
        num = np.conj(g4) * (v4_t[idx] / 4.0) + np.conj(g5) * (v5_t[idx] / 5.0)
        delta_i = -damping * num / (denom + lam)
        # Bound single-step update to avoid overshoot
        max_step = max(80.0, 0.8 * abs(it))
        if abs(delta_i) > max_step:
            delta_i *= max_step / abs(delta_i)
        updated.append(it + delta_i)
    return project_terms(orders, updated, budget_ma=_budget_from_cfg(cfg))


def pack_trial_sweep(kt, current, speed, direction, terms):
    """Pack 29-byte E3 temporary 4-order hold request matching firmware app_cmd.c."""
    if speed not in (1, 2, 3, 4, 5) or direction not in (-1, 1):
        raise ValueError("E3 四阶恒速仅支持正反向 1~5 rad/s。")
    if len(terms) != 4:
        raise ValueError("E3 四阶恒速需要 4 项系数。")
    ripple.pack(11, list(terms) + list(terms))
    code = (19 + speed) if direction == 1 else (28 + speed)
    payload = bytearray(struct.pack("<ffB", float(kt), float(current), code))
    for k, c, s in terms:
        payload.extend(struct.pack("<Bhh", int(k), int(c), int(s)))
    return bytes(payload)


def build_profile(serial, cfg, fwd_terms, rev_terms):
    """Build an XDr-directional-v1 JSON dict compatible with ripple.install_directional."""
    if not serial:
        raise ValueError("缺少设备序列号。")
    terms = [list(row) for row in list(fwd_terms) + list(rev_terms)]
    ripple.pack(11, [tuple(r) for r in terms])
    return {
        "format": "XDr-directional-v1",
        "serial": serial,
        "parameters": dict(cfg),
        "terms": terms,
    }
