"""Offline screening of repeated SinCos coast recordings, no device access.

Each CSV contains one uninterrupted, PWM-off, single-direction coast with
time_us,phase_rad columns. Use the ellipse-corrected signal angle before PLL.
The signal period need not be one motor revolution. Coefficients describe
repeatable residuals, not a calibrated angle reference or a current command.
"""
import argparse
import csv
from pathlib import Path

import numpy as np


def load_coast(path):
    """Require board sample times. USB arrival times can come in batches."""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        header = next(csv.reader(stream), [])
        if any(header.count(key) != 1 for key in ("time_us", "phase_rad")):
            raise ValueError(f"{path} 需要唯一的 time_us 和 phase_rad 列。")
        cols = (header.index("time_us"), header.index("phase_rad"))
        try:
            rows = np.loadtxt(stream, delimiter=",", usecols=cols, ndmin=2, comments=None)
        except ValueError as exc:
            raise ValueError(f"{path} 数据格式错误，{exc}") from exc
    return rows[:, 0], rows[:, 1]


def cycles(time_us, phase_rad, max_order=6):
    """Return absolute signal frequency (Hz) and [cos, sin] radians per cycle."""
    t = np.asarray(time_us, dtype=float)
    phase = np.asarray(phase_rad, dtype=float)
    if (t.ndim != 1 or t.shape != phase.shape or len(t) < 3
            or not np.isfinite(t).all() or not np.isfinite(phase).all()):
        raise ValueError("时间和信号角必须是等长、有限的一维序列。")
    if type(max_order) is not int or not 1 <= max_order <= 32:
        raise ValueError("最大阶次必须是 1～32 的整数。")
    dt = np.diff(t)
    if np.min(dt) <= 0 or np.max(dt) > 1.5 * np.min(dt):
        raise ValueError("采样中断或时钟异常。")
    angle = np.unwrap(phase)
    travel = (angle - angle[0]) * np.sign(angle[-1] - angle[0])
    delta = np.diff(travel)
    if np.min(delta) <= 0 or np.max(delta) * max_order > np.pi / 2:
        raise ValueError("存在停转、反转或角度采样密度不足，请截取连续滑行段。")
    boundaries = np.flatnonzero(np.diff(np.floor(travel / (2*np.pi)))) + 1
    if len(boundaries) < 4:
        raise ValueError("每段至少需要四个完整信号周期。")

    orders = np.arange(1, max_order + 1)
    rates, coeffs = [], []
    for start, end in zip(np.r_[0, boundaries[:-1]], boundaries):
        u = (t[start:end] - t[start]) / (t[end] - t[start]) - .5
        a = angle[start:end]
        h = np.outer(a, orders)
        # Simultaneous fit avoids subtracting part of a low order with the trend.
        design = np.column_stack((np.ones_like(u), u, u*u, np.cos(h), np.sin(h)))
        fit, _, rank, values = np.linalg.lstsq(design, a - a[0], rcond=None)
        if rank != design.shape[1] or values[0] > 1e4 * values[-1]:
            raise ValueError("角度覆盖不足，无法分离滑行趋势和周期误差。")
        coeffs.append(fit[3:].reshape(2, max_order).T)
        rates.append(1e6 / (t[end] - t[start]))
    return np.array(rates), np.array(coeffs)


def screen(records, max_order=6, floor_rad=.001):
    """Screen signal orders using independent runs and fast/slow cycle groups.

    At least two training runs and a final held-out run are required.
    Return {order: (cos, sin)}. Empty means no repeatable candidates.
    """
    if not np.isfinite(floor_rad) or floor_rad <= 0:
        raise ValueError("最小角幅值必须为正数。")
    runs, phases = [], []
    for time, angle in records:
        rates, coef = cycles(time, angle, max_order)
        # Detect copied recordings even if the file or time origin changed.
        if any(np.array_equal(angle, previous) for previous in phases):
            raise ValueError("信号角序列重复，请使用独立采集的滑行记录。")
        phases.append(np.asarray(angle).copy())
        mid = len(rates) // 2
        fast, slow = rates[:mid], rates[-mid:]
        if np.median(fast) < 1.3 * np.median(slow):
            raise ValueError("滑行速度跨度不足。")
        runs.append((coef[:mid], coef[-mid:]))
    if len(runs) < 3:
        raise ValueError("至少需要两段训练和一段独立验证记录。")
    # Equal weight per run. Neither speed group nor the held-out run can
    # rescue a candidate that is inconsistent in the other groups.
    centers = np.array([[np.median(g, axis=0) for g in run] for run in runs])
    base = np.median(centers[:-1], axis=(0, 1))
    amplitude = np.linalg.norm(base, axis=1)
    keep = amplitude >= floor_rad
    for run in runs:
        for group in run:
            errors = np.linalg.norm(group - base, axis=2)
            keep &= np.median(errors, axis=0) <= .4 * amplitude
    return {int(i+1): tuple(map(float, base[i])) for i in np.flatnonzero(keep)}


def main():
    parser = argparse.ArgumentParser(description="筛选滑行时重复出现的 SinCos 信号角谐波，仅离线分析。")
    parser.add_argument("csv", nargs="+", type=Path, help="含 time_us 和 phase_rad 的 CSV，末段仅作验证")
    parser.add_argument("--max-order", type=int, default=6)
    parser.add_argument("--floor-mrad", type=float, default=1.)
    args = parser.parse_args()
    try:
        runs = (load_coast(path) for path in args.csv)
        result = screen(runs, args.max_order, args.floor_mrad / 1000)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if not result:
        print("未找到跨速度、跨记录重复的分量。")
    for order, (c, s) in result.items():
        print(f"信号角 {order} 阶  cos {c*1000:+.3f} mrad  sin {s*1000:+.3f} mrad"
              f"  幅值 {np.hypot(c, s)*1000:.3f} mrad")


if __name__ == "__main__":
    main()
