"""Single transition in a contiguous speed capture, in rad/s and ms."""
import numpy as np


def analyze_speed(reference, feedback, interval):
    r, v = (np.asarray(a, dtype=float) for a in (reference, feedback))
    if (r.ndim != 1 or r.shape != v.shape or not r.size or not interval
            or not np.isfinite(interval) or interval <= 0
            or not np.isfinite(r).all() or not np.isfinite(v).all()):
        raise ValueError("需要两路同步、连续的速度数据。")
    changes = np.flatnonzero(np.diff(r)) + 1
    if not changes.size or r[-1] == r[0]:
        raise ValueError("请采集一次速度变化，保留变化前后的平台。")
    start, end = changes[0], changes[-1]
    window = max(5, int(np.ceil(100 / interval)))
    if start < window or len(v) - end < window:
        raise ValueError("请在速度变化前后各保留至少 100 ms 数据。")
    delta = r[-1] - r[0]
    if np.any(np.diff(r) * np.sign(delta) < 0):
        raise ValueError("速度参考多次换向，请分段采集。")
    tail = v[-window:]
    text = [f"参考速度 {r[0]:.3g} → {r[-1]:.3g} rad/s",
            f"末段 100 ms 平均误差 {r[-1]-tail.mean():+.3f} rad/s",
            f"末段速度标准差 {tail.std():.3f} rad/s"]
    if start != end:
        text.append(f"参考分多步变化，历时 {(end-start)*interval:g} ms，跳过阶跃指标。")
    else:
        baseline = v[start-window:start]
        if abs(baseline.mean()-r[0]) > .1*abs(delta) or baseline.std() > .1*abs(delta):
            raise ValueError("起始速度未稳定跟踪参考，请重新采集。")
        progress = (v[start:]-r[0])/delta
        hits = np.flatnonzero(progress >= .9)
        text.append(f"首次达到 90% 用时 {hits[0]*interval:g} ms" if hits.size else "采样期间未达到 90%")
        text.append(f"观测超调 {max(0., progress.max()-1)*100:.1f}%")
    text.append("时间按采样间隔估算，基础格式无法检测传输丢点。")
    return "\n".join(text)
