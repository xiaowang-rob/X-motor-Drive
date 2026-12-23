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


class SpeedTest:
    """Advance only on fresh, synchronized speed reference and feedback batches."""

    def __init__(self, targets, limit, now):
        try:
            self.start, self.end = map(float, targets)
            limit = float(limit)
        except (ValueError, TypeError):
            raise ValueError("请输入起速和目标速度，单位 rad/s。") from None
        if not np.isfinite([self.start, self.end, limit]).all() or not (
                0 < max(abs(self.start), abs(self.end)) <= limit):
            raise ValueError(f"速度绝对值不能超过速度限幅 {limit:g} rad/s。")
        if np.float32(self.start) == np.float32(self.end):
            raise ValueError("请输入两个不同的速度。")
        self.stage = 0
        self.deadline = now + 1.5
        self.last_data = None
        self.after = 0
        self.hold = 0
        self.report = ""
        self.summary = ""

    def check(self, now):
        if now >= self.deadline:
            raise ValueError(("未收到采样数据", "起速未稳定，请检查限幅、负载或速度 PI",
                              "目标参考未到达，请检查速度限幅和加速度")[self.stage])
        if self.last_data is not None and now - self.last_data > .35:
            raise ValueError("示波数据中断")

    def advance(self, now, ref, speed, count, dt):
        self.check(now)
        self.last_data = now
        if ref is None or speed is None or not dt or not np.isfinite(dt) or dt <= 0 or count <= 0 or len(ref) != len(speed) or (
                not np.isfinite(ref[-count:]).all() or not np.isfinite(speed[-count:]).all()):
            raise ValueError("速度反馈无效")
        if self.stage == 0:
            self.stage = 1
            self.deadline = now + 5
            return self.start
        if self.stage == 1:
            n = int(np.ceil(200 / dt))
            self.after += count
            if self.after < n or len(ref) < n:
                return
            baseline = speed[-n:]
            # A large second step must not make a stalled first step look settled.
            tolerance = min(.1 * abs(self.end - self.start), max(.1, .1 * abs(self.start)))
            if self.start:
                tolerance = min(tolerance, .5 * abs(self.start))
            if (np.allclose(ref[-n:], self.start, rtol=1e-5, atol=1e-6)
                    and abs(baseline.mean() - self.start) <= tolerance
                    and baseline.std() <= tolerance):
                self.stage = 2
                self.deadline = now + 5
                self.after = 0
                self.before = n
                return self.end
            return
        self.after += count
        size = self.before + self.after
        if size > len(ref):
            raise ValueError("波形缓存已满，请缩小速度变化范围")
        self.hold = self.hold + count if np.allclose(ref[-count:], self.end, rtol=1e-5, atol=1e-6) else 0
        if self.hold * dt >= 600:
            self.report = analyze_speed(ref[-size:], speed[-size:], dt)
            tail = speed[-int(np.ceil(100 / dt)):]
            self.summary = (f"目标 {self.end:g} · 末段均速 {tail.mean():.2f} · "
                            f"误差 {self.end - tail.mean():+.2f} rad/s")
