"""Three independent E3 captures. E8 only loads disabled RAM coefficients."""
import math
import numpy as np

from app.mechanical import (_record, compensation_candidate, low_speed_report,
                            order_fit)
from app import ripple


def refine(baseline, trial, dt, terms):
    """Estimate a local response per order from matched 5 rad/s plateaus."""
    if not 1 <= len(terms) <= 2 or sum(math.hypot(c,s) for _,c,s in terms) > 200:
        raise ValueError("试补偿超出可辨识范围")
    ripple.pack(1, terms)
    def spectrum(record):
        v, _, angle = _record(record, dt)
        window = slice(round(.6/dt), round(1.6/dt))
        theta = np.unwrap(angle[window])
        if (abs(v[window].mean()-5) > .5 or np.max(abs(np.diff(theta))) > .1 or
                abs(theta[-1]-theta[0]-v[window].mean()) > .75):
            raise ValueError("试补偿机械角或速度异常")
        x = np.column_stack([np.ones(len(theta))] + [
            f(k*theta) for k, _, _ in terms for f in (np.cos, np.sin)])
        if np.linalg.cond(x) > 10:
            raise ValueError("角度覆盖不足")
        coef = np.linalg.lstsq(x, v[window], rcond=None)[0][1:]
        return coef[::2] + 1j*coef[1::2]

    before, after = spectrum(baseline), spectrum(trial)
    delta = after-before
    if (np.any(abs(delta) < .05) or np.any(abs(after) >= abs(before))):
        raise ValueError("试补偿响应过小或有阶次恶化，停止辨识")
    response = delta / np.array([complex(c,s) for _,c,s in terms])
    ideal = -before / response
    # Solve the bounded least-squares allocation at 1 mA resolution.
    first = np.arange(199)
    amps = np.column_stack([first,198-first])[:, :len(terms)]
    amps = np.minimum(amps, abs(ideal))
    cost = np.sum((abs(before)-abs(response)*amps)**2, axis=1)
    z = np.round(ideal/abs(ideal)*amps[np.argmin(cost)])
    result = [(k, int(a.real), int(a.imag)) for (k,_,_), a in zip(terms,z) if a]
    if not result or sum(math.hypot(c,s) for _,c,s in result) > 200:
        raise ValueError("二次补偿超出电流预算")
    return result


class RippleTrial:
    def __init__(self, current, model):
        self.current = current
        self.model = model
        self.stage = 0
        self.pending = None
        self.terms = []
        self.reports = []

    def collect(self, frames, dt):
        if self.pending or self.stage != len(self.reports) or self.stage > 2:
            raise ValueError("补偿辨识顺序异常")
        if self.stage and dt != self.dt:
            raise ValueError("采样周期变化")
        report = low_speed_report(frames, dt)
        if any(abs(mean-target) > .1*target or minimum <= .5*target
               for target, mean, _, minimum, *_ in report):
            raise ValueError("跟踪异常，停止补偿辨识")
        self.reports.append(report)
        if self.stage == 0:
            self.dt = dt
            self.base = np.array(frames, dtype=float)
            fits = order_fit(self.base, dt, *self.model, orders="auto")
            self.terms = compensation_candidate(fits)
        elif self.stage == 1:
            if report[0][2] >= self.reports[0][0][2] or report[1][2] > self.reports[0][1][2]*1.1:
                raise ValueError("试补偿未改善低速或高速波动增大，已停止")
            self.terms = refine(self.base, frames, dt, self.terms)
        else:
            return None
        self.pending = ripple.pack(1, self.terms)
        return self.pending

    def acknowledge(self, payload):
        if not self.pending or ripple.unpack(payload) != (1, self.terms):
            raise ValueError("补偿表回读不一致，已停止")
        self.pending = None
        self.stage += 1

    def passed(self):
        return (len(self.reports) == 3 and all(r[-1] for r in self.reports[2]) and
                self.reports[2][0][2] < self.reports[0][0][2] and
                self.reports[2][1][2] <= self.reports[0][1][2]*1.1)
