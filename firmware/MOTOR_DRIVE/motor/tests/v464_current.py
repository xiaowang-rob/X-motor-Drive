"""Offline V4.6.4 screen. No target access. Run v463_current.py first.
Net plant already includes the original 100 ns / 0.4 A correction.
Only compare incremental voltage. This scalar model cannot validate D-axis
dynamics, rotor movement, phase ripple, or switching edges on hardware.
"""
from itertools import product
import csv
import struct
import numpy as np
import v463_current as base

OUT = base.ROOT / "build/V464"
DT, R, L = base.DT, base.R, base.L
LEVELS = (.5, 1., 2.)
# All five fits from the two cross-validation splits, not five independent motors.
with (base.OUT / "fits.csv").open() as f:
    fits = [tuple(float(row[k]) for k in ("cap_V", "knee_A", "power"))
            for row in csv.DictReader(f)]
assert len(fits) == 5
# theta=1.08 rad is near the recorded angle; the others stress the projection.
cases = np.array(list(product(range(len(fits)), LEVELS, (-1,1), (.44,.5),
                              (1.08, 0., np.pi/6), (0.,.04))))
fit, level, sign, coef, theta, noise = cases.T[:, :, None]
cap, knee, power = np.asarray(fits)[fit[:,0].astype(int)].T[:, :, None]
target = sign*level
kp, ki = coef*6283.18555*L, coef*6283.18555*R
axis = -np.sin(theta + np.array([0, -2*np.pi/3, 2*np.pi/3]))
d_axis = np.cos(theta + np.array([0, -2*np.pi/3, 2*np.pi/3]))
profiles = [('base', 0, .4)] + list(product(('feedback','reference'), (50,100,150,200,250,300), (.2,.4,.8,1.2)))
# Restrict added feedforward to small commands, tapering out over 0.5..1 A.
profiles += [('low_ref', n, .4) for n in (100,150,200)]
source = np.array([p[0] in ('reference', 'low_ref') for p in profiles])
taper = np.array([p[0]=='low_ref' for p in profiles])
extra = np.array([p[1] for p in profiles])*1e-9/DT*16.08
blend = np.array([p[2] for p in profiles])


def simulate(reverse=False, subdivisions=2, command=target):
    # Same pseudo-noise across candidates. Zero-sum phase perturbation in A.
    rng = np.random.default_rng(462)
    x = delay = acc = fb = hold = np.zeros((len(cases), len(profiles)))
    currents, d_peak = [], np.zeros_like(x)
    for tick in range(160):
        ref = command if tick < 80 else (-command if reverse else 0*command)
        perturb = rng.normal(size=axis.shape)
        perturb = noise*(perturb-perturb.mean(1, keepdims=True))
        measured = delay + (2/3)*(perturb*axis).sum(1, keepdims=True)
        fb = fb + base.ALPHA*(measured-fb)
        currents.append(fb)
        err = ref-fb
        cmd = kp*err+acc
        acc = acc+ki*DT*err
        scale = np.where(taper, np.clip(2*(1-abs(ref)), 0, 1), 1)
        dv_q, dv_d = 0., 0.
        for j in range(3):
            q = axis[:, j:j+1]
            phase = np.where(source, ref*q, delay*q+perturb[:, j:j+1])
            dv = (2/3)*extra*scale*np.clip(phase/blend, -1, 1)
            dv_q = dv_q+dv*q
            dv_d = dv_d+dv*d_axis[:, j:j+1]
        d_peak = np.maximum(d_peak, abs(dv_d))
        cmd = cmd+dv_q
        delay = x
        dt = DT/(2*subdivisions)
        for volts in (hold, cmd):
            def slope(y):
                drop = cap*np.sign(y)*np.minimum(abs(y)/knee, 1)**power
                return (volts-R*y-drop)/L
            for _ in range(subdivisions):
                x = x+dt*slope(x+.5*dt*slope(x))
        hold = cmd
    return np.array(currents), d_peak


def summarize(y, rev, d_peak):
    def edges(z):
        hits = z >= .9
        # A non-crossing gets the full window and a separate failure count.
        return np.where(hits.any(0), hits.argmax(0), 80)*.05
    rise = edges(y[:80]/target)
    flip = edges(-rev[80:]/target)
    over = np.maximum(0, (y[:80]/target).max(0)-1)*100
    opposite = np.maximum(0, (-y[80:]*sign).max(0))*1000
    tail = np.sqrt(np.mean(y[-20:]**2, axis=0))*1000
    rev_over = np.maximum(0, (-rev[80:]/target).max(0)-1)*100
    rows = []
    for lvl in LEVELS:
        m = level[:,0]==lvl
        for j, profile in enumerate(profiles):
            rows.append([*profile,lvl, np.median(rise[m,j]), np.max(rise[m,j]),
                         np.sum(rise[m,j]>=4), np.max(over[m,j]), np.max(opposite[m,j]),
                         np.max(tail[m,j]), np.median(flip[m,j]), np.max(rev_over[m,j]),
                         1000*np.max(d_peak[m,j]), np.sum(flip[m,j]>=4)])
    return rows



def replay_sensitivity(y):
    """Transfer only predicted changes to measured traces, not a new measurement.
    Assumes the measured model discrepancy is unchanged and aligned in time.
    """
    rows = []
    for i, (amplitude, gain) in enumerate(zip(base.TARGET, base.COEF)):
        trace = np.array(list(struct.iter_unpack("<12f8H",
                         (base.SRC/f"step{i:02}.bin").read_bytes())))
        k = np.flatnonzero(trace[:,1])[0]
        data = trace[k:k+160]
        assert len(data)==160 and np.all(data[:80,1]==amplitude)
        m = ((level[:,0]==abs(amplitude)) & (sign[:,0]==np.sign(amplitude))
             & (coef[:,0]==gain) & (theta[:,0]==1.08) & (noise[:,0]==0))
        assert m.sum()==len(fits)
        adjusted = data[:,3,None,None] + y[:,m,:] - y[:,m,:1]
        for j, profile in enumerate(profiles):
            q = adjusted[:,:,j] * np.sign(amplitude)
            hits = q[:80] >= .9*abs(amplitude)
            times = np.where(hits.any(0), hits.argmax(0), 80)*.05
            peak = q[:80].max(0)
            if j==0:
                assert np.allclose(peak, np.max(data[:80,3]*np.sign(amplitude)))
            rows.append([i, amplitude, gain, *profile, np.median(times),
                         np.max(peak), np.max(abs(q[140:])), np.sum(~hits.any(0))])
    with (OUT/"sensitivity.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow("run target_A coef source extra_ns blend_A median_T90_ms max_peak_A max_last_ms_A missed".split())
        w.writerows(rows)

if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    y, d = simulate()
    rev, _ = simulate(True)
    assert np.array_equal(y[:80], rev[:80]) and np.isfinite(y).all() and np.isfinite(rev).all()
    rows = summarize(y, rev, d)
    with (OUT/"screen.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow("source extra_ns blend_A level_A median_T90_ms worst_T90_ms missed max_overshoot_pct max_reverse_after_zero_mA max_last_ms_rms_mA median_reversal_ms max_reversal_overshoot_pct max_extra_d_mV missed_reversal".split())
        w.writerows(rows)
    replay_sensitivity(y)
    assert np.array_equal(y[:, level[:,0]>=1, -3:], np.repeat(y[:, level[:,0]>=1, :1], 3, axis=2))
    # Check smaller commands and the taper region beyond the calibrated levels.
    with (OUT/"transition.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow("target_A source extra_ns blend_A median_T90_ms missed max_overshoot_mA".split())
        for amp in (.1,.25,.5,.625,.75,.875,1.,2.):
            small, _ = simulate(command=amp*sign)
            subset = level[:,0] == (amp if amp in LEVELS else .5)
            aligned = (small[:80]*sign)[:,subset]
            hits = aligned >= .9*amp
            for j in [0,49,50,51]:
                crossing = np.where(hits[:,:,j].any(0), hits[:,:,j].argmax(0), 80)
                w.writerow([amp,*profiles[j],np.median(crossing)*.05,
                            np.sum(crossing==80),1000*max(0,aligned[:,:,j].max()-amp)])
    print(len(cases), "cases per profile,", len(profiles), "profiles")

