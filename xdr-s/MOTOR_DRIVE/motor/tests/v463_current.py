"""Run with NumPy from xdr-s. Reads only V4.6.2 captures, no hardware access."""
import csv
import struct
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
SRC, OUT = ROOT / "build/V462", ROOT / "build/V463"
R, L, DT, ALPHA = .07501626, 8.989078e-6, 50e-6, .5440619
COEF = np.tile([.44, .50], 6)
TARGET = np.repeat([.5, -.5, 1., -1., 2., -2.], 2)
KP, KI = COEF[:, None] * 6283.18555 * L, COEF[:, None] * 6283.18555 * R


def park_q(abc, theta):
    u, v, w = abc.transpose(2, 0, 1)
    return ((v-w) / np.sqrt(3) * np.cos(theta)
            - (2*u-v-w) / 3 * np.sin(theta))


def save(name, fields, rows):
    with (OUT / name).open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(fields.split())
        writer.writerows(rows)


def decode():
    a = np.array([list(struct.iter_unpack("<12f8H", (SRC / f"step{i:02}.bin").read_bytes()))
                  for i in range(12)])
    assert a.shape == (12, 200, 20) and np.isfinite(a).all()
    assert np.all(a[:, :, 15] == 4249)
    assert np.array_equal(a[:, 2:, 12:15], a[:, :-2, 16:19])
    ref, iq, uq, angle, bus = a.transpose(2, 0, 1)[[1, 3, 5, 6, 8]]
    start = (ref != 0).argmax(1)
    active = np.arange(200) - start[:, None]
    assert np.array_equal(ref, TARGET[:, None] * ((active >= 0) & (active < 80)))
    prop = KP * (ref-iq)
    integral = uq-prop
    residual = np.diff(integral) - KI*DT*(ref-iq)[:, :-1]
    assert abs(residual).max() < 1e-6
    # The current transform uses the previous angle. New PWM uses this angle.
    phases = a[:, :, 9:12]
    raw = park_q(phases[:, 1:], angle[:, :-1])
    assert abs(iq[:, 1:] - (1-ALPHA)*iq[:, :-1] - ALPHA*raw).max() < 1e-5
    preload = park_q(a[:, :, 16:19], angle) * bus / 4249
    blend = park_q(np.clip(phases/.4, -1, 1), angle) * bus * .002
    print("PI max residual (V)", abs(residual).max(),
          "preload minus PI and predicted compensation P95 (V)",
          np.percentile(abs(preload-uq-blend), 95))
    save("voltage.csv", "run coef ref_A us iq_A P_V I_V uq_V preload_q_V blend_q_V",
         ([i, COEF[i], ref[i,j], active[i,j]*50, iq[i,j], prop[i,j], integral[i,j],
           uq[i,j], preload[i,j], blend[i,j]] for i in range(12) for j in range(200)))
    # Last 1 ms voltage balance; the endpoints span 20 physical sample intervals.
    # Estimate net extra voltage at PI output; this includes unmodelled effects.
    for level in (.5, 1, 2):
        values = []
        for i in np.flatnonzero(abs(TARGET) == level):
            k = start[i]+60
            segment = raw[i, k-1:k+20]
            resistive = R * ((segment[1:]+segment[:-1])*.5).mean()
            inductive = L * (segment[-1]-segment[0]) / (20*DT)
            applied = .5*(uq[i,k-3:k+17]+uq[i,k-2:k+18]).mean()
            values.append(np.sign(TARGET[i])*(applied-resistive-inductive))
        print(level, "A, tail extra (mV)", np.round(1000*np.array(values), 2))
    return iq[np.arange(12)[:, None], start[:, None]+np.arange(80)]


def simulate(cap, knee, power):
    """Net drop after existing software compensation. Start at zero, locked rotor."""
    x = delay = fb = acc = hold = np.zeros((12, np.size(cap)))
    history = []
    for _ in range(80):
        fb = fb + ALPHA*(delay-fb)
        history.append(fb)
        err = TARGET[:, None]-fb
        cmd = KP*err + acc
        acc = acc + KI*DT*err
        delay = x
        # One stale frame, latch after half a period. Explicit midpoint substeps.
        for drive in (hold, hold, cmd, cmd):
            def slope(y):
                drop = cap*np.sign(y)*np.minimum(abs(y)/knee, 1)**power
                return (drive-R*y-drop)/L
            x = x + DT/4*slope(x+DT/8*slope(x))
        hold = cmd
    return np.stack(history, axis=1)


def t90(q):
    mask = q/TARGET[:, None] >= .9
    return np.where(mask.any(1), mask.argmax(1)*.05, np.nan)


def validate(actual):
    grid = np.array(np.meshgrid(np.arange(.16,.251,.005), np.arange(.5,1.21,.05),
                                np.arange(.8,2.21,.2))).reshape(3,-1)
    pred = simulate(*grid)
    score = np.mean((pred-actual[:, :, None])**2, axis=1)
    results = [simulate(0,1,1)[:, :, 0]]
    fits = []
    for name, labels in (("coef", COEF), ("amplitude", abs(TARGET))):
        cv = np.zeros_like(actual)
        for label in np.unique(labels):
            test = labels == label
            best = np.argmin(score[~test].mean(0))
            cv[test] = pred[test, :, best]
            fits.append([name, label, *grid[:, best], np.sqrt(score[test,best].mean())])
        results.append(cv)
    save("fits.csv", "held_out value cap_V knee_A power rmse_A", fits)
    for x in results:
        print("RMSE (A), T90 MAE (ms)", np.sqrt(np.mean((actual-x)**2)),
              np.mean(abs(t90(x)-t90(actual))))
    data = [actual, *results]
    save("metrics.csv", "coef target_A actual_ms ideal_ms by_coef_ms by_amp_ms "
         "actual_peak_ratio ideal_peak_ratio by_coef_peak_ratio by_amp_peak_ratio",
         zip(COEF, TARGET, *map(t90, data), *[(x/TARGET[:,None]).max(1) for x in data]))
    return data

def plot(data):
    colors = ["#102a43", "#9aa9b8", "#007f83", "#c85a16"]
    names = ["Measured", "Ideal RL", "Held-out gain", "Held-out amplitude"]
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1170" height="875" '
           'font-family="Segoe UI, sans-serif" fill="#19344c">',
           '<rect width="100%" height="100%" fill="#f4f7fa"/>',
           '<text x="35" y="36" font-size="22">V4.6.3   |   Iq / target   ·   4 ms pulse</text>']
    for j, label in enumerate(names):
        svg.append(f'<text x="{480+j*165}" y="36" fill="{colors[j]}">{label}</text>')
    for i in range(12):
        left, top = 52+i%4*287, 105+i//4*261
        svg.append(f'<g transform="translate({left},{top})"><rect width="232" height="185" fill="white"/>'
                   f'<text y="-13">{TARGET[i]:+g} A    /    coef {COEF[i]:.2f}</text>')
        for level in (0,.5,1):
            y = 155-120*level
            svg.append(f'<path d="M0 {y}h232" stroke="#ccd6df"/>'
                       f'<text x="-6" y="{y+5}" text-anchor="end">{level:g}</text>')
        for ms in range(5):
            svg.append(f'<text x="{ms*58}" y="205" text-anchor="middle">{ms}</text>')
        for j in (1,3,2,0):
            pts = " ".join(f"{k*2.9:.1f},{155-120*v/TARGET[i]:.1f}" for k,v in enumerate(data[j][i]))
            dash = 'stroke-dasharray="5 3"' if j==3 else ''
            svg.append(f'<polyline points="{pts}" fill="none" stroke="{colors[j]}" stroke-width="2" {dash}/>')
        svg.append('</g>')
    svg.append('<text x="560" y="865">Time (ms)</text></svg>')
    (OUT / "comparison.svg").write_text("".join(svg), encoding="utf-8")


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    plot(validate(decode()))

