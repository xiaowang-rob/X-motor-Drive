"""Offline V3.8.1 locked-rotor q-axis check. Run with project venv and V37 recordings."""
import csv
import json
from pathlib import Path
import numpy as np

build = Path(__file__).resolve().parents[3] / "build"
p = json.loads((build / "V3-Step/before.json").read_text())
dt = 1/20000
kp, ki, alpha, R, L = (p[k] for k in ("qclkp","qclki","cfalpha","motor_rs","motor_lq"))
groups = {}
with (build / "V37/fixed1/raw.csv").open() as f:
    for row in csv.DictReader(f):
        if row["scheme"] == "E3":
            groups.setdefault((int(row["round"]),float(row["target_A"])),[]).append(row)


def trace(rows):
    def col(key):
        return np.array([float(r[key]) for r in rows])
    def phases(prefix):
        return np.column_stack([col(prefix+c) for c in "uvw"])
    q = -np.sin(col("theta_e")[:,None]-np.arange(3)*2*np.pi/3)
    def project(v):
        return (q*v).sum(axis=1)*2/3
    i, ref, u = map(col, ("iq","iq_ref","uq"))
    raw = project(phases("i"))
    pwm = phases("preload_")
    active = np.flatnonzero(ref)
    assert np.array_equal(col("t_us")[active],np.arange(80)*50)
    assert np.array_equal(phases("sampled_")[active],pwm[active-2])
    comp = project(np.clip(q*ref[:,None]/.55,-1,1))*400e-9/dt*col("vbus")
    volts = project(pwm)*col("vbus")/col("arr")
    a = active
    err = ref-i
    residual = [i[a]-(1-alpha)*i[a-1]-alpha*raw[a],
                u[a]-u[a-1]-kp*(err[a]-err[a-1])-ki*dt*err[a-1],
                volts[a]-u[a]-comp[a]]
    return i[a],volts[a],comp[a],np.array(residual)


data = {k:trace(v) for k,v in groups.items()}
assert len(data)==24
if __name__ == "__main__":
    print("R L",R,L,"RMS filter(A), PI(V), PWM(V)",np.sqrt(np.mean(
        [v[3]**2 for v in data.values()],axis=(0,2))))
# Effective bridge + winding voltage from last 30 frames, pooled polarities.
amps = np.array([0,.25,.5,1,2])
volts = [0.]
for target in amps[1:]:
    volts.append(np.mean([np.sign(a)*v[1][-30:].mean()
                          for (r,a),v in data.items() if r<=2 and abs(a)==target]))
if __name__ == "__main__":
    print("steady V",volts)
assert min(np.diff(volts))>0


def simulate(target,comp,calibrated):
    # Peak sampled one tick before consumption. PWM latches midway between peaks.
    x = prev = filt = integral = applied = 0.
    out = []
    for feed in comp:
        filt += alpha*(prev-filt)
        out.append(filt)
        error = target-filt
        command = kp*error+integral+(feed if calibrated else 0)
        integral += ki*dt*error
        prev = x
        for u in (applied,command):
            for _ in range(8):
                h = dt/16
                a = abs(x)
                loss = (np.interp(a,amps,volts)-R*min(a,2)) if calibrated else 0
                decay = np.exp(-R*h/L)
                x = decay*x+(1-decay)*(u-np.sign(x)*loss)/R
        applied = command
    return np.array(out)


def t90(y,a):
    hits = np.flatnonzero(np.convolve((y/a>=.9).astype(int),np.ones(5),"valid")==5)
    return hits[0]*50 if len(hits) else np.nan


if __name__ == "__main__":
    print("round 3: A, measured/ideal/calibrated T90(us), ideal/calibrated MAE(mA)")
    errors = []
    for (r,a),(y,_,comp,_) in data.items():
        if r!=3:
            continue
        predictions = [simulate(a,comp,c) for c in (False,True)]
        errors.append(np.mean(abs(predictions-y),axis=1)*1000)
        print(a,*(t90(z,a) for z in [y]+predictions),errors[-1].round(1))
    print("mean MAE(mA)",np.mean(errors,axis=0))
