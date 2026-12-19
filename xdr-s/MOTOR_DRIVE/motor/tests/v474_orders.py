"""Run from xdr-s with NumPy. Offline only. Angles are mechanical radians."""
from pathlib import Path
import json
import numpy as np

root = Path("build")


def time_peak(t, v):
    # Direct Fourier projection also handles the irregular USB sampling times.
    f = np.arange(3, .48 / np.median(np.diff(t)), .05)
    spectrum = np.exp(-2j*np.pi*np.outer(f, t)) @ ((v-v.mean())*np.hanning(len(t)))
    return f[np.argmax(abs(spectrum))]


def analyze(label, t, raw, direction):
    x = direction*np.unwrap(raw.astype(float))/(2*np.pi)
    v = np.gradient(x, t)*60
    # First crossing only. Avoid overweighting slow or stationary angles.
    keep = np.r_[True, x[1:] > np.maximum.accumulate(x)[:-1]]
    grid = np.arange(x[0], x.max(), 1/720)
    z = np.interp(grid, x[keep], v[keep])
    def fit(orders):
        phase = 2*np.pi*np.outer(grid, orders)
        a = np.column_stack([np.ones(len(grid)), np.cos(phase), np.sin(phase)])
        b = np.linalg.lstsq(a, z, rcond=None)[0]
        amps = np.hypot(*b[1:].reshape(2,-1))
        return amps, 1-np.var(z-a@b)/np.var(z)
    best = max(range(1, 91), key=lambda m: fit([m])[1])
    amps, joint = fit([24,28])
    hz = time_peak(t,v)
    print(f"{label:12} {x[-1]-x[0]:5.2f} {v.mean():6.1f} {hz:5.2f} {best:3} "
          f"{amps[0]:5.1f} {amps[1]:5.1f} {fit([24])[1]:5.1%} {joint:5.1%}")


def predict_last_turn(part):
    """Forward V4511. Predict speed ripple only, not compensating current."""
    x = -np.unwrap(part[:, 1]) / (2*np.pi)
    keep = np.r_[True, x[1:] > np.maximum.accumulate(x)[:-1]]
    n = int(x.max()-x[0])
    if n < 2:
        raise ValueError("Need at least two full turns")
    # Split before differentiation/interpolation can borrow holdout samples.
    cut = np.searchsorted(np.maximum.accumulate(x), x[0]+n-1)
    def spectrum(start, stop, turns, origin):
        a = part[start:stop]
        pos = x[start:stop]
        speed = np.gradient(pos, a[:, 0]*.001)*60
        mask = keep[start:stop]
        grid = origin + np.arange(360*turns)/360
        y = np.interp(grid, pos[mask], speed[mask]).reshape(turns,360)
        return np.fft.rfft(y,axis=1).mean(axis=0)
    train = spectrum(0,cut,n-1,x[0])
    test = spectrum(cut,len(x),1,x[0]+n-1)
    orders = 1+np.argsort(-abs(train[1:46]))[:2]
    pred = np.fft.irfft(train*np.isin(np.arange(len(train)), orders))
    actual = np.fft.irfft(test)
    return n, orders, 1-np.var(actual-pred)/np.var(actual)


if __name__ == "__main__":
    print("source       turns    rpm    Hz  ord  A24   A28   R2_24 joint")
    for name in ("V4510","V4511"):
        a = np.loadtxt(root/name/"speed.csv", delimiter=",", skiprows=1)
        for end in ([8] if name=="V4510" else [4,8,12,16]):
            part = a[(a[:,0]>(end-2)*1000) & (a[:,0]<=end*1000)]
            analyze(f"{name} {end}s", part[:,0]*.001, part[:,1], -1)
            if name == "V4511":
                clip = a[(a[:,0]>(end-3)*1000) & (a[:,0]<=end*1000)]
                n, orders, score = predict_last_turn(clip)
                print(f"holdout: {n} turns, orders {orders}, explained {score:.1%}")
    b = root/"V473C/pi474_rev.bin"
    n = int(np.fromfile(b,"<u4",count=1)[0])
    a = np.fromfile(b,"<f4",offset=4,count=2*n).reshape(n,2)
    t = .002*np.arange(1,n+1)
    for start in (.89,.91):
        analyze(f"rev {start}", t[t>=start], a[t>=start,0], 1)
    # No raw angle in the forward USB log. Frequency check only.
    a = np.array(json.loads((root/"V473C/pi474_1.json").read_text()))
    a = a[(a[:,3]==2) & (a[:,11]>32000)]
    t, v = a[:,11]/20000, a[:,10]/14*30/np.pi
    print(f"forward USB {v.mean():.2f} rpm {time_peak(t,v):.2f} Hz")
