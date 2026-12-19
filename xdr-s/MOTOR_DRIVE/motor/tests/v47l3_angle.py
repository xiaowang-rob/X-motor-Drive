"""Run from xdr-s. Test the constant-motion + fixed encoder distortion hypothesis."""
from pathlib import Path
import numpy as np


def turns(a, orders=(24, 28)):
    t = a[:, 0] / 1000
    assert np.allclose(np.diff(t), t[1]-t[0])
    x = -np.unwrap(a[:, 1])
    # First forward crossings. Keep all samples (including reversals) inside each turn.
    cuts = np.arange(x[0], x.max(), 2*np.pi)
    keep = np.r_[True, x[1:] > np.maximum.accumulate(x)[:-1]]
    times = np.interp(cuts, x[keep], t[keep])
    for origin, start, stop in zip(cuts, times, times[1:]):
        mask = (t >= start) & (t < stop)
        phase = origin + 2*np.pi*(t[mask]-start)/(stop-start)
        h = phase[:, None]*np.array(orders)
        X = np.column_stack((np.ones(len(h)), phase-origin, np.cos(h), np.sin(h)))
        y = np.column_stack((x[mask]-phase, a[mask, 3:]))
        coef = np.linalg.lstsq(X, y, rcond=None)[0][2:]
        yield 60/(stop-start), coef[:len(orders)]-1j*coef[len(orders):]


def report(a, label):
    speed, c = zip(*turns(a))
    c = np.asarray(c)
    print(label, len(speed), 'turns', round(np.mean(speed),2), 'rpm')
    for i, order in enumerate((24,28)):
        amp = np.rad2deg(abs(c[:,i,0]))
        print(order, 'deg mean/min/max', np.round([amp.mean(),amp.min(),amp.max()],4))
        if c.shape[-1] == 3:
            ref, fb = c[:,i,1:].T
            print('Iq ref/fb/error amplitudes A', np.round(
                [abs(ref).mean(),abs(fb).mean(),abs(ref-fb).mean()],4))


if __name__ == '__main__':
    # Positive control: fixed spatial distortion at four constant true speeds.
    for rpm in (51,104,154,204):
        t = np.arange(0,3,.002)
        x = t*rpm*np.pi/30
        f = x + np.deg2rad(.67)*np.sin(24*x) + np.deg2rad(.17)*np.cos(28*x)
        q = 2*np.pi/16384
        a = np.column_stack((t*1000, (-np.round(f/q)*q) % (2*np.pi)))
        amps = np.rad2deg(abs(np.array([c[:,0] for _,c in turns(a)])))
        np.testing.assert_allclose(amps.mean(axis=0), [.67,.17], atol=.002)
    for version in ('V4510','V4511'):
        data = np.loadtxt(Path('build')/version/'speed.csv', delimiter=',', skiprows=1)
        for end in ([8] if version == 'V4510' else [4,8,12,16]):
            part = data[(data[:,0] > (end-3)*1000) & (data[:,0] <= end*1000)]
            report(part, f'{version} {end}s')
