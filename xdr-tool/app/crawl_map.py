"""Learn positive-direction periodic load from independent timed 2 rad/s holds."""
import struct
import numpy as np

from app.mechanical import _record
from app.services.payload_codec import pack_mechanical_sweep
from protocol import FbId


def _profile(frames, dt, kt, inertia, friction):
    v, q, angle = _record(frames, dt)
    window = slice(round(.6/dt), round(3.3/dt))
    v, q, angle = v[window], q[window], np.unwrap(angle[window])
    if (abs(v.mean()-2) > .2 or np.max(abs(q)) >= 2.5 or
            np.max(abs(np.diff(angle))) > .05 or
            abs(angle[-1]-angle[0]-v.mean()*2.7) > .2):
        raise ValueError("2 rad/s 平台跟踪、电流或角度异常")
    h = round(.001/dt)
    avg = np.ones(2*h+1)/(2*h+1)
    load = np.convolve(q-friction/kt*v, avg, "valid")
    load -= inertia/kt*(v[2*h:]-v[:-2*h])/(2*h*dt)
    bins = np.rint(angle[h:-h]*512/(2*np.pi)).astype(int) % 512
    counts = np.bincount(bins, minlength=512)
    profile = np.bincount(bins, weights=load, minlength=512)/np.maximum(1, counts)
    profile[counts == 0] = np.nan
    return profile-np.nanmean(profile)


def learn(records, kt, inertia, friction, gain=.9):
    """records contains (frames, dt) pairs, checked for packet loss by caller."""
    if (not np.isfinite([kt,inertia,friction,gain]).all() or kt <= 0 or
            inertia <= 0 or friction < 0 or not 0 < gain <= 1.2 or len(records)<4):
        raise ValueError("需要有效电机模型和至少四次独立采样")
    rows = np.stack([_profile(x, dt, kt, inertia, friction) for x, dt in records])
    if np.min(np.isfinite(rows).sum(axis=0)) < 3:
        raise ValueError("整圈每格至少需要三次覆盖")
    scores = []
    for i, row in enumerate(rows):
        mask = np.isfinite(row)
        other = np.nanmedian(np.delete(rows,i,axis=0),axis=0)[mask]
        if min(np.std(other), np.std(row[mask])) < .005:
            raise ValueError("周期负载不足")
        scores.append(float(np.corrcoef(row[mask],other)[0,1]))
    if not min(scores) >= .85:
        raise ValueError("不同轮次的周期负载不一致")
    # Limit spatial bandwidth. Remove the mean again after clipping.
    spectrum = np.fft.rfft(np.nanmedian(rows,axis=0))
    spectrum[0] = 0
    spectrum[193:] = 0
    z = np.fft.irfft(spectrum)*gain*1000
    lo, hi = z.min(), z.max()
    for _ in range(32):
        offset = (lo+hi)/2
        if np.clip(z-offset,-600,600).mean() > 0:
            lo = offset
        else:
            hi = offset
    return np.rint(np.clip(z-offset,-600,600)).astype('<i2'), scores


def packets(table, kt, current, hold):
    """Verify each expected reply before sending the next block or the start packet."""
    z = np.asarray(table)
    if (type(hold) is not int or hold not in (1,2) or z.shape != (512,) or
            z.dtype.kind != 'i' or not np.isfinite(current) or
            z.max()>600 or z.min() < -600 or not 0 < np.max(abs(z)) <= 120*current or
            abs(int(z.sum()))>256):
        raise ValueError("试验表、校准电流或恒速档无效")
    base = pack_mechanical_sweep(kt,current,low_speed=True,hold=hold)
    blocks = []
    digest = 2166136261
    for index, row in enumerate(z.astype('<i2').reshape(32,16)):
        raw = row.tobytes()
        for byte in raw:
            digest = ((digest ^ byte)*16777619) & 0xffffffff
        blocks.append((bytes([5,index])+raw,struct.pack("<BBI",FbId.FB_EXECUTE,index+1,digest)))
    return blocks, base[:8]+struct.pack("<BI",24+hold,digest)
