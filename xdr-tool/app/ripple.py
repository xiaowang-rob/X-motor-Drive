"""Developer-only speed ripple calibration. Angles in rad, current in A."""
import struct
import numpy as np
from protocol import Didx, FbId

CHANNELS = (Didx.DATA_THETA_MECH, Didx.DATA_VELOCITY, Didx.DATA_CURRENT_Q_REF)


def estimate(frames, sign):
    data = np.asarray(frames, dtype=float)
    if data.ndim != 2 or data.shape[1] != 3 or not np.isfinite(data).all():
        raise ValueError("请先采集连续的机械角度、速度和 Iq 参考。")
    phase, speed, iq = data.T
    x = sign*np.unwrap(phase)
    if x[-1]-x[0] < 6*np.pi:
        raise ValueError("当前方向未完成三圈。")
    turn = np.floor((x[-1]-x)/(2*np.pi)).astype(int)
    bins = np.rint(phase*512/(2*np.pi)).astype(int) % 512
    maps, means = [], []
    for i in range(3):
        mask = turn == i
        counts = np.bincount(bins[mask], minlength=512)
        if not counts.all() or np.max(abs(iq[mask])) >= 1.999:
            raise ValueError("角度覆盖不足或 Iq 达到试验上限，请重新采集。")
        z = np.bincount(bins[mask], weights=iq[mask])/counts
        maps.append(z-z.mean())
        means.append(sign*speed[mask].mean())
    if min(means) < .8 or max(means) > 3.5 or max(means) > min(means)*1.15:
        raise ValueError("需连续三圈稳定同向运行，建议 ±2 rad/s。")
    z = np.median(maps, axis=0)
    return np.mean(means), (np.roll(z,1)+2*z+np.roll(z,-1))/4-z.mean()


def harmonics(forward, reverse):
    if max(forward[0],reverse[0]) > 1.1*min(forward[0],reverse[0]):
        raise ValueError("正反转平均速度相差超过 10%。")
    f = np.fft.rfft((forward[1]+reverse[1])/2)*2/512
    terms = []
    for k in 1+np.argsort(-abs(f[1:65]))[:4]:
        a,b = round(1000*f[k].real), round(-1000*f[k].imag)
        if a or b:
            terms.append((int(k),a,b))
    if not terms:
        raise ValueError("没有可分辨的周期分量。")
    return terms


def pack(action, terms=()):
    if action not in range(4) or (action==1) != bool(terms) or len(terms)>4:
        raise ValueError("补偿操作或系数数量无效。")
    payload = bytearray(21)
    payload[0] = action
    seen = set()
    for i,(n,a,b) in enumerate(terms):
        if n in seen or not 1<=n<=64 or not 0<max(abs(a),abs(b))<=400:
            raise ValueError("补偿阶次或系数越界。")
        seen.add(n)
        struct.pack_into("<Bhh",payload,1+5*i,n,a,b)
    return bytes(payload)


def unpack(payload):
    if len(payload)!=22 or payload[0]!=FbId.FB_EXECUTE or payload[1]>2:
        raise ValueError("操作被拒绝，请确认固件支持、USB 已连接且电机已释放。")
    terms = [t for t in struct.iter_unpack("<Bhh", payload[2:]) if t[0]]
    if bool(payload[1]) != bool(terms) or pack(int(bool(terms)),terms)[1:] != payload[2:]:
        raise ValueError("补偿回读格式异常。")
    return payload[1],terms

def dynamic_spectrum(angle, sample_hz, direction, bands):
    """Offline order spectra from equally spaced signed mechanical angle samples.

    One result per absolute speed band (rad/s). Reject incomplete or undersampled
    scans. Input must already be checked for dropped frames by the caller.
    """
    angle = np.asarray(angle, dtype=float)
    if (angle.ndim != 1 or len(angle) < 3 or not np.isfinite(angle).all()
            or direction not in (-1, 1) or not np.isfinite(sample_hz) or sample_hz <= 0):
        raise ValueError("角度序列、方向或采样率无效。")
    tau = 2*np.pi
    x = np.unwrap(angle)
    v = np.gradient(x)*sample_hz
    crossings = np.flatnonzero(np.diff(np.floor(direction*(x-x[0])/tau)) > 0)+1
    turns = []
    for first, end in zip(crossings, crossings[1:]):
        q = x[first:end]
        speed = direction*v[first:end]
        if len(q) < 129 or np.any(speed <= 0) or np.any(direction*np.diff(q) <= 0):
            continue
        weight = speed/speed.sum()
        energy = .5*speed**2
        basis = np.exp(-1j*np.outer(np.arange(1, 65), q))
        turns.append((tau*sample_hz/len(q), 2*(basis@(weight*(energy-weight@energy)))))
    result = []
    for low, high in bands:
        spectra = np.array([s for rate, s in turns if low < rate < high])
        if len(spectra) < 2:
            raise ValueError("该速度区间缺少两圈连续、同向且采样充分的记录。")
        result.append(np.median(spectra.real, axis=0)+1j*np.median(spectra.imag, axis=0))
    return np.array(result)


def dynamic_shape(pairs):
    """Return orders and relative phase/weight only. No inferred current gain."""
    z = np.asarray(pairs, dtype=complex)
    if (z.ndim != 4 or z.shape[0] < 2 or z.shape[1] < 2 or z.shape[2:] != (2, 64)
            or not np.isfinite(z).all()):
        raise ValueError("需要独立复测的多档正反向频谱。")
    train = z[0].mean(axis=(0, 1))
    strength = abs(train)
    idx = np.argsort(-strength)[:4]
    idx = idx[strength[idx] > max(.2*strength.max(), 1e-8)]
    if not len(idx):
        raise ValueError("没有稳定的周期分量。")
    ref = train[idx]
    check = z[1:].mean(axis=2)[:, :, idx]/ref
    if np.any(abs(np.angle(check, deg=True)) > 25) or np.any(abs(check) < .25) or np.any(abs(check) > 4):
        raise ValueError("复测相位或幅值不一致。")
    coefficients = -1j*(idx+1)*ref
    return idx+1, coefficients/abs(coefficients).sum()
