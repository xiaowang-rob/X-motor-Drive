"""Offline helpers for the developer position scan. Input is 1 kHz timed telemetry."""
import math
import numpy as np


def phase_origin(samples):
    pos, theta, vel = np.asarray(samples, dtype=float).T
    if len(pos)<100 or not np.isfinite(samples).all() or np.max(abs(vel))>.15:
        raise ValueError("stationary encoder required")
    phase = np.unwrap(theta-pos)
    if np.ptp(phase)>.002 or np.ptp(pos)>.002:
        raise ValueError("unstable angle reference")
    return float(np.mean(phase)) % math.tau


def settled(rows, target, offset, tolerance_deg=.5):
    """Only accept 100 continuous ms. Average the final 50 ms of measured Iq."""
    if len(rows)<101:
        return None
    a=np.asarray(rows[-101:],dtype=float)
    if not np.isfinite(a).all() or not np.all(np.diff(a[:,0])==1):
        raise ValueError("invalid or missing data")
    _,pos,vel,iq=a.T
    if np.max(abs(pos-target))>math.radians(tolerance_deg) or np.max(abs(vel))>.15:
        return None
    return ((float(pos[-50:].mean())+offset)%math.tau,float(iq[-50:].mean()))


def targets(start, count=128, shift=0, divisions=128):
    if count<1 or divisions not in (128,512) or count>divisions or shift not in (0,.5):
        raise ValueError("invalid scan")
    for idx in [*range(1,count+2),*range(count,0,-1)]:
        yield idx,start+math.tau*(idx+shift)/divisions


if __name__=='__main__':
    x=np.linspace(-.0004,.0004,101)
    offset=phase_origin(np.column_stack((x,x%math.tau,x*0)))
    a=np.column_stack((np.arange(101),x,x*0,x*0+.07))
    assert abs(settled(a,0,offset)[1]-.07)<1e-6
    assert settled(a,.02,offset) is None
    a[10,2]=.16
    assert settled(a,0,offset) is None
    a[10,0]+=1
    try:
        settled(a,0,offset)
    except ValueError:
        pass
    else:
        raise AssertionError("gap accepted")
    assert [i for i,_ in targets(0,1)]==[1,2,1]
    assert len(list(targets(0)))==257
    print("position scan checks passed")
