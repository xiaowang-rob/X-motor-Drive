"""From xdr-s, load the host-only v47l4_plant DLL. No board access."""
import csv
import ctypes as ct
from pathlib import Path
import numpy as np

root = Path("build")
sim = ct.CDLL(str((root/"v47l4.dll").resolve())).simulate
arr = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
sim.argtypes = [ct.c_double]*6+[ct.c_int]*3+[ct.c_double,ct.c_int,arr,arr]
sim.restype = None
zero = np.zeros(512)
# cogging A, encoder error rad, kinetic friction A, sensor gain harmonic
cases = dict(clean=(0,0,0,0), cog=(.055,0,0,0), encoder=(0,.006,0,0),
             friction=(0,0,.09,0), current=(0,0,.09,.1),
             mixed=(.055,.006,.09,.1))


def run(params, speed, table, seconds, plant=sim):
    data = np.empty((seconds*2000,5))
    plant(*params,speed,len(data),table,data)
    assert np.isfinite(data).all()
    return data[4000:]


def learn(params, table):
    # Average PI corrections per measured angle. No access to truth or injected orders.
    a, _, _, q, _ = run(params,2.,table,10).T
    bins = np.rint(a*512/(2*np.pi)).astype(int)%512
    counts = np.bincount(bins,minlength=512)
    if counts.min()==0 or abs(q).max()>=1.999:
        raise ValueError("Incomplete calibration or saturation")
    z = np.bincount(bins,weights=q)/counts
    return (np.roll(z,1)+2*z+np.roll(z,-1))/4-z.mean()


def compare(writer):
    for name, fault in cases.items():
        for gain in (100,500,2000):
            for drag in (.005,.02):
                for bits,lag,stride in [(14,1,1),(12,10,4)]:
                    params=(gain,drag,*fault,bits,lag,stride)
                    lut=learn(params,zero)
                    spec=np.fft.rfft(lut)
                    top=np.argsort(-abs(spec[1:65]))[:2]+1
                    harmonic=np.fft.irfft(spec*np.isin(np.arange(len(spec)),top))
                    ilc=lut.copy()
                    for _ in range(3):
                        ilc=np.clip(ilc+.5*learn(params,ilc),-.2,.2)
                    for speed in (5.36,-5.36,10.72):
                        for mode,table in zip(('PI','LUT','FFT','ILC'),(zero,lut,harmonic,ilc)):
                            _,v,fb,q,iq=run(params,speed,table,6).T
                            writer.writerow([name,gain,drag,bits,speed,mode,*top,
                                v.std(),fb.std(),v.mean()-speed,np.sqrt(np.mean(iq**2)),
                                np.max(abs(q))])


if __name__=='__main__':
    with (root/'v47l4.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('case gain drag bits target mode n1 n2 true_std pll_std bias iq_rms pi_peak'.split())
        compare(w)
