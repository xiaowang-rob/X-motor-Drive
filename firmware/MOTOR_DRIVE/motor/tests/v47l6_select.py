"""Build v47l4_plant.c with -DL6 into build/v47l6.dll. Offline calibration only."""
import ctypes as ct
import csv
from concurrent.futures import ThreadPoolExecutor
from v47l4_compare import sim, cases, root, run, zero, np
from v47l5_bidirectional import estimate

plant = ct.CDLL(str((root/'v47l6.dll').resolve())).simulate
plant.argtypes, plant.restype = sim.argtypes, None


def sparse(z):
    f = np.fft.rfft(z)
    idx = 1 + np.argsort(-abs(f[1:65]))[:4]
    # Reconstruct with float32 coefficients and quantize the runtime table to mA.
    out = np.fft.irfft(np.where(np.isin(np.arange(len(f)), idx), f, 0).astype(np.complex64))
    return np.round(np.clip(out,-.2,.2),3).astype(float)


def trial(key):
    name,gain,drag,bits = key
    p = (gain,drag,*cases[name],bits,*((1,1) if bits==14 else (10,4)))
    def measure(speed,z):
        _,v,fb,q,amps = run(p,speed,z,6,plant).T
        return v.std(),fb.std(),np.mean(amps**2)**.5,abs(q).max()
    held = (5.36,-5.36,10.72,-10.72,20.)
    base = {v:measure(v,zero) for v in (4,-4,*held)}
    rows = []
    for speed in (2,1,3):
        f,b = [estimate(run(p,v,zero,4+int(np.ceil(20/speed)),plant),np.sign(v))
               for v in (speed,-speed)]
        valid = f is not None and b is not None
        z = (f+b)/2 if valid else zero
        for mode,table in [('lut',np.clip(z,-.2,.2)),('fft',sparse(z))]:
            score = 0.
            if valid:
                for v in (4,-4):
                    _,ref,rms,_ = base[v]
                    _,feedback,current,peak = measure(v,table)
                    if ref<.03 or feedback>.9*ref or current>1.05*rms or peak>=1.99:
                        break
                    score = max(score,feedback/ref)
                else:
                    for v in held:
                        orig=base[v]
                        new=measure(v,table)
                        rows.append([*key,mode,speed,score,v,orig[0],new[0],orig[2],new[2]])
                    continue
            for v in held:
                orig=base[v]
                rows.append([*key,mode,speed,1.,v,orig[0],orig[0],orig[2],orig[2]])
    return rows


if __name__=='__main__':
    keys = [(n,g,d,b) for n in cases for g in (100,500,2000)
            for d in (.005,.02) for b in (14,12)]
    with ThreadPoolExecutor(4) as pool, (root/'v47l6.csv').open('w',newline='') as out:
        w = csv.writer(out)
        w.writerow('case gain drag bits mode cal score target base actual iq0 iq'.split())
        for rows in pool.map(trial,keys):
            w.writerows(rows)
