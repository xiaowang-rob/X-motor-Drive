"""Offline bidirectional calibration. Truth is used only for scoring held-out runs."""
import csv
from v47l4_compare import cases, np, root, run, zero


def estimate(data, sign):
    phase, _, _, demand, _ = data.T
    x = sign*np.unwrap(phase)
    if abs(demand).max() >= 1.999 or x[-1]-x[0] < 6*np.pi:
        return None
    # Bin each of the last three turns separately, in absolute encoder coordinates.
    turn = np.floor((x[-1]-x)/(2*np.pi)).astype(int)
    bins = np.rint(phase*512/(2*np.pi)).astype(int)%512
    maps = []
    for i in range(3):
        mask = turn == i
        count = np.bincount(bins[mask], minlength=512)
        if not count.all():
            return None
        z = np.bincount(bins[mask],weights=demand[mask])/count
        maps.append(z-z.mean())
    z = np.median(maps, axis=0)
    z = (np.roll(z,1)+2*z+np.roll(z,-1))/4
    return z-z.mean()


def measure(params, speed, table):
    _,v,fb,q,iq = run(params,speed,table,6).T
    return v.std(),fb.std(),np.sqrt(np.mean(iq**2)),abs(q).max()


def validate(params, base, table):
    # Only feedback, current and demand are observable for this check.
    for speed in (4,-4):
        _,ref,amps,_ = base[speed]
        _,fb,rms,peak = measure(params,speed,table)
        if ref < .03 or fb > .9*ref or rms > 1.05*amps or peak >= 1.99:
            return False
    return True


def sweep(w):
    targets = (5.36,-5.36,10.72)
    for name,fault in cases.items():
        for gain in (100,500,2000):
            for drag in (.005,.02):
                for bits,lag,stride in [(14,1,1),(12,10,4)]:
                    p=(gain,drag,*fault,bits,lag,stride)
                    base={v:measure(p,v,zero) for v in (*targets,4,-4)}
                    for speed in (2,3):
                        f,b=[estimate(run(p,s,zero,14),np.sign(s)) for s in (speed,-speed)]
                        dual=None if f is None or b is None else (f+b)/2
                        for method,z in [('single',f),('dual',dual)]:
                            table=zero if z is None else np.clip(z,-.2,.2)
                            accepted=z is not None and validate(p,base,table)
                            for v in targets:
                                orig,feedback,amps,_=base[v]
                                actual,fb,rms,_=measure(p,v,table) if z is not None else base[v]
                                w.writerow([name,gain,drag,bits,speed,method,v,int(z is not None),
                                            int(accepted),orig,actual,feedback,fb,amps,rms])


if __name__=='__main__':
    with (root/'v47l5.csv').open('w',newline='') as file:
        w=csv.writer(file)
        w.writerow('case gain drag bits cal method target valid accepted base actual fb0 fb a0 a'.split())
        sweep(w)
