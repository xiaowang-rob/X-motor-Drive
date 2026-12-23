"""Closed loop comparison of a bounded disturbance observer and PI only."""
from pathlib import Path
from itertools import product
import subprocess
import numpy as np

def compare():
    m=np.load('build/l710.npz')
    terms=[(int(h),round(180*z.real)/1000,round(-180*z.imag)/1000) for h,z in zip(m['orders'],m['relative'])]
    text=str(len(terms))+'\n'+''.join(f'{n} {a} {b}\n' for n,a,b in terms)
    cases=[(4,0),(4,60),(4,120),(4,240),(8,0),(16,0),(24,0),(32,0)]
    for (ki,bw),g,c,d,s,x,i in product(cases,[1000,1500,2000],[0,2.3,3.5],[.05,.15],[2,-2],[.895,2.005],[4,10]):
        text+=f'.25 {ki} {g} {c} {d} {s} {x} {i} {bw}\n'
    path=Path('build/v485.csv')
    with path.open('w') as f:
        subprocess.run(['build/v485.exe','compare'],input=text,text=True,stdout=f,check=True)
    a=np.genfromtxt(path,names=True,delimiter=',').reshape(len(cases),-1)
    assert np.isfinite(a.view(float)).all()
    for p,r in zip(cases,a):
        d=r[r['scale']>0]
        b=r[r['scale']==0]
        print(p,'RMSE, dIq, peak speed, Imax, load peak/tail/unload',np.round([
            np.median(d['rmse']),np.median(d['delta_rms']),max(r['peak']),max(r['imax']),
            np.median(b['load_peak']),np.median(b['load_tail']),np.median(b['unload'])],4))

if __name__=='__main__':
    compare()
