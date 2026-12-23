"""L8.1 offline timing and speed-loop comparison. Run from xdr-s."""
import itertools
from pathlib import Path
import subprocess
import numpy as np


def lag():
    for name in ('A5','A6','B5','B6'):
        a=np.load('build/V47L710/'+name+'.npy')
        assert np.all(np.diff(a[:,2])==1)
        sign=1 if name[-1]=='5' else -1
        x=np.unwrap(a[:,3])*sign
        v=a[:,4]*sign
        for n in (2,4):
            diff=(x[2*n:]-x[:-2*n])*500/n
            u=diff[600:2200]
            errors=[np.sqrt(np.mean((u-v[600+n+k:2200+n+k])**2)) for k in range(-10,12)]
            print(name,n*2,'ms window, lag ms',np.argmin(errors)-10,
                  'raw/aligned RMS, reverse below -0.2',np.round([errors[10],min(errors),np.mean(u<-.2)],3))


def run(extra=False):
    model=np.load('build/l710.npz')
    terms=[(int(n),round(180*c.real)/1000,round(-180*c.imag)/1000)
           for n,c in zip(model['orders'],model['relative'])]
    params=[(.15,.3),(.2,.5),(.25,1),(.3,2),(.3,4)]
    if extra: params=[(.25,1),(.25,2),(.25,4),(.3,4)]
    payload=str(len(terms))+'\n'+''.join(f'{n} {a} {b}\n' for n,a,b in terms)
    for (kp,ki),g,c,d,s,x,interval in itertools.product(params,[1000,1500,2000],[0,2.3,3.5],
            [.05,.15],[2,-2],[.895,2.005],[4,10]):
        payload+=f'{kp} {ki} {g} {c} {d} {s} {x} {interval}\n'
    for omega in ((750,) if extra else (300,500,750,1000)):
        path=Path('build/v48_pi.csv' if extra else f'build/v48_{omega}.csv')
        with path.open('w') as f:
            subprocess.run([f'build/v48_{omega}.exe'],input=payload,text=True,stdout=f,check=True)
        a=np.genfromtxt(path,names=True,delimiter=',').reshape(len(params),-1)
        assert np.isfinite(a.view(float)).all()
        for p,r in zip(params,a):
            disturbed=r[r['scale']>0]
            smooth=r[r['scale']==0]
            print(omega,p,'risk',sum(r['peak']>=150/14),'metrics',np.round([
                np.median(disturbed['rmse']),np.median(disturbed['reverse']),max(r['peak']),max(r['imax']),
                np.median(r['noise']),np.median(smooth['load_peak']),np.median(smooth['load_tail'])],3))


if __name__=='__main__':
    lag()
    run()
    run(True)
