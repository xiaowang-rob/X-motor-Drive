"""Run from xdr-s after compiling v47l791.c to build/v47l791.exe."""
from itertools import product
from pathlib import Path
import subprocess
import numpy as np


def run(name,models,params):
    path=Path('build/l791'+name+'.csv')
    lines=[' '.join(map(str,(*m,*p)))+'\n' for m,p in product(models,params)]
    with path.open('w') as stream:
        subprocess.run(['build/v47l791.exe']+(['fine'] if name=='fine' else []),input=''.join(lines),stdout=stream,text=True,check=True)
    rows=np.genfromtxt(path,names=True,delimiter=',')
    assert np.isfinite(rows.view(float)).all() and max(rows['peak'])<=2
    return rows


def main():
    grid=product([100,200,500,1000,2000],[12,24,36,48],np.arange(9)/20,
                 [0,.25,.5,.75,1,1.25,1.5,1.75,2,2.5,3,4])
    a=run('grid',grid,[(12,0,.18)])
    data=np.load('build/V47L79/probe.npy')
    assert np.all(np.diff(data[:,0])==1)
    pos=np.rad2deg(data[-100:,1].mean()-np.median(data[:200,1]))
    iq=data[-100:,3].mean()
    # Peak command is only a proxy for measured peak Iq.
    b=a[(a['step']==1)&(abs(a['pos']-pos)<.07)&(abs(a['iq']-iq)<.025)
        &(abs(a['vmax']-abs(data[:,2]).max())<.15)&(abs(a['peak']-abs(data[:,3]).max())<.055)]
    models=[(int(r['gain']),int(r['h']),r['drag'],r['amp']) for r in b]
    print('matched',len(models))
    params=list(product([12,24,36],[0,60,120,240,480],[.18,.45]))
    for name in ['pid','fine']:
        print(name)
        report(run(name,models,params),params)

def report(rows,params):
    print('kp ki kd | pass by step | trips | peak A | max overshoot deg | max speed | max hold drift A on accepted steps')
    for kp,ki,kd in params:
        r=rows[(rows['kp']==kp)&(rows['ki']==ki)&(rows['kd']==kd)]
        valid=r[(r['ok']==1)&(r['vmax']*14<150)]
        counts=[int(sum(valid['step']==j)) for j in (1,2,3)]
        print(kp,ki,kd,counts,int(sum(r['ok']==-1)), *[round(max(r[k]),3) for k in ('peak','over','vmax')],
              round(max(abs(valid['drift']),default=0),3))

if __name__=='__main__':
    main()
