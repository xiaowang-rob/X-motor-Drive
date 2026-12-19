"""L9 short position trials. cascade 0 direct, 1 cascade PLL300, 2 cascade PLL750."""
from v47l793 import run,line,root
import numpy as np

models=[(int(g),int(h),d,a,int(i),int(t),lag)
        for g,h,d,a,i,t,lag in np.loadtxt(root/'fit.csv',delimiter=',')[:32,1:8]]
profiles=[(16,320,.15,0,0,0),(24,320,.12,0,0,0),(36,240,.45,0,0,0)]
profiles.extend((p,0,0,c,vp,vi) for c in (1,2) for vp in (.10,.25) for p in (30,60,100,150) for vi in (4,16))
for p in profiles:
    r=np.array([np.fromstring(s,sep=',') for s in run(''.join(line(m,p,0) for m in models))])
    ok=r[r[:,15]==1]
    print(p,'passed/trips',int(sum(ok[:,14]==3)),int(sum(r[:,15]==-1)),
          'ms/over/peak/vmax',round(np.median(ok[:,16])) if len(ok) else '-',r[:,[19,20,21]].max(axis=0).round(3))
import subprocess
for filt,acc in [(.35,20),(.5,20),(.65,20),(.5,1),(.5,.25)]:
    for kp,ki,kd in [(16,320,.15),(24,320,.12),(36,320,.18),(48,480,.2),(24,240,.26),(36,320,.30),(24,240,.10),(48,240,.10),(24,160,.10),(24,360,.10),(24,360,.06)]:
        values=''.join(line(m,(kp,ki,kd,0,0,0),0) for m in models)
        rows=subprocess.run(['build/v47l791.exe','fine','extended','hold',f'{filt},{acc}'],input=values,text=True,capture_output=True,check=True).stdout.splitlines()
        r=np.array([np.fromstring(s,sep=',') for s in rows])
        if (kp,ki,kd)==(24,360,.10) and filt==.5 and acc in (1,.25):
            starts=np.flatnonzero(r[:,14]==1)
            assert len(starts)==len(models)
            runs=np.split(r,starts[1:])
            gaps=[abs(t[0,18]-t[2,18]) for t in runs if len(t)==3 and np.all(t[:,15]==1)]
            print("acc, completed, |hold difference| A min/median/max",acc,len(gaps),
                  np.percentile(gaps,[0,50,100]).round(4) if gaps else "-")
        print(filt,acc,kp,ki,kd,int(sum((r[:,14]==3)&(r[:,15]==1))),r[:,[19,20,21]].max(axis=0).round(3))
