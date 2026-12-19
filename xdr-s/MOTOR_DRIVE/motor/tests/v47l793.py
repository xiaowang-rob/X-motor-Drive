"""Offline L7.9.3 replay. Build v47l791.c, run from xdr-s."""
from itertools import product
from pathlib import Path
import subprocess
import numpy as np

root=Path('build/V47L79')
def measured(name):
    a=np.load(root/(name+'.npy'))
    assert np.all(np.diff(a[:,0])==1)
    a[:,1]-=np.median(a[:200,1])
    return a[-850:,1:]

def metrics(a):
    b=a[-600:]
    x=np.arange(len(b))
    trend=np.column_stack((x,np.ones(len(x))))
    z=b-trend@np.linalg.lstsq(trend,b,rcond=None)[0]
    ft=np.fft.rfft(z*np.hanning(len(z))[:,None],4096,axis=0)*4/len(z)
    i=20+abs(ft[20:,0]).argmax()
    return np.array([np.degrees(b[-100:,0].mean()),b[-100:,2].mean(),i*1000/4096,
                     np.degrees(abs(ft[i,0])),abs(ft[i,2]),abs(a[:,1]).max()])

def run(inputs):
    return subprocess.run(['build/v47l791.exe','fine','extended'],input=inputs,
                          text=True,capture_output=True,check=True).stdout.splitlines()

def line(m,p,trace):
    g,h,d,a,interval,delay,lag=m
    kp,ki,kd,c,vp,vi=p
    return ' '.join(map(str,(g,h,d,a,kp,ki,kd,interval,delay,c,trace,.38,lag,vp,vi)))+'\n'

def main():
    target=np.array([metrics(measured(k)) for k in ('fine','probe')])
    print('measured',target)
    profiles=[(36,240,.45,0,0,0),(12,0,.18,0,0,0)]
    models=list(product([200,500,1000,1500,2000,2500,3000,4000],[12,24,36],[0,.04,.12],
                        [36,46,56],[(1,0),(4,2),(10,5),(20,10)],[.25,.5,1,1.5]))
    models=[(g,h,d,k/h,*timing,lag) for g,h,d,k,timing,lag in models]
    results=[]
    for start in range(0,len(models),80):
        batch=models[start:start+80]
        lines=run(''.join(line(m,p,i+1) for m in batch for i,p in enumerate(profiles)))
        assert len(lines)==len(batch)*2
        for m,f,b in zip(batch,lines[::2],lines[1::2]):
            pair=[np.fromstring(s[:-3],sep=' ').reshape(-1,3) for s in (f,b)]
            if min(map(len,pair))<850: continue
            r=np.array([metrics(a) for a in pair])
            e=(r-target)/[[.1,.08,10,.06,.12,.35],[.1,.08,25,.025,.05,.35]]
            results.append([np.linalg.norm(e),*m,*r.flatten()])
    data=np.array(sorted(results))
    np.savetxt(root/'fit.csv',data,delimiter=',')
    print('closest',data[:2].round(3))

if __name__=='__main__':
    main()

def compare():
    top=np.loadtxt(root/'fit.csv',delimiter=',')[:32,1:8]
    models=[(int(g),int(h),d,a,int(i),int(t),lag) for g,h,d,a,i,t,lag in top]
    profiles=[(36,240,.45,0,0,0),(36,240,.18,0,0,0),(24,240,.12,0,0,0),
              (12,240,0,0,0,0),(12,240,.12,0,0,0),(16,320,.15,0,0,0),
              (16,480,.12,0,0,0),(24,480,.15,0,0,0),
              (30,0,0,1,.15,2),(60,0,0,1,.1,8),(80,0,0,1,.1,8)]
    for p in profiles:
        r=np.array([np.fromstring(s,sep=',') for s in run(''.join(line(m,p,0) for m in models))])
        print(p,sum((r[:,14]==3)&(r[:,15]==1)),sum(r[:,15]==-1),r[:,[16,19,20,21]].max(axis=0).round(3))
