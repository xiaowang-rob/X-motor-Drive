"""L7.7, run after v47l76_report.py with the host simulator compiled as v47l77.exe."""
from pathlib import Path
import numpy as np
import subprocess

def shift(line,degrees,scale):
    fields=line.split()
    for j in range(9,len(fields),3):
        h,s,c=map(float,fields[j:j+3])
        z=complex(s,c)*np.exp(1j*h*np.deg2rad(degrees))*scale
        fields[j+1:j+3]=[str(z.real),str(z.imag)]
    return ' '.join(fields)+'\n'

def run(mode,lines):
    path=Path('build/l77'+mode+'.csv')
    with path.open('w') as f:
        subprocess.run(['build/v47l77.exe',mode],input=''.join(lines),stdout=f,text=True,check=True)
    rows=np.genfromtxt(path,delimiter=',',names=True)
    assert np.isfinite(rows.view(float)).all()
    return rows

def steady(r):
    good=(r['minimum']>0)&(abs(r['mean']/r['speed']-1)<.05)&(r['std']<.2*abs(r['speed']))
    print('stable',good.sum(axis=0),'std',np.median(r['std'],axis=0).round(4),
          'Iq mA',np.round(np.median(r['iqstd'],axis=0)*1000,2))

if __name__=='__main__':
    models=Path('build/l76models.txt').read_text().splitlines(True)
    assert len(models)==12
    errors=[(.5,1),(2,1),(0,.75),(0,1.25)]
    b=run('bias',[shift(m,d,g) for d,g in errors for m in models]).reshape(len(errors),48)
    for e,r in zip(errors,b):
        print(e,end=' ')
        steady(r)
    a=run('weights',models).reshape(48,2,3)
    assert np.all(a['sign']==[0,1,2])
    for r in a.transpose(1,0,2):
        steady(r)
    t=run('transient',models).reshape(192,3)
    assert np.all(t['policy']==[0,1,2])
    for k in ['step','peak','stop']:
        print(k,'median',np.median(t[k],axis=0),'max',t[k].max(axis=0))
