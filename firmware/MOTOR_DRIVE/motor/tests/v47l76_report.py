"""Run from xdr-s with v47l74_scan.c built as build/v47l76.exe."""
import subprocess
from pathlib import Path
import numpy as np
from v47l75_report import learn

def run(mode, lines):
    path = Path('build/l76'+mode+'.csv')
    with path.open('w') as out:
        subprocess.run(['build/v47l76.exe',mode],input=''.join(lines),
                       text=True,stdout=out,check=True)
    return np.genfromtxt(path,names=True,delimiter=',')

def main():
    rng = np.random.default_rng(476)
    cases = []
    for gain in [100,500,2000]*4:
        values = [gain,rng.uniform(.035,.065),rng.choice([0,.006]),
                  *rng.choice(np.arange(5,46),2,replace=False),
                  *rng.uniform(0,6.28,2),rng.uniform(.3,.65)]
        cases.append(' '.join(map(str,values))+'\n')
    scans = run('random',cases).reshape(len(cases),2,256)
    trials = []
    for case,(a,b) in zip(cases,scans):
        reason,model = learn(a,b)
        if model is None:
            print('skip',reason,case)
            continue
        h,c = model
        terms = ' '.join(f'{i} {s} {co}' for i,(s,co) in zip(h,c.reshape(-1,2)))
        trials.append(f'{case.strip()} {len(h)} {terms}\n')
    Path('build/l76models.txt').write_text(''.join(trials))
    data = run('speed',trials).reshape(len(trials),2,2,4,3)
    assert np.isfinite(data.view(float)).all() and np.all(data['sign']==[-1,0,1])
    stable = ((data['minimum']>0) & (abs(data['mean']/data['speed']-1)<.05)
              & (data['std']<.2*abs(data['speed'])))
    print('accepted',len(trials),'columns inverted / off / on')
    for i in range(4):
        r = data[:,:,:,i].reshape(-1,3)
        print(.25*2**i,'stable',stable[:,:,:,i].sum(axis=(0,1,2)),
              'median speed std',np.median(r['std'],axis=0).round(4),
              'iq mA',np.round(np.median(r['iqstd'],axis=0)*1000,2),
              'improved',sum(r['std'][:,2]<r['std'][:,1]))
    floor = np.where(stable,abs(data['speed']),np.inf).min(axis=3)
    print('floor improved/worse', (floor[...,2]<floor[...,1]).sum(),
          (floor[...,2]>floor[...,1]).sum())
    print('lost',np.sum(stable[...,1]&~stable[...,2]))
    print('by drag',stable.sum(axis=(0,2,3)),'by direction',stable.sum(axis=(0,1,3)))

if __name__=='__main__':
    main()
