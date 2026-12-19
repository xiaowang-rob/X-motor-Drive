"""V5 repeatable offline checks. Python + numpy + native GCC, no device calls."""
import sys
import csv
import hashlib
import itertools
import json
from pathlib import Path
import re
import subprocess
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
OUT = ROOT / "build/V5"
OUT.mkdir(parents=True, exist_ok=True)


def build():
    # Native host executable, never arm-none-eabi. No USB or SWD access.
    src = sorted(p for p in (ROOT/'MOTOR_DRIVE/motor').glob('*/*.c') if p.parent.name!='tests')
    args = ['gcc','-std=c11','-O2','-Wall','-Wextra','-Werror','-DMATH_BACKEND=MATH_BACKEND_LIBM',
            '-DV5_SCAN','-I','BSP/math','-I','BSP/mcu','-I','MOTOR_DRIVE/abs','-I','MOTOR_DRIVE/protocol',
            '-I','MOTOR_DRIVE/motor','-I','MOTOR_DRIVE/utils','MOTOR_DRIVE/motor/mc_motor.c',
            'MOTOR_DRIVE/utils/tune_common.c',*src]
    for name,file in [('bench', HERE/'bench.c'),('scan',HERE.parent/'test_current_loop.c'),
                      ('motor',HERE.parent/'test_motor.c')]:
        exe = OUT/(name+'.exe')
        subprocess.run([*args,file,'-lm','-o',exe],cwd=ROOT,check=True)
        if name!='bench':
            with (OUT/(name+'.log')).open('w') as f:
                subprocess.run([exe],stdout=f,check=True,cwd=OUT)


def write(name, header, rows):
    with (OUT/name).open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header.split())
        w.writerows(rows)


def scan():
    rows=[]
    log=(OUT/'scan.log').read_text().splitlines()
    for j,line in enumerate(log):
        if line.startswith("scan "):
            values=dict(re.findall(r'([A-Za-z0-9]+)=([0-9.]+)',log[j-1]))
            pm,bw,settle,rise=(float(values[k]) for k in ('PM','BW','settle','t90'))
            rows.append([*map(float,line.split()[1:]),pm,bw,settle,rise])
    write('scan.csv','R L_uH bus coef peak_A skip_peak_A PM_deg BW_Hz settle_us T90_us',rows)
    a=np.array(rows)
    assert a.shape==(128,10) and np.isfinite(a).all()
    print('scan cases',len(a),'phase margin minimum',a[:,6].min())
    print('peak >1.10', (a[:,4:6]>1.10).sum(0))
    return a

def steps():
    a=np.genfromtxt(HERE/'steps.csv',delimiter=',',names=True,dtype=None,encoding='utf8')
    runs=[a[a['run']==k] for k in np.unique(a['run'])]
    assert len(runs)==20
    for x in runs:
        assert np.array_equal(x['k'],np.arange(-1,160)) and np.all((x['bus']>15)&(x['bus']<17))
    return runs


def predict(runs, models, replay=False, noise=0, extra_ns=0):
    lines=[]
    for cap,knee,power in models:
        for x in runs:
            p=x[0]
            args=[int(replay),p['R'],p['L'],p['coef'],p['target'],x['bus'].mean(),cap,knee,power,noise]
            args+=[p["iq"] if replay else 0,p["uq"] if replay else 0,extra_ns]
            if replay:
                args.extend(x["raw_q"][1:])
            lines.append(' '.join(map(str,args)))
    data=subprocess.run([OUT/'bench.exe'],input='\n'.join(lines)+'\n',capture_output=True,
                        text=True,check=True).stdout
    y=np.fromstring(data,sep=' ').reshape(len(models),len(runs),160,2)
    assert np.isfinite(y).all()
    return y


def fit(runs):
    train=[x for x in runs if x[0]['split']=='fit']
    assert len(train)==6
    truth=np.array([x['iq'][1:81] for x in train])
    grid=list(itertools.product(np.arange(16,26)*.01,np.arange(10,25)*.05,np.arange(4,12)*.2))
    best=(np.inf,None)
    for i in range(0,len(grid),40):
        chunk=grid[i:i+40]
        err=predict(train,chunk)[:,:,:80,0]-truth
        rms=np.sqrt(np.mean(err**2,axis=(1,2)))
        k=rms.argmin()
        if rms[k]<best[0]:
            best=rms[k],chunk[k]
    print("training rms",best[0])
    return best[1]


def flux():
    # Independent speed-plateau validation. Fit upper three plateaus on first pair.
    data=np.genfromtxt(HERE/'flux.csv',names=True,delimiter=',',dtype=None,encoding='utf8')
    assert data.shape==(72,)
    train=np.concatenate([data[data['run']==s][3:] for s in ('forward','reverse')])
    slope,bias=np.polyfit(train['speed_e'],train['voltage'],1)
    rows=[]
    for k in np.unique(data['run']):
        x=data[data['run']==k]
        assert len(x)==12 and np.all(np.diff(x['speed_e'].reshape(4,3).mean(1))>0)
        residual=(x['voltage']-bias-x['speed_e']*slope)*1000
        rows.append([k,'fit' if k in ('forward','reverse') else 'test',
                     np.sqrt(np.mean(residual[:3]**2)),np.sqrt(np.mean(residual[3:]**2))])
    write('flux_validation.csv','run split low_mV upper_mV',rows)
    print('flux slope Wb',slope)
    return slope,bias,rows


def t90(y,target):
    hits=np.flatnonzero(y[:80]/target>=.9)
    return hits[0]*50 if hits.size else None


def evaluate(runs,model):
    actual=np.stack([np.column_stack((x['iq'],x['uq']))[1:] for x in runs])
    replay=predict(runs,[model],True)[0]
    residue=abs(replay-actual).max(axis=(0,1))
    print('replay max A,V',residue)
    ideal,net=predict(runs,[(0,1,1),model])[:,:,:,0]
    stress=predict(runs,[model],noise=.1)[0,:,:,0]
    sensitivity=[]
    for ns in [-50,50]:
        perturbed=predict(runs,[model],extra_ns=ns)[0,:,:,0]
        for x,base,test in zip(runs,net,perturbed):
            sensitivity.append([x[0]['run'],ns,np.sqrt(np.mean((test-base)**2))*1000,
                                np.max(test[:80]/x[0]['target'])])
    write('sensitivity.csv','run extra_ns delta_rms_mA peak_ratio',sensitivity)
    rows=[]
    wave=[]
    for x,m,b,y,z in zip(runs,actual[:,:,0],ideal,net,stress):
        key,split=x[0]['run'],x[0]['split']
        t=x[0]['target']
        def rmse(e): return np.sqrt(np.mean(e**2))*1000
        rows.append([key,split,t,rmse(b[:80]-m[:80]),rmse(y[:80]-m[:80]),rmse(y[80:]-m[80:]),
                     t90(m,t),t90(y,t),rmse(z-y),max(y[:80]/t),max(m[:80]/t)])
        wave.extend([key,i*50,*v] for i,v in enumerate(zip(m,b,y,z)))
    write('metrics.csv','run split target ideal_mA model_mA release_mA actual90_us model90_us noise_delta_mA model_peak_ratio actual_peak_ratio',rows)
    write('waves.csv','run us measured ideal model noise',wave)
    for s in ['fit','gain','other']:
        group=[r for r in rows if r[1]==s]
        print(s,np.mean([r[3:6] for r in group],axis=0))
    return rows,actual[:,:,0],ideal,net,residue

def plot(rows,actual,ideal,net):
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="1080" height="810" font-family="Segoe UI, sans-serif" font-size="14" fill="#183445">',
         '<rect width="100%" height="100%" fill="#f7f9fc"/>',
         '<text x="40" y="38" font-size="23">V5   /   Locked rotor · held-out steps</text>']
    colors=['#9ba7b6','#00817c','#bd5022']
    for j,title in enumerate(['Ideal RL','Fitted model','Measured']):
        svg.append(f'<text x="{610+145*j}" y="38" fill="{colors[j]}">{title}</text>')
    # Fixed selection across sets, including small-current timing misses.
    for n,key in enumerate(['V462_step00','V462_step08','V465B_step03','V465B_step12']):
        i=next(j for j,row in enumerate(rows) if row[0]==key)
        target=rows[i][2]
        x,y=82+520*(n%2),122+355*(n//2)
        svg.append(f'<text x="{x}" y="{y-31}" font-size="17">{key}   /   {target:+.2f} A</text>')
        for t in [0,2,4,6,8]:
            u=x+55*t
            svg.append(f'<path d="M{u} {y}v234" stroke="#dde4ed"/><text x="{u}" y="{y+256}" text-anchor="middle">{t}</text>')
        for frac in [-.25,0,.5,1,1.25]:
            v=y+195-156*frac
            svg.append(f'<path d="M{x} {v}h440" stroke="#d5dee9"/><text x="{x-10}" y="{v+4}" text-anchor="end">{frac*100:g}%</text>')
        for color,values in zip(colors,[ideal[i],net[i],actual[i]]):
            points=' '.join(f'{x+2.75*j:.1f},{y+195-156*v/target:.2f}' for j,v in enumerate(values))
            svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2"/>')
    svg.append('<text x="540" y="788" text-anchor="middle">Time (ms) · Iq / signed step amplitude · zero command at 4 ms</text></svg>')
    (OUT/'steps.svg').write_text(''.join(svg),encoding='utf8')


def main():
    if not __debug__:
        raise RuntimeError('Run without -O to keep numerical checks enabled')
    hashes=json.loads((HERE/'hashes.json').read_text())
    for name,digest in hashes.items():
        content=(HERE/name).read_bytes().replace(b'\r\n',b'\n')
        assert hashlib.sha256(content).hexdigest()==digest, name
    build()
    matrix=scan()
    runs=steps()
    locked=(.21,.70,1.6)
    fitted=fit(runs)
    metrics,actual,ideal,net,residue=evaluate(runs,locked)
    plot(metrics,actual,ideal,net)
    slope,bias,tests=flux()
    cases=[r for r in metrics if r[1]!='fit']
    rms=np.mean([r[4] for r in cases])
    reference=np.mean([r[3] for r in cases])
    off=np.mean([r[5] for r in cases])
    missing=[r[0] for r in cases if r[7] is None]
    tmax=max(abs(r[6]-r[7]) for r in cases if r[7] is not None)
    peak=max(100*(r[10]-r[9]) for r in cases)
    pwm95=np.percentile(np.abs(np.concatenate([x['pwm_q']-x['uq']-x['comp_q'] for x in runs])),95)
    print('holdout',rms,reference,off,'missing',missing,'tmax',tmax,'peak difference pp',peak)
    checks={
        'fixture_split': len(cases)==14 and len([r for r in cases if r[1]=='other'])==8,
        'firmware_replay': max(residue)<1e-5 and pwm95<.0025,
        'frozen_fit': np.allclose(fitted,locked,atol=1e-6),
        'holdout': rms<55 and off<60 and rms<reference*.3 and max(r[4] for r in cases)<125,
        'timing_regression': set(missing)<= {'V465B_step12','V465B_step15'} and tmax<=1550,
        'peak_regression': peak<19,
        'linear_grid': matrix[:,6].min()>=45 and matrix[:,4:6].max()<=1.10,
        'flux_upper': max(row[3] for row in tests if row[1]=='test')<1.0,
    }
    result=dict(regression={k:bool(v) for k,v in checks.items()},
                application=dict(all_reach_90=not missing,peak_within_5pp=bool(
                    max(abs(r[10]-r[9]) for r in cases)<=.05)),
                flux_Wb=slope,flux_intercept_V=bias,model_mA=rms,ideal_mA=reference,
                release_mA=off,missing=missing,worst_t90_us=int(tmax),
                worst_peak_underestimate_pp=peak,pwm_p95_mV=pwm95*1000,
                replay_max_A_V=residue.tolist(),noise_rms_mA=float(np.mean([r[8] for r in cases])))
    (OUT/'result.json').write_text(json.dumps(result,indent=2), encoding='utf8')
    if not all(checks.values()):
        raise SystemExit('Regression failure: '+str(checks))
    print('Regression passed. Application limits:',result['application'])
    if '--strict' in sys.argv and not all(result['application'].values()):
        raise SystemExit('Model accuracy not qualified')


if __name__=='__main__':
    main()
