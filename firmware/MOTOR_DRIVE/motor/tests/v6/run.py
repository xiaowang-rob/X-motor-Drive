"""Host-only V6 screening. No target access. Requires native GCC and NumPy."""
from pathlib import Path
import csv
import importlib.util
import subprocess
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
OUT=ROOT/'build/V6'
OUT.mkdir(parents=True,exist_ok=True)
HEADERS={
    'step':'profile R L_uH R_factor L_factor skip peak_A t90_us settle_us',
    'recover':'profile sign reverse ramp clipped clip_ticks overshoot_A slew_A_per_tick cross_us settle_us',
    'dq':'profile ff speed_e flux_factor L_factor ramp_error_A peak_d_A q_rmse_A tail_error_A',
}


def run():
    src=sorted(p for p in (ROOT/'MOTOR_DRIVE/motor').glob('*/*.c') if p.parent.name!='tests')
    exe=OUT/'loop.exe'
    args=['gcc','-std=c11','-O2','-Wall','-Wextra','-Werror','-DMATH_BACKEND=MATH_BACKEND_LIBM',
          '-I','BSP/math','-I','BSP/mcu','-I','MOTOR_DRIVE/abs','-I','MOTOR_DRIVE/protocol',
          '-I','MOTOR_DRIVE/motor','-I','MOTOR_DRIVE/utils','MOTOR_DRIVE/motor/mc_motor.c',
          'MOTOR_DRIVE/utils/tune_common.c',*src,HERE/'loop.c','-lm','-o',exe]
    subprocess.run(args,cwd=ROOT,check=True)
    rng=np.random.default_rng(5611)
    probes=[]
    for tolerance in (.10,.20):
        for _ in range(512):
            r,l=np.exp(rng.uniform(np.log([.05,4e-6]),np.log([.5,120e-6])))
            er,el=rng.uniform(1-tolerance,1+tolerance,2)
            probes.append(f"{r} {l} {er} {el} {rng.integers(1,21)}")
    result=subprocess.run([exe],input='\n'.join(probes)+'\n',capture_output=True,text=True)
    if result.returncode:
        raise RuntimeError(result.stderr+result.stdout[-300:])
    tables={k:[] for k in HEADERS}
    for row in csv.reader(result.stdout.splitlines()):
        tables[row[0]].append(list(map(float,row[1:])))
    for key,rows in tables.items():
        with (OUT/(key+'.csv')).open('w',newline='') as f:
            w=csv.writer(f)
            w.writerow(HEADERS[key].split())
            w.writerows(rows)
    # Compile the same frozen V5 plant twice, changing only the PI tuning flag.
    spec=importlib.util.spec_from_file_location('v5',HERE.parent/'v5/run.py')
    v5=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(v5)
    v5.OUT=OUT
    runs=v5.steps()
    base=args[:args.index(HERE/'loop.c')]
    summary=[]
    for discrete in (0,1):
        flags=['-DXDR_DISCRETE_PI=1'] if discrete else []
        subprocess.run([*base,*flags,HERE.parent/'v5/bench.c','-lm','-o',OUT/'bench.exe'],
                       cwd=ROOT,check=True)
        for coef in ((.50,.44,.40) if discrete else (.50,.44)):
            for x in runs:
                x['coef']=coef
            for noise in (0,.1):
                y=v5.predict(runs,[(.21,.7,1.6)],noise=noise)[0,:,:,0]
                for x,z in zip(runs,y):
                    target=x['target'][0]
                    summary.append([discrete,coef,noise,x['run'][0],target,
                                    v5.t90(z,target),max(z[:80]/target),
                                    np.mean(abs(z[60:80]-target)),np.mean(abs(z[140:]))])
    # Keep the V5 model's known misses visible. Noise can cause early threshold hits.
    for flag in (0,1):
        nominal=[row for row in summary if row[:3]==[flag,.50,0]]
        assert len(nominal)==20 and sum(row[5] is None for row in nominal)<=2
        assert max(row[7] for row in nominal)<.11
    assert len(summary)==200
    assert all(np.isfinite(row[6:]).all() for row in summary)
    v5.write('nonlinear.csv','discrete coef noise run target t90_us peak_ratio tail_A off_A',summary)
    return {k:np.array(v) for k,v in tables.items()}

def summarize(t):
    a=t['step']
    assert a.shape==(37744,9) and t['recover'].shape==(112,10) and t['dq'].shape==(1134,9)
    rows=[]
    for p in range(7):
        cases=a[a[:,0]==p]
        assert len(cases)==5392
        # Per profile: stdin probes followed by the two C sweeps.
        r10,r20,grid,corners=np.split(cases,[512,1024,4048])
        assert np.allclose(abs(corners[:,3:5]-1),.2)
        assert np.max(abs(grid[:,3:5]-1))<.101
        for label,b in [('grid',grid),('corners20',corners),('random10',r10),('random20',r20)]:
            rows.append([p,label,len(b),np.max(b[:,6]),sum(b[:,6]>1.10),
                         np.median(b[:,7]),np.median(b[:,8]),np.max(b[:,8])])
    with (OUT/'summary.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow('profile set cases peak_A over10 median_t90_us median_settle_us max_settle_us'.split())
        w.writerows(rows)
    for row in rows:
        print(*row)
    for key,b in t.items():
        assert np.isfinite(b).all(),key
    assert all(row[4]==0 for row in rows if row[0] in (1,2,3,4,5,6) and row[1] in ('grid','random10'))
    assert all(row[4]==0 for row in rows if row[0] in (3,5,6) and row[1]=='random20')
    # Frozen regression limits, not a claim of universal 10% overshoot.
    bounds={4:(101,1.154),5:(48,1.118),6:(5,1.103)}
    for p,label,_,peak,count,*_ in rows:
        if label=='corners20' and p in bounds:
            assert count<=bounds[p][0] and peak<=bounds[p][1]
    assert max(t['recover'][:,-1])<=2000
    assert max(t['dq'][:,-1])<1e-4
    return rows


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError("Assertions required")
    summarize(run())

