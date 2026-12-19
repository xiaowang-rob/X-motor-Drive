"""Offline E3 screening at locked rotor. Run after V37/fixed1 and V38/E3D captures."""
import csv
import itertools
import struct
import numpy as np
from v38_replay import build, data, kp, ki, alpha, R, L, dt, amps, volts, simulate, t90

dest = build / "V38/screen"
dest.mkdir(exist_ok=True)
targets = np.array([.25,-.25,.5,-.5,1,-1,2,-2])
keys = "id_ref iq_ref id iq ud uq theta_e velocity vbus iu iv iw sampled_u sampled_v sampled_w arr preload_u preload_v preload_w sampled_sector".split()


def capture(j):
    from v38_replay import trace
    f = build / f"V38/E3D/{302+j*4}.bin"
    rows = list(struct.iter_unpack("<12f8H", f.read_bytes()))
    on = next(i for i,r in enumerate(rows) if r[1])
    assert len(rows)==200 and rows[on][1]==targets[j]
    return trace([dict(zip(keys,r),t_us=(i-on)*50) for i,r in enumerate(rows)])


def save(name, rows):
    with (dest/name).open("w",newline="") as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


# No V38 fitting for prediction or feedforward. Round 3 and D are held out.
dsets = [[data[r,a] for a in targets] for r in (1,2,3)] + [[capture(j) for j in range(8)]]
report = []
for group in (2,3):
    for a,(iq,u,c,res) in zip(targets,dsets[group]):
        pred = simulate(a,c,True)
        assert np.all(np.sqrt(np.mean(res**2,axis=1)) < [.001,.0001,.003])
        report.append(dict(group=["V37R3","V38D"][group-2],A=a,T90_us=t90(iq,a),
                           model_us=t90(pred,a),MAE_mA=1000*np.mean(abs(iq-pred)),
                           tail_A=iq[-30:].mean(),tail_V=u[-30:].mean(),
                           E3_V=c.mean(),residual_V=(u-c)[-30:].mean()))
    print(report[-1]["group"],"holdout MAE mA",np.mean([r["MAE_mA"] for r in report[-8:]]))
save("holdout.csv",report)

# Small-signal loop, same half-carrier latch and stale feedback as test_current_loop.c.
# Noise is actual plant current induced by unit white measurement noise.
def margins(options):
    f = np.arange(1,10000,2)
    z = np.exp(-2j*np.pi*f*dt)
    result = []
    for pg,ig,b in options:
        ctl = pg + ig*dt*z/(1-z)
        fb = b*z/(1-(1-b)*z)
        checks = []
        for r,l in itertools.product([.089,.103],[8.9e-6,9.3e-6]):
            a = np.exp(-r*dt/(2*l))
            plant = (1-a)/r*z*(1+a*z)/(1-a*a*z)
            loop = ctl*plant*fb
            crossing = np.flatnonzero(abs(loop)<=1)[0]
            phase = 180 + np.degrees(np.unwrap(np.angle(loop))[crossing])
            checks.append((phase, np.sqrt(np.mean(abs(loop/(1+loop))**2)),f[crossing]))
        pm,noise,hz = np.array(checks).T
        result.append((pm.min(),noise.max(),hz.max()))
    return np.array(result)


# Each row represents one controller. Columns are signed E3 operating points.
# Exact RL half-interval transitions with piecewise bridge loss substeps.
def run(opts,comp,curve,r,l,sub=8,skip=-1):
    pg,ig,b,ff,cap = opts.T[:,:,None]
    # Negative indices select a fraction of the V37 training residual after E3.
    # Limit low-amplitude injection; full residual need not apply at another angle.
    feed = np.where(ff>=0,ff*targets*R,-ff*residual)
    x = prev = filt = integral = applied = np.zeros((len(opts),8))
    feed = np.where(cap>0, np.sign(targets)*np.minimum(cap,ff*R*np.maximum(abs(targets)-.25,0)),feed)
    decay = np.exp(-r*dt/(2*sub*l))
    out = []
    for n in range(120):
        filt = np.where(n==skip,filt,filt+b*(prev-filt))
        out.append(filt)
        err = (targets if n<80 else 0)-filt
        command = pg*err+integral+(comp[:,n]+feed if n<80 else 0)
        command = np.where(n==skip,applied,command)
        integral = np.where(n==skip,integral,integral+ig*dt*err)
        prev = x
        for u in (applied,command):
            for _ in range(sub):
                loss = np.sign(x)*np.interp(abs(x),amps,curve-R*amps)
                x = decay*x+(1-decay)*(u-loss)/r
        applied = command
    return np.array(out).transpose(1,2,0)


def score(y):
    norm = y/targets[None,:,None]
    pulse = norm[:,:,:80]
    hits = np.lib.stride_tricks.sliding_window_view(pulse>=.9,5,axis=-1).all(-1)
    rise = np.where(hits.any(-1),hits.argmax(-1)*50,4000)
    return np.column_stack([rise[:,4:].max(1),rise[:,:4].max(1),
        100*np.maximum(0,pulse[:,4:].max((1,2))-1),
        100*np.maximum(0,pulse[:,:4].max((1,2))-1),
        1000*abs(y[:,:,:80]-targets[None,:,None]).mean((1,2)),
        1000*abs(y[:,:,100:]).max((1,2))])


base = (kp,ki,alpha)
grid = list(itertools.product(kp*np.array([.8,1,1.1,1.25,1.5,1.75,2]),
                              ki*np.array([.8,1,1.1,1.25,1.5,1.75,2]), [alpha,.65,.75]))
limits = margins(grid)
noise0 = limits[grid.index(base),1]
# Independent gain changes are simulation-only; firmware tuning cap remains unchanged.
residual = np.sign(targets)*np.interp(abs(targets),amps,[0,0]+[np.mean([np.sign(a)*(v[1]-v[2])[-30:].mean() for (r,a),v in data.items() if r<=2 and abs(a)==t]) for t in amps[2:]])
print("training residual V",residual)
fractions = [0,.25,.5,.75,1,-.25,-.5,-.625,-.75,-.875,-1]
patterns = [(k,0) for k in fractions]+list(itertools.product([1.25,1.5,1.75,2],[.10,.12,.14,.16]))
opts = np.array([(*g,k,cap) for g,(pm,noise,hz) in zip(grid,limits)
                 if pm>=45 and noise<=noise0*1.10 for k,cap in patterns])
print("options",len(opts),"baseline margin/noise/Hz",limits[grid.index(base)])
comp = [np.stack([v[2] for v in group]) for group in dsets[2:]]
# Stress envelope only: D tail is not a steady-state identification.
curves = [np.array(volts)]
for sign in [0,1]:
    curves.append(np.array([0]+[abs(v[1][-30:].mean()) for v in dsets[-1][sign::2]]))
scores = []
for c,curve in [(comp[0],curves[0]),(comp[1],curves[0]),(comp[1],curves[1]),(comp[1],curves[2])]:
    for r,l in itertools.product([.089,.103],[8.9e-6,9.3e-6]):
        scores.append(score(run(opts,c,curve,r,l)))
worst = np.max(scores,axis=0)
mean = np.mean(scores,axis=0)
records = []
for i,(pg,ig,b,k,cap) in enumerate(opts):
    pm,noise,hz = limits[grid.index((pg,ig,b))]
    a,h,os,small,_,tail = worst[i]
    records.append(dict(option=i,kp=pg,ki=ig,alpha=b,cap_V=cap,feed_type=("capped" if cap else "R" if k>=0 else "residual"),gain=abs(k),PM_deg=pm,noise_ratio=noise/noise0,
        max_crossover_Hz=hz,worst_T90_large_us=a,worst_T90_small_us=h,
        worst_OS_large_pct=os,worst_OS_small_pct=small,mean_MAE_mA=mean[i,4],
        worst_off_tail_mA=tail))
save("screen.csv",records)
base_id = np.flatnonzero((opts==(*base,0,0)).all(axis=1))[0]
print("baseline",worst[base_id],"mean MAE",mean[base_id,4])
for kind in ["PI","R","residual","capped"]:
    ids=[i for i,v in enumerate(records) if (v["feed_type"] if v["gain"] else "PI")==kind]
    allowed=[i for i in ids if worst[i,2]<=10 and worst[i,3]<=worst[base_id,3]]
    goal=[i for i in allowed if worst[i,0]<=600]
    print(kind,len(ids),"goal without small-current regression",len(goal))
    if allowed:
        best=min(goal or allowed,key=lambda i:mean[i,4])
        print(np.round(opts[best],5),np.round(worst[best],2),round(mean[best,4],2))

# Verify the large-current shortlist against quadrature error and one held PWM frame.
short = [base_id]+[i for i in range(len(opts)) if worst[i,0]<=600 and worst[i,2]<=10]
verify = []
for skip_cases,sub in [([-1],32),(range(1,21),8)]:
    metrics = []
    for c,curve in [(comp[0],curves[0]),(comp[1],curves[0]),(comp[1],curves[1]),(comp[1],curves[2])]:
        for r,l in itertools.product([.089,.103],[8.9e-6,9.3e-6]):
            # Vectorize independent skip positions by stacking controllers.
            skipped = np.repeat(list(skip_cases),len(short))
            batch = np.tile(opts[short],(len(skip_cases),1))
            y = run(batch,c,curve,r,l,sub,skipped[:,None])
            metrics.extend(score(y).reshape(len(skip_cases),len(short),6))
    for i,vals in zip(short,np.max(metrics,axis=0)):
        print("verify",sub,opts[i,3],np.round(vals,2))
        verify.append(dict(option=i,substeps=sub,skip="none" if sub==32 else "one of 1..20",
            large_us=vals[0],small_us=vals[1],large_pct=vals[2],small_pct=vals[3],
            max_MAE_mA=vals[4],off_mA=vals[5]))
save("verify.csv",verify)

