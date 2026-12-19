"""V4.6.6 offline phase loss identification. No hardware connection."""
import csv
import json
import struct
import numpy as np
from v463_current import ROOT, DT, park_q

out = ROOT/'build/V466'
out.mkdir(exist_ok=True)
src = ROOT/'build/V465B'
cfg = json.loads((src/'before.json').read_text())
R, L = cfg['motor_rs'], cfg['motor_lq']
files = sorted((ROOT/'build/V4410').glob('board*.bin')) + sorted((ROOT/'build/V4414').glob('trial*.bin'))
points = []
for f in files:
    b = f.read_bytes()
    n, limit, peak = struct.unpack_from('<Iff', b)
    if n != 14 or not 0 < peak < limit:
        print('skip', f.name, n)
        continue
    for t,u,i,ripple,drift in struct.iter_unpack('<5f', b[12:]):
        assert abs(i-t)<=.15 and abs(drift)<=.08 and ripple<=.15
        points.append((i,u))
i,u = np.array(points).T
# Per-leg odd characteristic; the alpha excitation splits return current equally.
def loss(x, cap, knee, power):
    return np.sign(x)*cap*np.tanh((abs(x)/knee)**power)

def rms(x):
    return np.sqrt(np.mean(x*x))

grid = np.array(np.meshgrid(np.arange(.18,.61,.005),
                            np.arange(.8,8.01,.05))).reshape(2,-1)
knee,power = grid[:,:,None]
shape = 2/3*(loss(i,1,knee,power)+loss(i/2,1,knee,power))
cap = (shape@(u-R*i))/(shape**2).sum(1)
err = np.mean((shape*cap[:,None]-(u-R*i))**2,axis=1)
best = err.argmin()
params = cap[best],knee[best,0],power[best,0]
print('RL points',len(i),'range',min(i),max(i),'cap knee power',params,'rms mV',1000*np.sqrt(err[best]))
rows, phases, axes, runs = [], [], [], []
for j in range(24):
    a = np.array(list(struct.iter_unpack('<12f8H',(src/f'step{j:02}.bin').read_bytes())))
    t = a[:,1]
    k = np.flatnonzero(t)[0]
    target = t[k]
    assert np.all(t[k:k+80]==target)
    theta = a[:,6]
    iq = park_q(a[None,1:,9:12],theta[None,:-1])[0]
    pwm = park_q(a[None,:,16:19],theta[None,:])[0]*a[:,8]/4249
    # Match last 20 physical sample intervals to half-period PWM updates.
    ii = iq[k+59:k+80]
    v = .5*(pwm[k+57:k+77]+pwm[k+58:k+78])
    w = a[k+60:k+80,7]*cfg['motor_polepairs']
    emf = w*(cfg['motor_psif']+a[k+60:k+80,2]*L)
    actual = np.mean(v-R*(ii[1:]+ii[:-1])/2-emf)-L*(ii[-1]-ii[0])/(20*DT)
    abc = a[k+60:k+80,9:12].mean(0)
    axis = -np.sin(theta[k+60:k+80].mean()+np.array([0,-2*np.pi/3,2*np.pi/3]))
    pred = 2/3*axis@loss(abc,*params)
    phases.append(abc)
    axes.append(axis)
    runs.append(a[k:k+80])
    rows.append([target,'ABC'[j%3],np.mean(ii),actual,pred,pred-actual])
with (out/'projection.csv').open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow('target_A variant mean_iq_A inferred_V predicted_V error_V'.split())
    writer.writerows(rows)
for level in [.25,.5,.75,1]:
    sub=np.array([[abs(a),abs(b),e] for t,_,_,a,b,e in rows if abs(t)==level])
    print(level,'inferred/pred mV',1000*sub[:,:2].mean(0),'RMSE',1000*rms(sub[:,2]))

# Keep the saturation level from RL. Identify the transition with A only.
axes, phases, runs = map(np.asarray,(axes, phases, runs))
observed = np.array([row[3] for row in rows])
qfit = (2/3*np.sum(axes[None]*loss(phases[None],params[0],knee[:,:,None],power[:,:,None]),axis=2))
idx = np.mean((qfit[:,::3]-observed[::3])**2,axis=1).argmin()
joint = params[0],knee[idx,0],power[idx,0]
test = np.arange(24)%3!=0
print("joint",joint)
# Scalar locked-rotor closed loop. Project nonlinear per-phase drops onto q.
def simulate(model, fraction=None):
    axis = axes
    x = fb = stale = integral = prior = np.zeros(24)
    result = []
    for tick in range(80):
        fb = fb+cfg['cfalpha']*(stale-fb)
        result.append(fb)
        ref = runs[:,tick,1]
        err_i = ref-fb
        cmd = cfg['qclkp']*err_i+integral
        integral = integral + DT*cfg['qclki']*err_i
        extra = np.tile([0,150,200],8)*1e-9*np.clip(2*(1-abs(ref)),0,1)
        correction = 100e-9*np.clip(axis*stale[:,None]/.4,-1,1)
        if fraction is None:
            correction += extra[:,None]*np.clip(axis*ref[:,None]/.4,-1,1)
        else:
            # Remove nominal compensation from the estimate, fade to zero at 1 A.
            phase = axis*ref[:,None]
            taper = np.clip(2*abs(ref)-1,0,1)
            fade = 1-taper*taper*(3-2*taper)
            bus = runs[:,tick,8,None]
            nominal = 100e-9*bus/DT*np.clip(abs(phase)/.4,0,1)
            net = np.maximum(0,loss(abs(phase),*model)-nominal)
            correction += DT/bus*fraction*fade[:,None]*np.sign(phase)*net
        cmd += runs[:,tick,8]/DT*2/3*np.sum(axis*correction,axis=1)
        stale = x
        for v in (prior,cmd):
            def rate(y):
                drop = 2/3*np.sum(axis*loss(axis*y[:,None],*model),axis=1)
                return (v-R*y-drop)/L
            for _ in range(16):
                x = x + DT/32*rate(x+DT/64*rate(x))
        prior = cmd
    return np.array(result).T

with (out/'validation.csv').open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow('model group voltage_rmse_mV iq_rmse_mA'.split())
    for name,model in [('RL',params),('RL+A',joint)]:
        residual = (2/3*np.sum(axes*loss(phases,*model),axis=1)-observed)
        delta = simulate(model)-runs[:,:,3]
        for variant in [1,2]:
            mask = np.arange(24)%3==variant
            row = [name,'ABC'[variant],1000*rms(residual[mask]),1000*rms(delta[mask])]
            print(*row)
            writer.writerow(row)

# Compare on the same eight baseline captures, including the observed discrepancy.
baseline = simulate(joint)[::3]
with (out/'candidate.csv').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow('fraction target_A first_five_ms peak_A end_error_mA'.split())
    for gain in (0,.2,.3,.4,.5):
        predicted = runs[::3,:,3]+(simulate(joint,gain)[::3]-baseline)
        for ref,q in zip(runs[::3,0,1],predicted):
            hits=np.flatnonzero(np.convolve((q/ref>=.9).astype(int),np.ones(5),'valid')==5)
            w.writerow([gain,ref,hits[0]*.05 if hits.size else '',max(q*np.sign(ref)),
                        1000*(q[-20:].mean()-ref)*np.sign(ref)])

