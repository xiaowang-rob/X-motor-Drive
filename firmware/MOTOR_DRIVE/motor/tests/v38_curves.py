"""G1-G4 locked-rotor screening. No board I/O. Run with project numpy venv."""
import csv
import struct
import numpy as np
from v38_replay import build, amps, volts, dt, kp, ki, alpha, R, L

dest = build / "V38/G_screen"
dest.mkdir(exist_ok=True)
targets = np.array([.25,-.25,.5,-.5,1,-1,2,-2])
names = ['G1','G2','G3','G4']


def save(name, rows):
    with (dest/name).open('w',newline='') as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def load_set(k):
    traces = []
    for j,a in enumerate(targets):
        path = f'F/{400+4*j+k}.bin' if k>=0 else f'E3D/{302+4*j}.bin'
        r = np.array(list(struct.iter_unpack('<12f8H',(build/'V38'/path).read_bytes())))
        assert len(r)==200 and np.array_equal(r[2:,12:15],r[:-2,16:19])
        z = r[r[:,1]!=0]
        assert len(z)==80 and np.all(z[:,1]==a)
        q = -np.sin(z[:,6,None]-np.arange(3)*2*np.pi/3)
        u = (z[:,16:19]*q).sum(1)*2/3*z[:,8]/z[:,15]
        c = (np.clip(q*a/.55,-1,1)*q).sum(1)*2/3*z[:,8]*400e-9/dt
        assert np.max(abs(u-z[:,5]-c))<.004
        traces.append((z[:,3],u,c))
    return np.array(traces)


def feed(x):
    a = abs(x)
    t = np.clip((a-.25)/.5,0,1)
    return np.sign(x)*np.array([
        np.minimum(.10,1.5*R*np.maximum(0,a-.25)),
        np.minimum(.10,1.5*R*np.maximum(0,a-.15)),
        np.interp(a,[0,.25,.5,1],[0,0,.060,.10]),
        .10*t*t*(3-2*t)])


def simulate(x,comp,knots,loss,ff,pg,ig,r=R,l=L,skip=-1,sub=16):
    # One previous sample, valley latch; additional FF only while ref is active.
    y = []
    decay = np.exp(-r*dt/(2*sub*l))
    i = last = filtered = integ = applied = np.zeros(np.broadcast_shapes(ff.shape,comp.shape[:-1]))
    for n in range(120):
        if n!=skip:
            filtered = filtered+alpha*(last-filtered)
            error = (x if n<80 else 0)-filtered
            u = pg*error+integ+(comp[...,n]+ff if n<80 else 0)
            integ = integ+ig*dt*error
        else:
            u = applied
        y.append(filtered)
        last = i
        for v in (applied,u):
            for _ in range(sub):
                drop = np.sign(i)*np.interp(abs(i),knots,loss)
                i = decay*i+(1-decay)*(v-drop)/r
        applied = u
    return np.stack(y,-1)


def metrics(y,x):
    pulse = y[...,:80]
    norm = pulse/x[...,None]
    hits = np.lib.stride_tricks.sliding_window_view(norm>=.9,5,axis=-1).all(-1)
    # 4050 denotes right-censored at the end of the 4 ms command.
    rise = np.where(hits.any(-1),hits.argmax(-1)*50,4050)
    return np.stack([rise,100*np.maximum(0,norm.max(-1)-1),
                     1000*abs(pulse-x[...,None]).mean(-1),
                     1000*np.sqrt((y[...,90:110]**2).mean(-1)) if y.shape[-1]>=110 else np.full_like(rise,np.nan,dtype=float)],-1)


F = np.array([load_set(k) for k in range(4)])
D = load_set(-1)
# Independent test of original V37 model before constructing stress scenarios.
ff = np.sign(targets)*np.minimum(.10,np.array([0,0,1.5,2])[:,None]*R*np.maximum(abs(targets)-.25,0))
pg = kp*np.array([1,1.25,1.25,1.25])[:,None]
ig = ki*np.array([1,1.10,1.10,1.10])[:,None]
pred = simulate(targets,F[:,:,2],amps,volts-R*amps,ff,pg,ig)
meas = F[:,:,0]
real,model = metrics(meas,targets),metrics(pred,targets)
report = []
for k,j in np.ndindex(4,8):
    report.append(dict(profile=f'F{k+1}',A=targets[j],
        prediction_error_mA=1000*abs(pred[k,j,:80]-meas[k,j]).mean(),
        real_us=real[k,j,0],pred_us=model[k,j,0],
        real_OS_pct=metrics(meas,targets)[k,j,1],pred_OS_pct=metrics(pred,targets)[k,j,1]))
save('holdout.csv',report)
print('prediction MAE mA by profile',np.round(1000*abs(pred[:,:,:80]-meas).mean((1,2)),1))
print('T90 real and predicted +/-0.5',metrics(meas,targets)[:,2:4,0],metrics(pred,targets)[:,2:4,0])

# Stress envelopes from actual tail current and voltage. Each polarity is
# mirrored independently. These are sensitivity cases, not independent samples.
cases = [('V37',amps,volts-R*amps)]
for name,group in zip(['D','F1','F2','F3','F4'],[D,*F]):
    for sign in (0,1):
        knots = np.r_[0,abs(group[sign::2,0,-30:].mean(1))]
        u = np.r_[0,abs(group[sign::2,1,-30:].mean(1))]
        assert np.all(np.diff(knots)>0) and np.all(np.diff(u)>0)
        cases.append((name+['+','-'][sign],knots,u-R*knots))
x = np.r_[np.arange(25,101,5)/100,1.5,2]
x = np.unique(np.r_[x,np.arange(40,61)/100])
mid = np.flatnonzero(x==.5)[0]
band = (x>=.4)&(x<=.6)
small = (x>=.3)&(x<1)
big = x>=1
angles = [2.06,3.78,3.98]
q = -np.sin(np.array(angles)[:,None]-np.arange(3)*2*np.pi/3)
comp = (np.clip(q[:,None,:]*x[None,:,None]/.55,-1,1)*q[:,None,:]).sum(-1)*2/3*16.08*400e-9/dt
comp = np.broadcast_to(comp[...,None],(*comp.shape,80))
base = feed(x)[0]
# Restrict changes to the measured weak region. Outside, retain G1 exactly.
tent = np.clip(1-abs(x-.50)/.10,0,1)
smooth = tent**2*(3-2*tent)
variants = [(f"{name}_{mv}mV",base+mv*.001*shape)
            for name,shape in [('tent',tent),('smooth',smooth)] for mv in range(1,13)]
names += [v[0] for v in variants]
g = np.vstack([feed(x),*[v[1] for v in variants]])[:,None,:]
save('feed.csv',[dict(A=a,**{n:round(g[k,0,j]*1000,3) for k,n in enumerate(names)}) for j,a in enumerate(x)])
stats = []
for name,knots,loss in cases:
    for r in (.089,.103):
        for l in (8.9e-6,9.3e-6):
            y = simulate(x,comp,knots,loss,g,1.25*kp,1.1*ki,r,l)
            stats.append(metrics(y,x))
stats = np.stack(stats).transpose(1,0,2,3,4).reshape(len(names),-1,len(x),4)
rows = []
for k,n in enumerate(names):
    for j,a in enumerate(x):
        z = stats[k,:,j]
        rows.append(dict(profile=n,A=a,median_us=np.median(z[:,0]),max_us=z[:,0].max(),
            max_OS_pct=z[:,1].max(),mean_MAE_mA=z[:,2].mean(),max_off_rms_mA=z[:,3].max()))
    z = stats[k]
    if k<4: print(n,'0.5 median/max us, OS, MAE',np.round(list(rows[-len(x)+mid].values())[2:6],2),
          '0.3..0.95 max OS/mean MAE',round(z[:,small,1].max(),2),round(z[:,small,2].mean(),2),
          'large max T90/OS',z[:,big,0].max(),round(z[:,big,1].max(),2))
save('envelope.csv',rows)
for k in range(4,len(names)):
    z = stats[k]
    if z[:,band,1].max()<=10 and k in (7,8,19,20):
        print(names[k], "0.5 median/max, band max OS, MAE", np.median(z[:,mid,0]),z[:,mid,0].max(),z[:,band,1].max(),z[:,band,2].mean())

