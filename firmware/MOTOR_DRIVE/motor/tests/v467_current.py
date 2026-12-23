"""Offline V4.6.7 low-current sweep validation. No board access."""
import csv
import struct
import numpy as np
from v466_current import ROOT, R, rows, observed, axes, phases, loss, rms, simulate, runs, params

p=ROOT/'build/V467'
raw=[]
for idx in range(1,7):
    b=(p/f'axis{idx}.bin').read_bytes()
    n,limit,peak=struct.unpack_from('<Iff',b)
    assert n==14 and 0<peak<limit
    raw.append(list(struct.iter_unpack('<5f',b[12:])))
data=np.array(raw)
t,u,i,ripple,drift=data.transpose(2,0,1)
drop=u-R*i
with (p/'windows.csv').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow('axis sweep target_A voltage_V current_A ripple_A drift_A loss_V'.split())
    for j,name in enumerate(['U+','U-','V+','V-','W+','W-']):
        for k in range(14):
            w.writerow([name,'up' if k<7 else 'down',*data[j,k],drop[j,k]])
print('target, measured mean, drop mean/min/max mV, ripple mA')
for k in range(7):
    ix=[k,13-k]
    v=drop[:,ix]*1000
    print(np.round([t[0,k],i[:,ix].mean(),v.mean(),v.min(),v.max(),ripple[:,ix].mean()*1000],3))
print('max avg polarity gap mV',abs((drop[::2]-drop[1::2]).mean(0)).max()*1000)
print('max avg phase range mV',np.ptp(drop.reshape(3,2,14).mean(1),axis=0).max()*1000)
grid=np.array(np.meshgrid(np.arange(.2,.651,.005),np.arange(.8,5.01,.05))).reshape(2,-1,1,1)
def fit(mask):
    knee,power=grid
    x=i[mask]
    y=2/3*(loss(x,params[0],knee,power)+loss(x/2,params[0],knee,power))
    best=np.argmin(((y-drop[mask])**2).mean((1,2)))
    return params[0],knee[best,0,0],power[best,0,0]
for j in range(3):
    mask=np.arange(6)//2!=j
    model=fit(mask)
    x=i[~mask]
    residual=2/3*(loss(x,*model)+loss(x/2,*model))-drop[~mask]
    print('held phase',j, 'RMSE mV',1000*rms(residual))
model=fit(slice(None))
print('model',np.array(model))
with (p/'validation.csv').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow('model variant voltage_rmse_mV iq_rmse_mA'.split())
    for name,m in [('previous',params),('low',model)]:
        e=2/3*np.sum(axes*loss(phases,*m),axis=1)-observed
        delta=simulate(m)-runs[:,:,3]
        for j in range(3):
            row=[name,'ABC'[j],1000*rms(e[j::3]),1000*rms(delta[j::3])]
            print(*row)
            w.writerow(row)

