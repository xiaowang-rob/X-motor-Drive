"""Compare recorded A5/A6 and C1/C2 without feeding PLL output into the motion metric."""
import numpy as np

for name in ('A5','C1','A6','C2'):
    folder='V47L710' if name.startswith('A') else 'V48L81'
    a=np.load(f'build/{folder}/{name}.npy')
    assert np.isfinite(a).all() and np.all(np.diff(a[:,2])==1)
    sign=1 if name in ('A5','C1') else -1
    x=np.unwrap(a[:,3])
    t=np.arange(600,2200)
    v=a[:,4]*sign
    print(name,'idle std',np.std(v[40:250]))
    for n in (2,4):
        u=(x[t+n]-x[t-n])*(500*sign/n)
        lag=np.arange(-10,12)
        rms=np.array([np.mean((u-v[t+k])**2)**.5 for k in lag])
        m=(x[t]>=1)&(x[t]<=2)
        assert x[t].min()<1 and x[t].max()>2
        print('window',n*2,'lag',lag[rms.argmin()],'samples',sum(m),
              'full mean/std/rmse, matched mean/std/rmse/reverse',
              np.round([u.mean(),u.std(),np.mean((u-2)**2)**.5,u[m].mean(),u[m].std(),
                        np.mean((u[m]-2)**2)**.5,np.mean(u[m]<-.2)],3))
