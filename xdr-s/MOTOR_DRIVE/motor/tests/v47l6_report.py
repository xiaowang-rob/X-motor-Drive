"""Summarize v47l6.csv and probe slow calibration for low Kt/J."""
from v47l6_select import np, root, plant, run, cases, estimate, zero

def report(path):
    data = np.genfromtxt(path,delimiter=',',names=True,dtype=None,encoding='utf8')
    assert len(data)==72*3*2*5
    for mode in ('lut','fft'):
        r=data[data['mode']==mode].reshape(72,3,5)
        assert (r['score']==r['score'][:,:,:1]).all()
        for i in range(4):
            choice=r['score'][:,:,0].argmin(axis=1) if i==3 else np.full(72,i)
            a=r[np.arange(72),choice]
            accepted=a[a['score'][:,0]<1]
            m=accepted[:,:4]
            delta=m['actual']-m['base']
            print(mode,('2','1','3','auto')[i],len(m),
                  'gain100',sum(m['gain'][:,0]==100),
                  'worse',sum((delta>.001).flatten()),
                  'median%',round(100*np.median(-delta/m['base']),2),
                  'worst',round(delta.max(),5),
                  'exit',round(abs(accepted['actual'][:,-1]-accepted['base'][:,-1]).max(),5))
            if i==3:
                print('speeds',np.unique(m['cal'][:,0],return_counts=True))
                print('max RMS increase%',round(100*(np.max(m['iq']/m['iq0'])-1),2))
                for name in np.unique(m['case']):
                    z=m[m['case']==name]
                    print(name,len(z)//4,round(100*np.median(1-z['actual']/z['base']),1))


def slow_probe():
    for name in ('cog','mixed'):
        p=(100,.005,*cases[name],14,1,1)
        def check(y):
            _,v,fb,_,iq=run(p,4,y,6,plant).T
            return np.array([v.std(),fb.std(),np.mean(iq**2)**.5])
        base=check(zero)
        for speed in (1,.5,.25):
            maps=[estimate(run(p,s,zero,4+int(20/speed),plant),np.sign(s))
                  for s in (speed,-speed)]
            if any(z is None for z in maps):
                continue
            z=np.clip(np.mean(maps,axis=0),-.2,.2)
            print(name,speed,"true/feedback/RMS ratios",np.round(check(z)/base,3))


if __name__=='__main__':
    report(root/'v47l6.csv')
    slow_probe()
