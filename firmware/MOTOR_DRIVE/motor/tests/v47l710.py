"""L7.10 offline order analysis of 500 Hz signed encoder traces. No board I/O."""
from pathlib import Path
import numpy as np

import sys
sys.path.insert(0,str(Path('../xdr-tool').resolve()))
from app.ripple import dynamic_shape, dynamic_spectrum


def pair(folder,suffix):
    bands=[(10,11),(17.5,18.3),(20,20.8),(22,23)]
    result=[]
    for d,sign in [('forward',1),('reverse',-1)]:
        path=folder/f'speed_{d}{suffix}.bin'
        count=int(np.fromfile(path,'<u4',1)[0])
        a=np.fromfile(path,'<f4',offset=4).reshape(-1,2)
        assert 0<count<=len(a)
        result.append(dynamic_spectrum(-a[:count,0],500,sign,bands))
    return np.stack(result,axis=1)


def main():
    folder=Path('build/V4515')
    z=np.array([pair(folder,s) for s in ('','1','2')])
    # Train on one forward/reverse pair. Never use validation data to select orders.
    orders,candidate=dynamic_shape(z)
    idx=orders-1
    ref=z[0].mean(axis=(0,1))[idx]
    check=z[1:].mean(axis=2)[:,:,idx]
    angle=np.angle(check/ref,deg=True)
    print('orders',idx+1,'energy',abs(ref).round(2),'phase',np.angle(ref,deg=True).round(2))
    print('held-out max phase error deg',np.max(abs(angle),axis=(0,1)).round(2))
    print('paired amplitude by speed',abs(z.mean(axis=(0,2))[:,idx]).round(2))
    print('phase by direction',np.angle(z.mean(axis=0)[:,:,idx],deg=True).round(1))
    # Negative derivative of E w.r.t. signed mechanical angle, arbitrary scale.
    # This includes feedback, encoder and load contributions. Never auto-apply.
    print('relative cos/sin',np.c_[candidate.real,-candidate.imag].round(4))
    if np.max(abs(angle))>25: raise ValueError('phase inconsistent')
    np.savez('build/l710.npz',orders=idx+1,relative=candidate,spectrum=z)

if __name__=='__main__':
    main()
