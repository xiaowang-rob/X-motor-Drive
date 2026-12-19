"""Offline V5.1 audit. Run from xdr-s with V4 captures available."""
from pathlib import Path
import csv
import numpy as np

def parity(seq, adc):
    assert np.all(np.diff(seq.astype(np.int64)) % 65536 == 1)
    # Drop a trailing unpaired sample. Compare true sequence parity even at wrap.
    n = len(seq) // 2 * 2
    sign = 1 - 2 * (seq[:n:2].astype(int) % 2)
    diff = (adc[:n:2] - adc[1:n:2]) * sign[:, None]
    blocks = diff[:len(diff)//50*50].reshape(-1, 50, 2)
    return np.abs(diff.mean(0)), np.abs(blocks.mean(1)).mean(0)

def main():
    out = Path('build/V51')
    idle = np.loadtxt(out/'idle.csv', delimiter=',', skiprows=1)
    t, v, raw, pair = idle.T
    assert np.all(np.diff(t)==1) and set(pair)=={0,1,2}
    print(len(t), v.min(), v.max(), max(abs(np.diff(v))))
    for k in range(3):
        a = raw[pair==k]
        print(k, len(a), a.mean(), a.std())
    rows = []
    for f in sorted(Path('build').glob('V441[34]/trial*.step*.csv')):
        a = np.genfromtxt(f, delimiter=',', names=True, dtype=None, encoding='utf8')
        assert set(a['pair'])=={'VW'}
        assert all(np.ptp(a[k])==0 for k in ('ccr_u','ccr_v','ccr_w'))
        x,y = parity(a['sequence'], np.column_stack([a['adc1'],a['adc2']]).astype(float))
        rows.append([f.parent.name,f.name,'VW',len(a),*x,*y,max(a['bus_V'])])
    for f in sorted(Path('build').glob('V49L99p*/v*.csv')):
        a = np.loadtxt(f, delimiter=',', skiprows=1)
        k = int(f.parent.name[-1])
        assert np.all(a[:,4]==k)
        x,y = parity(a[:,1],a[:,2:4])
        rows.append([f.parent.name,f.name,['UW','VW'][k],len(a),*x,*y,max(a[:,16])])
    with (out/'parity.csv').open('w',newline='') as h:
        w = csv.writer(h)
        w.writerow('folder,file,pair,frames,W_gap,other_gap,W_5ms,other_5ms,Vmax'.split(','))
        w.writerows(rows)
    for key in sorted(set(r[0] for r in rows)):
        a = np.array([r[4:8] for r in rows if r[0]==key])
        print(key,len(a),np.round(np.median(a,axis=0),3),np.round(a.max(0),3))
if __name__=='__main__':
    main()

