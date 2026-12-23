"""V5.5 fixed VW. Channel ab[0] is CCR4 preload readback."""
from pathlib import Path
import sys
import struct
import numpy as np
from v49_bridge import dtype
from v54_fixed import analyze


def evaluate(path):
    a = np.fromfile(path, dtype=dtype, offset=32)
    offsets = np.array([0,-2,2,0,2,-2,0,-2,2,0])
    expected = np.repeat(3769+170*offsets, 200)
    assert np.array_equal(a['ab'][:,0], expected)
    gaps, peak = analyze(path)
    rows = []
    for j, b in enumerate(a.reshape(10,200)):
        # Ignore two ms after preload changes, including the ADC pipeline.
        w = b[40:]
        even = w['seq']%2 == 0
        delta = w['adc'][even].mean(0)-w['adc'][~even].mean(0)
        rows.append([j*10, offsets[j], *delta, *w['adc'].mean(0), w['bus'].mean()])
    np.savetxt(path.with_suffix('.blocks.csv'),rows,delimiter=',',fmt='%.6f',
               header='ms,us,W_gap,V_gap,W_mean,V_mean,bus',comments='')
    r = np.array(rows)[1:]
    print('early nominal late |W,V|',np.round([abs(r[r[:,1]==k,2:4]).mean(0) for k in (-2,0,2)],3))
    return r


if __name__ == '__main__':
    evaluate(Path(sys.argv[1]))

