"""V5.6 offline locked-rotor RL consistency check. Run from xdr-s."""
from pathlib import Path
import csv
import json
import struct
import numpy as np
from v49_bridge import dtype


def analyze(path, r, inductance):
    data = path.read_bytes()
    n, arr, *cfg = struct.unpack_from('<II5fI', data)
    assert (n, arr, cfg[-1]) == (2000, 4249, 2)
    a = np.frombuffer(data, dtype, offset=32)
    assert len(a) == n and np.all(a['pair'] == 1)
    assert np.all(np.diff(a['seq'].astype(int)) % 65536 == 1)
    assert np.all(a['sample'][2:] == [2095, 2155, 2095])
    # Keep only nominal timing. Exclude startup and 2 ms after each preload.
    blocks = a.reshape(10,200)[[3,6,9],40:]
    if path.parent.name == 'V55':
        assert np.all(blocks['ab'][:,:,0] == 3769)
    current = (np.array([cfg[0],cfg[3]]) - blocks['adc'])*cfg[4]
    parity = 1 - 2*(blocks['seq'].astype(int)%2)
    gap = 2*(current*parity[:,:,None]).mean(1)
    # For i[k+1] = a*i[k] + (1-a)*u[k]/R, a 2-cycle requires
    # |u_even-u_odd| = R*(1+a)/(1-a) * |i_even-i_odd|.
    decay = np.exp(-r/(20000*inductance))
    gain = r*(1+decay)/(1-decay)
    for j, delta in enumerate(abs(gap)):
        yield [path.parent.name,path.stem,[32,62,92][j],*delta*1000,
               *delta*gain*1000,blocks[j]['bus'].mean()]


def main():
    out = Path('build/V56')
    out.mkdir(exist_ok=True)
    rows = []
    for name in ['V54','V55']:
        d = Path('build')/name
        p = json.loads((d/'before.json').read_text())
        r, inductance = p['motor_rs'],p['motor_ld']
        assert p['motor_lq'] == inductance
        for i in range(1,7):
            rows.extend(analyze(d/f't{i}.bin',r,inductance))
    with (out/'rl.csv').open('w',newline='') as f:
        w = csv.writer(f)
        w.writerow('trial,run,start_ms,W_gap_mA,V_gap_mA,W_equiv_mV,V_equiv_mV,bus_V'.split(','))
        w.writerows(rows)
    print('tau us',1e6*inductance/r,'decay per period',np.exp(-r/(20000*inductance)))
    for name in ['V54','V55']:
        x = np.array([row[3:] for row in rows if row[0]==name])
        print(name, np.round(np.percentile(x,[0,50,100],axis=0),3))


if __name__ == '__main__':
    main()

