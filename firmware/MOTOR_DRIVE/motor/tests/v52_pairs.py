"""V5.2/3 locked PWM captures only. Run from xdr-s."""
import struct
import sys
from pathlib import Path
import numpy as np
from v49_bridge import dtype
from v51_sampling import parity


def analyze(raw, code, rotate=False):
    n, period, *params = struct.unpack_from('<II5fI', raw)
    assert len(raw) == 72032 and n == 2000 and period == 4249
    assert code == params[-1] and code in (1, 2, 3)
    zero, scale = np.array(params[:4]), params[4]
    assert np.all((zero > 1800) & (zero < 2200)) and .03 < scale < .05
    a = np.frombuffer(raw, dtype, offset=32)
    h = (30, 45, 50)[code-1]
    pwm = [2125+h, 2125-h, 2125-h]
    if rotate:
        pwm = [2095]*3
        pwm[code-1] = 2155
        assert np.all(a['sector'][2:] == 2*code-1)
    assert np.all(a['next'] == pwm) and np.all(a['sample'][2:] == pwm)
    assert np.all(np.diff(a['seq'].astype(int)) % 65536 == 1)
    assert np.all((a['bus'] > 15) & (a['bus'] < 17))
    assert np.ptp(np.unwrap(a['theta'])) < .14
    pair = a['pair']
    assert np.all(pair < 3)
    idx = np.column_stack([pair == 2, 2+(pair == 1)]).astype(int)
    measured = (zero[idx]-a['adc'])*scale
    peak = max(abs(measured).max(), abs(measured.sum(1)).max())
    assert peak < 1
    rows = []
    for block in np.split(a, 1+np.flatnonzero(np.diff(pair))):
        # Reject startup and switching frames. Use equal 10 ms windows.
        if len(block) < 216 or block['seq'][0] == a['seq'][0]:
            continue
        block = block[16:216]
        k = int(block['pair'][0])
        adc = block['adc'].astype(float)
        gap, _ = parity(block['seq'], adc)
        rows.append((k, int(block['seq'][0]), *gap))
    assert all(sum(r[0] == k for r in rows) >= 1 for k in range(3))
    print('peak A', peak, 'blocks', len(rows))
    for k, label in enumerate(('W/U','W/V','V/U')):
        print(label, np.median([r[2:] for r in rows if r[0] == k], axis=0))
    return rows


if __name__ == '__main__':
    path = Path(sys.argv[1])
    rows = analyze(path.read_bytes(), int(sys.argv[2]), "--rotate" in sys.argv)
    np.savetxt(path.with_suffix('.csv'), rows, delimiter=',', fmt='%.8g',
               header='pair,seq,ADC1_gap,ADC2_gap', comments='')

