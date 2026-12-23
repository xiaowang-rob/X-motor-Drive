"""V5.4 signed odd/even comparison, fixed V-high and VW."""
import struct
import sys
from pathlib import Path
import numpy as np
from v49_bridge import dtype


def analyze(path, *, export=True):
    if not __debug__:
        raise RuntimeError("V5.4 requires validation assertions")
    raw = path.read_bytes()
    n, period, *params = struct.unpack_from('<II5fI', raw)
    assert (n, period, params[-1], len(raw)) == (2000, 4249, 2, 72032)
    a = np.frombuffer(raw, dtype, offset=32)
    assert np.all(np.diff(a['seq'].astype(int)) % 65536 == 1)
    pwm = [2095, 2155, 2095]
    assert np.all(a['next'] == pwm) and np.all(a['sample'][2:] == pwm)
    assert np.all(a['pair'] == 1) and np.all(a['sector'][2:] == 3)
    assert np.all((a['bus'] > 15) & (a['bus'] < 17))
    assert np.ptp(np.unwrap(a['theta'])) < .14
    assert .03 < params[4] < .05
    adc = a['adc'].astype(float)
    currents = (np.array([params[0], params[3]])-adc)*params[4]
    peak = max(abs(currents).max(), abs(currents.sum(1)).max())
    assert peak < 1
    # 40 frames = 2 ms. The first block includes the PWM preload delay.
    signed = (adc[::2]-adc[1::2])*(1-2*(a['seq'][::2].astype(int)%2))[:, None]
    gaps = signed.reshape(-1,20,2).mean(1)
    if not export:
        return gaps, peak
    np.savetxt(path.with_suffix('.csv'), np.c_[np.arange(50)*2, gaps,
               adc.reshape(-1,40,2).mean(1)], delimiter=',', fmt='%.5f',
               header='start_ms,W_gap,V_gap,W_mean,V_mean', comments='')
    print(path.stem, 'peak', round(peak,3), 'W,V signed gap min/max after 10ms',
          gaps[5:].min(0), gaps[5:].max(0))
    return gaps, peak


def summarize(folder):
    """Six independent runs. Combine signed channels before taking magnitudes."""
    rows = []
    for i in range(1, 7):
        gaps, peak = analyze(folder / f't{i}.bin', export=False)
        windows = np.column_stack((gaps[5:], gaps[5:].sum(axis=1)))
        rows.append(np.r_[abs(windows.mean(axis=0)), peak,
                          np.percentile(abs(windows), 95, axis=0)])
    return np.asarray(rows)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='one .bin to export, or folder with t1..t6.bin')
    parser.add_argument('--compare', type=Path, help='second folder, read only')
    args = parser.parse_args()
    if args.source.is_file():
        if args.compare:
            parser.error('--compare requires two folders')
        analyze(args.source)
    else:
        print('W V W+V peak_A P95_W P95_V P95_W+V (ADC counts except peak)')
        baseline = summarize(args.source)
        for path, rows in [(args.source, baseline)] + (
                [(args.compare, summarize(args.compare))] if args.compare else []):
            print(path)
            print(np.round(rows, 4))
            print('min/median/max', np.round(np.percentile(rows, [0, 50, 100], axis=0), 4))
        if args.compare:
            print('median delta (second - first)', np.round(
                np.median(rows, axis=0) - np.median(baseline, axis=0), 4))
