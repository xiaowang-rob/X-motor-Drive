"""Offline only. Run with the V4.3.2 RL dump directory as argument."""
import csv
import json
import math
import struct
import sys
from pathlib import Path


def load(folder):
    points = []
    for limit in (3, 4, 5):
        file = folder / f"rl_{limit}.bin"
        data = file.read_bytes()
        reply = json.loads(file.with_suffix(".json").read_text())
        if len(data) != 276 or struct.unpack_from("<f", data)[0] != limit:
            raise ValueError(file)
        for name, offset in (("low", 52), ("high", 116)):
            r = struct.unpack_from("<8f2I5f", data, offset)
            if r[0] != 10 or r[8] != 8000 or r[9] != 0:
                raise ValueError("Unexpected excitation or sample window")
            points.append((limit, name, r[4], r[2]*1000, r[5], r[10]*1000,
                           r[13], r[14], reply["failure"] is None))
        lo, hi = points[-2:]
        slope = (hi[3]-lo[3])/(hi[2]-lo[2])
        if hi[-1] and abs(slope-1000*reply["rs_ohm"]) > 0.001:
            raise ValueError("RAM/USB disagreement")
        print(f"{limit} A: {slope:.4f} mOhm, accepted={hi[-1]}")
    return points


def fit(rows, model):
    # U_mV = intercept + R_mOhm * I_A + amplitude * shape(I).
    # Positive-current empirical curves only. R includes any linear loss.
    x = [r[2] for r in rows]
    y = [r[3] for r in rows]
    def center(v):
        return [a-sum(v)/len(v) for a in v]
    def dot(a, b):
        return sum(i*j for i, j in zip(a, b))
    u, v = center(x), center(y)
    xx, xy = dot(u, u), dot(u, v)
    best = None
    for j in (range(1) if model == 'line' else range(601)):
        scale = 0.05 * 100**(j/600)
        def shape(t, s=scale):
            if model == "exp":
                return -math.expm1(-t/s)
            if model == "rational":
                return t/(t+s)
            return 0
        z = [shape(t) for t in x]
        w = center(z)
        xz, zz = dot(u, w), dot(w, w)
        amp = 0 if model == "line" else (xx*dot(v,w)-xz*xy)/(xx*zz-xz*xz)
        slope = (xy-amp*xz)/xx
        intercept = (sum(y)-slope*sum(x)-amp*sum(z))/len(x)
        if min(slope, amp, intercept) < 0:
            continue
        def predict(t, a=intercept, b=slope, c=amp, g=shape):
            return a+b*t+c*g(t)
        error = math.sqrt(sum((predict(t)-p)**2 for t,p in zip(x,y))/len(x))
        if best is None or error < best[0]:
            best = error, slope, intercept, amp, scale if amp else None, predict
    if best is None:
        raise ValueError("No feasible fit")
    return best


def sensitivity(folder, points):
    # Use 5 A as a comparison only. Its slope is not an independent Rs reference.
    low, high = points[-2:]
    reference = (high[3]-low[3])/(high[2]-low[2])
    with (folder/"sensitivity.csv").open("w", newline="") as out:
        writer = csv.writer(out)
        writer.writerow("limit_A accepted delta_I_A delta_U_mV Rs_mOhm gap_vs_5A_mV "
                        "gap_vs_5A_mA slope_after_100ns_mOhm ac_dc_low ac_dc_high".split())
        for lo, hi in zip(points[::2], points[1::2]):
            limit = lo[0]
            data = (folder/f"rl_{limit}.bin").read_bytes()
            di, du = hi[2]-lo[2], hi[3]-lo[3]
            # Idealized sign pattern (+,-,-), 16 V, 20 kHz, constant over both levels.
            drop = 1000 * (4/3) * 16 * 20000 * 100e-9
            corrected = ((hi[3]-drop)-(lo[3]-drop))/di
            assert math.isclose(corrected, du/di)
            ratios = [struct.unpack_from("<f", data, off+12)[0]*1000/r[3]
                      for off, r in ((52, lo), (116, hi))]
            writer.writerow((limit, lo[-1], di, du, du/di, du-reference*di,
                             1000*(du/reference-di), corrected, *ratios))


def main(folder):
    points = load(folder)
    sensitivity(folder, points)
    with (folder/"workpoints.csv").open("w",newline="") as out:
        writer = csv.writer(out)
        writer.writerow("limit_A level I_A U_pwm_mV I_ac_peak_A Rac_mOhm residual consistency accepted".split())
        writer.writerows(points)
    with (folder/"validation.csv").open("w",newline="") as out:
        writer = csv.writer(out)
        writer.writerow("model omit_A train_rms_mV slope_mOhm offset_mV amp_mV scale_A low_err_mV high_err_mV".split())
        for model in ("line","exp","rational"):
            errors = []
            for omit in (0,3,4,5):
                *stats, pred = fit([r for r in points if r[0]!=omit], model)
                err = [pred(r[2])-r[3] for r in points if r[0]==omit]
                errors.extend(err)
                writer.writerow([model,omit,*stats,*err])
                print(model,omit,*[round(t or 0,4) for t in stats+err])
            print("CV RMS mV", math.sqrt(sum(e*e for e in errors)/len(errors)))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
