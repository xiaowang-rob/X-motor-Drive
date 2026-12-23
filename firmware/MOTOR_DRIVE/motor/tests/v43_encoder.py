"""Analyze a little-endian SWD dump of enc_trace after calibration (XDR_ENC_TRACE)."""
import csv
import math
import struct
import sys
from pathlib import Path
from statistics import mean

HEADER = struct.Struct("<5I7f")


def analyze(path):
    data = path.read_bytes()
    if len(data) != HEADER.size + 1536 * 8:
        raise ValueError("Unexpected enc_trace size")
    magic, poles, nf, nb, failure, origin, kf, kb, mf, mb, delta, offset = HEADER.unpack_from(data)
    if magic != 0x454E4301 or not poles or min(nf, nb) < 10 or nf + nb > 1536:
        raise ValueError(f"Incomplete or overflowing trace: {nf}/{nb}, failure={failure}")
    print(f"{path.name}: samples={nf}/{nb}, fit_failure={failure}, slopes={kf:.6f}/{kb:.6f}")
    if failure not in (0, 3, 6):
        raise ValueError("No valid fixed-pole fit")
    pairs = list(struct.iter_unpack("<ff", data[HEADER.size:HEADER.size + 8*(nf+nb)]))
    if not all(math.isfinite(v) for pair in pairs for v in pair):
        raise ValueError("Nonfinite sample")
    k = math.copysign(poles, kf)
    rows = []
    intercepts = []
    for name, points, mse in (("forward", pairs[:nf], mf), ("reverse", pairs[nf:], mb)):
        b = mean(y-k*x for x, y in points)
        intercepts.append(b)
        errors = [y-k*x-b for x, y in points]
        rms = math.sqrt(mean(e*e for e in errors))
        print(f"{name} RMS (electrical rad): dump={rms:.6f}, firmware={math.sqrt(mse):.6f}")
        # Use the same command-angle bins in both directions, including partial cycles.
        bins = {}
        for (x, y), e in zip(points, errors):
            bins.setdefault(math.floor(y/math.tau), []).append(e)
        for cycle, values in sorted(bins.items()):
            rows.append((name, cycle, len(values), mean(values),
                         math.sqrt(mean(e*e for e in values)), max(map(abs, values))))
    diff = math.remainder(intercepts[1]-intercepts[0], math.tau)
    print(f"delta (electrical rad): dump={diff:.6f}, firmware={delta:.6f}")
    if not failure:
        phase = (origin - (intercepts[0]+diff/2)/k) % (math.tau/poles)
        print(f"offset (mechanical rad): dump={phase:.8f}, firmware={offset:.8f}")
    with path.with_suffix(".cycles.csv").open("w", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(("sweep", "cycle", "count", "mean_e_rad", "rms_e_rad", "peak_abs_e_rad"))
        writer.writerows(rows)


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        analyze(Path(arg))
