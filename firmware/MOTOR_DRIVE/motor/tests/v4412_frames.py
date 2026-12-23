"""Decode both rs_windows SWD slots. Only complete windows yield quality metrics."""
import csv
import struct
import sys
from pathlib import Path
from statistics import mean, pstdev

FRAME = struct.Struct("<II5fI3HBB")
SIZE = 12 + 800 * FRAME.size
PAIRS = ("UW", "VW", "UV")


def decode(path):
    data = path.read_bytes()
    if len(data) != 2*SIZE:
        raise ValueError("Unexpected SWD size")
    for slot in range(2):
        offset = slot * SIZE
        step, count, period = struct.unpack_from("<III", data, offset)
        if not count:
            continue
        if count > 800 or not period or not 1 <= step <= 14 or (step == 6) != bool(slot):
            raise ValueError("Invalid window header")
        start = offset+12
        rows = []
        for seq, raw, u, v, w, bus, angle, age, a, b, c, pair, sector in FRAME.iter_unpack(
                data[start:start+count*FRAME.size]):
            if pair >= len(PAIRS) or max(a,b,c) > period:
                raise ValueError("Invalid ADC pair or compare")
            ua = (2*a-b-c)*bus/(3*period)
            rows.append((seq, raw & 65535, raw >> 16, PAIRS[pair], sector, a,b,c,
                         bus, ua, u,v,w, angle, age if age != 0xffffffff else None))
        with path.with_suffix(f".step{step}.csv").open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow("sequence adc1 adc2 pair sector ccr_u ccr_v ccr_w bus_V alpha_V U_A V_A W_A angle_rad age_us".split())
            writer.writerows(rows)
        gaps = sum((b[0]-a[0])%2**32 != 1 for a,b in zip(rows,rows[1:]))
        print(f"step={step} frames={count} gaps={gaps} pairs={sorted(set(r[3] for r in rows))}")
        if count == 800 and not gaps:
            i = [r[10] for r in rows]
            print(f"mean={mean(i):.6f} A ripple={pstdev(i):.6f} A "
                  f"drift={mean(i[400:])-mean(i[:400]):.6f} A "
                  f"even-odd={mean(i[::2])-mean(i[1::2]):.6f} A")


if __name__ == "__main__":
    for filename in sys.argv[1:]:
        decode(Path(filename))
