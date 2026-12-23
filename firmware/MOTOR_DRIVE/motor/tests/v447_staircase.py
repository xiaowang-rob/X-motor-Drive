"""Compare DC staircase slopes from test_motor logs or a completed SWD rs_trace dump."""
import csv
import math
from pathlib import Path
import struct
import sys


def traces(path):
    if path.suffix == ".bin":
        data = path.read_bytes()
        count, limit, peak = struct.unpack_from("<Iff", data)
        if len(data) != 292 or count != 14 or not (3 <= limit <= 5 and 0 < peak < limit):
            raise ValueError("Invalid or incomplete rs_trace")
        yield "bench", limit, list(struct.iter_unpack("<5f", data[12:]))
    else:
        groups = {}
        for line in path.read_text().splitlines():
            if line.startswith("RS_POINT "):
                _, model, limit, index, *point = line.split()
                rows = groups.setdefault((int(model), int(limit)), [])
                if len(rows) != int(index):
                    raise ValueError("Point order")
                rows.append(tuple(map(float, point)))
        if len(groups) != 6:
            raise ValueError("Incomplete host test")
        for (model, limit), rows in groups.items():
            yield ("fixed", "nonlinear")[model], limit, rows


def fit(rows):
    current = sum(r[2] for r in rows)/len(rows)
    voltage = sum(r[1] for r in rows)/len(rows)
    slope = sum((i-current)*(u-voltage) for _,u,i,_,_ in rows)/sum((r[2]-current)**2 for r in rows)
    rms = math.sqrt(sum(((i-current)*slope+voltage-u)**2 for _,u,i,_,_ in rows)/len(rows))
    return slope*1000, rms*1000


def analyze(path):
    output = []
    for model, limit, rows in traces(path):
        if len(rows) != 14:
            raise ValueError("Incomplete sweep")
        for n, (target,u,i,ripple,drift) in enumerate(rows):
            expected = limit*(0.15+0.1*min(n,13-n))
            if not (abs(target-expected)<1e-5 and 0<u<0.7 and abs(i-target)<=0.15
                    and 0<=ripple<=0.15 and abs(drift)<=0.08):
                raise ValueError(f"Invalid step {n}")
        for label, points in (("all",rows), ("upper",rows[4:10])):
            slope, rms = fit(points)
            up = fit(points[:len(points)//2])[0]
            down = fit(points[len(points)//2:])[0]
            if model == "fixed" and abs(slope-90)>0.25:
                raise ValueError("Fixed drop regression")
            output.append((model,limit,label,slope,rms,up,down))
            print(model, limit, label, round(slope,3), round(rms,3))
    with path.with_suffix(".fits.csv").open("w",newline="") as out:
        writer = csv.writer(out)
        writer.writerow("model limit_A region slope_mOhm rms_mV up_mOhm down_mOhm".split())
        writer.writerows(output)


if __name__ == "__main__":
    for filename in sys.argv[1:]:
        analyze(Path(filename))
