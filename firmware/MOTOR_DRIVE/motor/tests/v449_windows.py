"""Offline local linearity screen. A passing slope is not winding resistance."""
import csv
import sys
from pathlib import Path
from statistics import mean
from v447_staircase import fit, traces


def windows(rows):
    if len(rows) != 14:
        raise ValueError("Incomplete staircase")
    pairs = list(zip(rows[:7], reversed(rows[7:])))
    if any(a[0] != b[0] for a,b in pairs):
        raise ValueError("Mismatched targets")
    for first in range(4):
        for end in range(first+4, 8):
            sub = pairs[first:end]
            up, down = map(list, zip(*sub))
            if any(b[2] <= a[2] for seq in (up, down) for a,b in zip(seq, seq[1:])):
                continue
            slope, rms = fit(up+down)
            if slope <= 0:
                continue
            avg = [(mean([a[2],b[2]]), mean([a[1],b[1]])) for a,b in sub]
            local = [1000*(v-u)/(j-i) for (i,u),(j,v) in zip(avg,avg[1:])]
            direction = 100*abs(fit(up)[0]-fit(down)[0])/slope
            spread = 100*(max(local)-min(local))/slope
            # Drop both directions of one level together.
            jack = [fit([r for k,p in enumerate(sub) if k!=omit for r in p])[0]
                    for omit in range(len(sub))]
            yield dict(first=first+1,last=end,n=len(sub),low_A=avg[0][0],high_A=avg[-1][0],
                       slope_mOhm=slope,rms_mV=rms,direction_pct=direction,spread_pct=spread,
                       omit_min=min(jack),omit_max=max(jack))


def select(candidates, factor=1):
    # Exploratory thresholds, not device acceptance limits.
    ok = [w for w in candidates if w["rms_mV"] <= 2*factor and
          w["direction_pct"] <= 6*factor and w["spread_pct"] <= 15*factor]
    return max(ok, key=lambda w:(w["n"], -w["rms_mV"]), default=None)


def main(folder):
    results = []
    for path in [folder/"v447.log", *(folder/f"V447/board_{i}.bin" for i in (3,4,5))]:
        for model,limit,rows in traces(path):
            ws = list(windows(rows))
            choices = [select(ws,f) for f in (0.8,1,1.2)]
            if model == "fixed":
                assert all(w and w["n"]==7 and abs(w["slope_mOhm"]-90)<0.25 for w in choices)
            print(model,limit,[(w["first"],w["last"],round(w["slope_mOhm"],3)) if w else None
                               for w in choices])
            for w in ws:
                results.append(dict(model=model,limit=limit,**w,strict=w is choices[0],
                                    base=w is choices[1],loose=w is choices[2]))
    with (folder/"V447/windows.csv").open("w",newline="") as out:
        writer = csv.DictWriter(out,fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
