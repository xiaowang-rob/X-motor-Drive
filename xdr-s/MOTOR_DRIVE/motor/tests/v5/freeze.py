"""One-time extraction from archived board dumps. No board or simulator needed."""
import csv
import json
from pathlib import Path
import struct
import numpy as np

HERE = Path(__file__).resolve().parent
BUILD = HERE.parents[3] / "build"


def export(dest):
    p = json.loads((BUILD/"V465B/before.json").read_text())
    with (dest/"steps.csv").open("x", newline="") as f:
        out = csv.writer(f)
        out.writerow("run,split,R,L,coef,target,bus,k,iq,uq,raw_q,pwm_q,comp_q".split(","))
        for version, count, stride in [("V462", 12, 1), ("V465B", 24, 3)]:
            for i in range(0, count, stride):
                path = BUILD/version/f"step{i:02d}.bin"
                meta = json.loads(path.with_suffix(".json").read_text())
                assert meta["auto"] == meta["final"] == [0]*6 and meta["done"] == [0,2,200]
                a = np.array(list(struct.iter_unpack("<12f8H", path.read_bytes())))
                assert a.shape == (200,20) and np.isfinite(a).all()
                assert np.array_equal(a[2:,12:15], a[:-2,16:19])
                t = meta["target"]
                start = np.flatnonzero(a[:,1])[0]
                assert start > 0 and np.count_nonzero(a[:,1]) == 80
                assert (a[start:start+80,1] == t).all()
                if version == "V462":
                    r, l = .07501626, 8.989078e-6
                    coef, split = (.5,"fit") if i%2 else (.44,"gain")
                else:
                    r, l, coef, split = p["motor_rs"], p["motor_lq"], .5, "other"
                for j in range(start-1,start+160):
                    u,v,w = a[j,9:12]
                    ang = a[j-1,6]
                    raw = (v-w)/np.sqrt(3)*np.cos(ang)-(2*u-v-w)/3*np.sin(ang)
                    # Project the three preloads and the baseline software correction.
                    axis = -np.sin(a[j,6] + np.array([0, -2*np.pi/3, 2*np.pi/3]))
                    pwm = (2/3)*a[j,8]*np.dot(axis,a[j,16:19])/4249
                    comp = (2/3)*a[j,8]*.002*np.dot(axis,np.clip(a[j,9:12]/.4,-1,1))
                    out.writerow([version+"_"+path.stem,split,r,l,coef,t,round(a[j,8],6),
                                  j-start,*[f"{x:.9g}" for x in (a[j,3],a[j,5],raw,pwm,comp)]])
    with (dest/"flux.csv").open("x", newline="") as f:
        out = csv.writer(f)
        out.writerow(["run","speed_e","voltage"])
        for path in sorted((BUILD/"V4515").glob("*.fit")):
            for x,y in np.fromfile(path,"<f4").reshape(12,2):
                out.writerow([path.stem,x,y])


if __name__ == "__main__":
    export(HERE)
