"""Run from xdr-s after redirecting v47l74_scan stdout to build/v47l74.csv."""
import sys
import numpy as np

rows = np.genfromtxt(sys.argv[1] if len(sys.argv)>1 else "build/v47l74.csv",
                     delimiter=",", names=True).reshape(54, 256)
a, b = rows[:, :128], rows[:, 128:][:, ::-1]
assert np.all(a["dir"] == 1) and np.all(b["dir"] == -1)
for r in (a, b):
    assert np.all(r["index"] == np.arange(1,129))
    assert all(
        np.isfinite(r[k]).all() for k in r.dtype.names)
for k in rows.dtype.names[:5]:
    assert np.all(rows[k] == rows[k][:,:1])
ok = (rows["err"] <= np.deg2rad(.5)) & (rows["velocity"] <= .15)
valid = ok[:,:128] & ok[:,128:][:,::-1]
avg = (a["amp"] + b["amp"])/2
x = a["index"] * np.pi/64
target = a["cog"]*(np.sin(24*x)+.35*np.cos(28*x))
# Include failed points deliberately to quantify blind whole-map learning.
rms = np.sqrt(np.mean((avg-target)**2,axis=1))*1000
print("mode friction cog distortion paired% complete/3 blind_RMSE_mA_by_gain_100_500_2000")
for i in range(2):
    for j in range(3):
        for k in range(3):
            idx = np.arange(3)*9+i*27+j*3+k
            print(i, *[a[key][idx[0],0] for key in ("friction","cog","distortion")],
                  round(valid[idx].mean()*100,1),valid[idx].all(axis=1).sum(),rms[idx].round(2))

for mode in (0,1):
    mask = (a["pvc"][:,0] == mode) & (a["cog"][:,0] > 0)
    print("mode",mode,"complete with disturbance",valid[mask].all(axis=1).sum(),"/",mask.sum())
    print("peak command A", rows["peak"][mask].max())
