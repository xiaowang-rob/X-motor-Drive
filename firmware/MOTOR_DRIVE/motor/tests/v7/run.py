"""Run from xdr-s with native GCC on PATH. No device access."""
import csv
import sys
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
OUT = ROOT/'build/V7'
OUT.mkdir(exist_ok=True, parents=True)
motor = ROOT/'MOTOR_DRIVE/motor'
sources = sorted(p for p in motor.glob('*/*.c') if p.parent.name != 'tests')
with TemporaryDirectory(dir=OUT) as tmp:
    exe = Path(tmp)/'motion.exe'
    common = ['gcc','-std=c11','-O2','-Wall','-Wextra','-Werror',
                    '-DMATH_BACKEND=MATH_BACKEND_LIBM','-I','BSP/math','-I','BSP/mcu',
                    '-I','MOTOR_DRIVE/abs','-I','MOTOR_DRIVE/protocol','-I',motor,
                    '-I','MOTOR_DRIVE/utils',motor/'mc_motor.c','MOTOR_DRIVE/utils/tune_common.c',
                    *sources]
    for src in (HERE.parent/'test_motor.c',HERE/'motion.c'):
        subprocess.run([*common,src,'-lm','-o',exe],check=True,cwd=ROOT)
        if src.parent != HERE:
            log = subprocess.run([exe],check=True,cwd=tmp,stdout=subprocess.PIPE,text=True)
            print(log.stdout.splitlines()[-1])
    if sys.argv[1:] not in ([], ['--axes']):
        raise SystemExit('usage: run.py [--axes]')
    axes_only = sys.argv[1:] == ['--axes']
    result = subprocess.run([exe, *sys.argv[1:]],check=True,cwd=tmp,text=True,stdout=subprocess.PIPE)
    axes = np.loadtxt(Path(tmp)/'axes.csv',delimiter=',',skiprows=1)
    if axes.shape != (1152,15) or not np.isfinite(axes).all():
        raise ValueError('invalid position sweep')
    for b in axes.reshape(12,96,15):
        print('axis',b[0,0],sum(b[:,10]>.2),np.median(b[:,[6,7,13]],axis=0),b[:,[10,11,13]].max(axis=0))
    # Regression bounds for these specific simulated configurations only.
    axes = axes.reshape(12,96,15)
    if (axes[:2,:,10].max()>.16 or axes[:2,:,7].max()>.04
            or axes[6:8,:,10].max()>.20 or axes[4:6,:,13].max()>.1):
        raise ValueError('axis response regression')
    for name in ('axes.csv','axes_wave.csv'):
        (Path(tmp)/name).replace(OUT/name)
    if axes_only:
        sys.exit(0)
    rows = list(csv.reader(result.stdout.splitlines()))
    data = np.array(rows[1:],dtype=float)
    wave = Path(tmp)/'wave.csv'
    if data.shape != (4320,23) or not np.isfinite(data).all():
        raise ValueError('invalid sweep')
    cases = data.reshape(15,48,6,23)
    if not np.all(cases[:,:,:,9:11] == cases[:,:,:1,9:11]):
        raise ValueError('load changed pre-step results')
    if not np.any(data[:,17]>0) or np.any(data[:,16]>data[:,20]):
        raise ValueError('current limit coverage')
    old, rated = cases[:3], cases[3:6]
    if not np.array_equal(old[:,:,:,:9],rated[:,:,:,:9]):
        raise ValueError('mismatched plants')
    free = old[:,:,:,16] < 1.99999
    if not np.array_equal(old[free,:20],rated[free,:20]):
        raise ValueError('unexpected change below 2 A')
    if (np.max(cases[4,:,4,11])>2.1 or np.median(cases[9,:,3,19])>.08
            or np.median(cases[12, cases[12,:,4,3]==1,4,9])>.06):
        raise ValueError('speed response regression')
    for block in cases:
        b = block[:,3]
        print('kp ki cap trial', b[0,[7,8,20,21]], 'heavy median stop, error, unload',
              np.median(b[:,[19,12,13]],axis=0),'max vector',block[:,:,22].max())
    (OUT/'comparison.csv').write_text(result.stdout)
    wave.replace(OUT/'wave.csv')

