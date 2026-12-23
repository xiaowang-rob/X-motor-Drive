"""L9 hold analysis. Estimate PID harmonics, not individual 2 kHz samples."""
from pathlib import Path
import numpy as np

root=Path('build/V49L91')
report=['# L9 首点保持的频域对照','',
        '取指令记录后 800～1149 ms 的 1 kHz 数据，在 40～110 Hz 选位置主峰。用 2 kHz 离散 PID 的频率响应估算该频点的指令幅值。相位残差是实测 Iq 相对估算指令的相位差，包含采样与电流环影响。不能由此单独辨识纯延迟。','',
        '|组|主峰 Hz|位置幅值 计数|估算 D mA|估算 PID mA|实测 Iq mA|相位残差 °|Iq 相对负位置 °|',
        '|---|---|---|---|---|---|---|---|']
for file in sorted(root.glob('[RS]*.cmd.npy')):
    name=file.name.split('.')[0]
    start=int(np.load(file)[0,0])
    a=np.load(root/(name+'.npy'))[start+800:start+1150]
    if len(a)!=350 or not np.all(np.diff(a[:,0])==1):
        continue
    signals=a[:,1:]-a[:,1:].mean(0)
    w=np.hanning(len(a))
    bins=np.fft.rfftfreq(4096,.001)
    ft=np.fft.rfft(signals*w[:,None],4096,axis=0)*2/w.sum()
    band=np.flatnonzero((bins>=40)&(bins<=110))
    j=band[abs(ft[band,0]).argmax()]
    x,_,iq=ft[j]
    dt=.0005
    z=np.exp(-2j*np.pi*bins[j]*dt)
    kd=.1 if name.startswith('R') else .06
    d=-kd/dt*.5*(1-z)/(1-.5*z)*x
    predicted=-24*x-360*dt*x/(1-z)+d
    values=[bins[j],abs(x)*16384/(2*np.pi),1000*abs(d),1000*abs(predicted),
            1000*abs(iq),np.angle(iq/predicted,deg=True),np.angle(-iq/x,deg=True)]
    report.append(f'|{name}|'+ '|'.join(f'{v:.2f}' for v in values)+'|')
(root/'hold.md').write_text(chr(10).join(report)+chr(10),encoding='utf8')
print(*report[5:],sep=chr(10))
