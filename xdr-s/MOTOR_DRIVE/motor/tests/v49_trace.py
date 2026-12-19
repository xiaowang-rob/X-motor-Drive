"""L9.2, direct position trace from the 2 kHz position slot."""
from pathlib import Path
import json
import numpy as np

root=Path('build/V49L92')
raw=(root/'trace.bin').read_bytes()
n=int.from_bytes(raw[:4],'little')
assert len(raw)==72804 and 1800<=n<=2600,n
rows=np.frombuffer(raw,dtype='<f4',offset=4).reshape(-1,7)[:n].astype(float)
assert np.isfinite(rows).all()
x,r,i,d,q,u,y=rows.T
p=24*(r-x)
print(n,'PID mismatch, iref mismatch',max(abs(p+i+d-q)),max(abs(u[1:]-q[:-1])))
assert np.allclose(p+i+d,q,atol=1e-6)
assert np.array_equal(u[1:],q[:-1])
signals=np.column_stack([x,p,i,d,q,u,y])
np.savetxt(root/'trace.csv',rows,delimiter=',',header='rad,ref_rad,I_A,D_A,qref_A,iref_A,iq_A',comments='')
out=['# L9.2 直接位置环同步记录','',f'共 {n} 帧，标称 2 kHz。每帧先取电流反馈和已生效的 Iq 指令，再计算位置输出。P 按 24 × 位置误差还原。全程核对 P + I + D 与输出，下一帧电流指令与本帧输出一致。','',
     '以下时间从第一帧起算，幅值为位置主峰处的单边幅值。对每段去均值并加 Hann 窗。相位是实测电流相对同帧信号的相位差，未扣除采样延迟。','',
     '|时间 ms|频率 Hz|位置计数幅值|P mA|I mA|D mA|输出 mA|有效指令 mA|反馈 mA|反馈相对输出 °|反馈相对有效指令 °|',
     '|---|---|---|---|---|---|---|---|---|---|---|']
for start in [500,800,1000]:
    z=signals[start*2:(start+300)*2]
    if len(z)<600: continue
    w=np.hanning(len(z))
    ft=np.fft.rfft((z-z.mean(0))*w[:,None],8192,axis=0)*2/w.sum()
    hz=np.fft.rfftfreq(8192,.0005)
    band=np.flatnonzero((hz>=40)&(hz<=110))
    k=band[np.argmax(abs(ft[band,0]))]
    h=ft[k]
    values=[hz[k],abs(h[0])*16384/(2*np.pi),*abs(h[1:]*1000),np.angle(h[6]/h[4],deg=True),np.angle(h[6]/h[5],deg=True)]
    out.append(f'|{start}～{start+300}|'+ '|'.join(f'{v:.2f}' for v in values)+'|')
if (root/'filter.json').exists():
    alpha=json.loads((root/'filter.json').read_text())['cfalpha']
    freq=hz[k]
    phase=np.angle(alpha/(1-(1-alpha)*np.exp(-2j*np.pi*freq/20000)),deg=True)
    out.extend(['','## 时序核对','',
        f'本次读回 cfalpha 为 {alpha:.6f}。在末窗位置主峰 {freq:.2f} Hz，20 kHz 一阶反馈滤波器本身的理论相移为 {phase:.2f}°。',
        '表中有效指令是位置任务执行前的电流环设定值。电流环每 50 µs 更新一次，两列指令在记录中错开一个 500 µs 采样点，不能当成实际调度延迟。低幅值窗口的相位对噪声敏感。单次闭环记录不足以测定电流环传递函数。'])
(root/'trace.md').write_text(chr(10).join(out)+'\n',encoding='utf8')
print(*out[-3:],sep=chr(10))
