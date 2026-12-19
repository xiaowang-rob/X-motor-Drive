"""L9.3 passive position-hold measurements. Run from xdr-s."""
import json
from pathlib import Path
import numpy as np

root=Path('build/V49L93')
report=['# L9.3 位置保持期间的电流跟踪','',
        '取释放前最后 4096 帧，标称 20 kHz。去均值并加 Hann 窗，在 40～110 Hz 选位置主峰。有效窗长 204.8 ms，频率分辨率约 4.9 Hz。速度峰值来自 USB 最后 101 个点。','',
        '|记录|起点 °|峰速 rad/s|主峰 Hz|指令 mA|反馈 mA|相位差 °|Uq mV|RL mV|反电势 mV|残差 mV|',
        '|---|---|---|---|---|---|---|---|---|---|---|']
previous=0
for name,file in [('R2','trace.bin'),('R4','repeat.bin')]:
    raw=(root/file).read_bytes()
    n=int.from_bytes(raw[:4],'little')
    assert len(raw)==65540 and 4096<=n-previous<=80000,n
    a=np.roll(np.frombuffer(raw,dtype='<f4',offset=4).reshape(-1,4),-n%4096,axis=0).astype(float)
    assert np.isfinite(a).all()
    x,u,y,v=a.T
    p=json.loads((root/'filter.json').read_text())
    dt=1/20000
    e=u-y
    res=np.diff(v)-p['qclkp']*np.diff(e)-dt*p['qclki']*e[:-1]
    np.savetxt(root/(name+'.csv'),a,delimiter=',',header='position_rad,iq_ref_A,iq_A,uq_V',comments='')
    elapsed=(n-previous)*dt
    previous=n
    assert max(abs(res)) < 1e-6
    print(n, 'duration',elapsed,'range',np.ptp(a,axis=0),'PI residual V',np.percentile(abs(res),[50,99,100]))

    def harmonic(data,t,f):
        w=np.hanning(len(data))
        return (w*np.exp(-2j*np.pi*f*t))@(data-data.mean(0))*2/w.sum()

    t=np.arange(len(a))*dt
    hz=np.fft.rfftfreq(65536,dt)
    band=np.flatnonzero((hz>=40)&(hz<=110))
    freq=hz[band[np.argmax(abs(np.fft.rfft((x-x.mean())*np.hanning(len(a)),65536)[band]))]]
    h=harmonic(a,t,freq)
    dec=np.array([harmonic(a[j::10],t[j::10],freq) for j in range(10)])
    angle=np.angle(dec[:,2]/dec[:,1],deg=True)
    print(freq,abs(h),np.angle(h/h[1],deg=True),angle)

    pole_pairs=14
    omega=2*np.pi*freq
    alpha=p['cfalpha']
    filt=alpha/(1-(1-alpha)*np.exp(-1j*omega*dt))
    rl=(p['motor_rs']+1j*omega*p['motor_lq'])*h[2]/filt
    emf=1j*omega*pole_pairs*p['motor_psif']*h[0]
    print("mV RL, emf, residual",np.round(np.abs([rl,emf,h[3]-rl-emf])*1000,3))

    log=np.load(root/(name+'.npy'))
    j,x0,y0=np.load(root/(name+'.cmd.npy'))[0]
    z=log[int(j):]
    assert np.all(np.diff(z[:,0])==1) and abs(x.mean()-y0)<.002
    assert abs(elapsed-len(log)*.001)<.04
    print(name,'peak velocity',max(abs(z[-101:,2])),'max err deg',np.degrees(max(abs(z[-101:,1]-y0))))
    values=[np.degrees(x0),max(abs(z[-101:,2])),freq,abs(h[1])*1000,abs(h[2])*1000,np.angle(h[2]/h[1],deg=True),abs(h[3])*1000,abs(rl)*1000,abs(emf)*1000,abs(h[3]-rl-emf)*1000]
    report.append('|'+name+'|'+'|'.join(f'{v:.3f}' for v in values)+'|')
report.extend(['','Uq 为调制前的电压指令。以读回的 R、Lq、磁链和 14 极对估算 RL 压降与反电势，按复数相减求残差。未测端电压，未建模 d 轴耦合、PWM、逆变器及角度量化。该残差不能直接归因于死区。闭环相位差不能单独用于测定电流环带宽。'])
(root/'current.md').write_text(chr(10).join(report)+'\n',encoding='utf8')

