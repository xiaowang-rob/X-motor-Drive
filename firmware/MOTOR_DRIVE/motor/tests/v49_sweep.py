from pathlib import Path
import numpy as np
def analyze(root,name,bias,bins,amplitude):
    raw=(root/(name+'.bin')).read_bytes()
    count=int.from_bytes(raw[:4],'little')
    assert len(raw)==65540 and count>=6000
    a=np.roll(np.frombuffer(raw,dtype='<f4',offset=4).reshape(-1,4),-count%4096,axis=0)[-4000:].astype(float)
    assert np.isfinite(a).all()
    k=np.arange(len(bins))
    wave=bias+amplitude*np.sin(2*np.pi*(np.outer(np.arange(2000)/2000,bins)+k*(k+1)/10)).sum(1)
    print(name,count,'peak angle, iq, cmd error',np.ptp(a[:,0]),max(abs(a[:,2])),max(abs(a[:,1]-np.tile(wave,2))))
    assert np.ptp(a[:,0])<.01 and max(abs(a[:,2]))<1
    assert np.allclose(a[:,1],np.tile(wave,2),atol=1e-5)
    ft=np.fft.rfft(a.reshape(2,2000,4),axis=1)[:,bins,:]/1000
    g=ft[:,:,2]/ft[:,:,1]
    print(abs(g.mean(0)).round(3),np.angle(g.mean(0),deg=True).round(1),abs(g[0]-g[1]).round(3))
    return g,ft
if __name__=='__main__':
    root=Path('build/V49L94')
    out=['# L9.4 锁轴小信号测试','',
         '20 kHz 电流环，五个频率同时注入，每个分量峰值 20 mA。每次 300 ms，舍弃首周期。只分析已逐样本核对指令的最后两个 100 ms 周期。两周期的复数增益取平均后再求幅值和相位。ΔG 是两个周期复数增益之差的模，越大说明短时重复性越差。','',
         '|记录|偏置 A|频率 Hz|增益|相位 °|ΔG|反馈幅值 mA|',
         '|---|---|---|---|---|---|---|']
    for name,bias in zip('ABCDEF',[-.4,.4,-.2,.2,-.05,.05]):
        if not (root/(name+'.bin')).exists():
            continue
        bins=np.array([3,7,17,31,61])
        g,_=analyze(root,name,bias,bins,.02)
        for f,h,diff in zip(bins*10,g.mean(0),abs(g[0]-g[1])):
            out.append(f'|{name}|{bias:+.2f}|{f}|{abs(h):.3f}|{np.angle(h,deg=True):.1f}|{diff:.3f}|{20*abs(h):.2f}|')
    out.extend(['','每档只做一次，不能以两个周期推断跨次再现性。多频激励在非线性系统中可能出现互调。±0.05 A 偏置会过零。幅值低或 ΔG 接近增益时，相位仅供参考。'])
    (root/'sweep.md').write_text(chr(10).join(out)+'\n',encoding='utf8')


    root=Path('build/V49L95')
    out=['# L9.5 锁轴单频对照','',
         '70 Hz，峰值 40 mA，直流偏置绝对值均大于扰动幅值。每次 300 ms，只分析最后 200 ms。每段 100 ms 覆盖 7 个完整周期。ΔG 是两个分段复数增益之差的模。','',
         '|记录|偏置 A|增益|相位 °|ΔG|反馈幅值 mA|Uq 幅值 mV|Uq/Iq 实部 Ω|Uq/Iq 虚部 Ω|',
         '|---|---|---|---|---|---|---|---|---|']
    for name,bias in zip('ABCDEF',[-.4,.4,-.2,.2,-.05,.05]):
        if not (root/(name+'.bin')).exists():
            continue
        g,ft=analyze(root,name,bias,np.array([7]),.04)
        h=g.mean()
        v=ft[:,:,3].mean()
        z=v/ft[:,:,2].mean()
        out.append(f'|{name}|{bias:+.2f}|{abs(h):.3f}|{np.angle(h,deg=True):.1f}|{abs(g[0,0]-g[1,0]):.3f}|{40*abs(h):.2f}|{1000*abs(v):.2f}|{z.real:.3f}|{z.imag:.3f}|')
    out.extend(['','Uq 是调制前指令，Iq 是滤波后的反馈。比值包含逆变器、采样和控制链路影响，不能用作绕组电阻。单一锁轴角度下各偏置各一次，未测端电压或相电流外部基准。'])
    (root/'tone.md').write_text(chr(10).join(out)+'\n',encoding='utf8')

