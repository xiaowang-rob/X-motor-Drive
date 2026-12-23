"""L9.6 paired comparisons at one locked angle; run from xdr-s."""
from pathlib import Path
import numpy as np

root = Path('build')
dest = root/'V49L96off'
cases = dict(zip('ABCDEF',[-.4,.4,-.2,.2,-.05,.05]))
variants = {'现有':'V49L95','关闭':'V49L96off','指令':'V49L96ref'}
t = np.arange(4000)/20000
carrier = np.exp(2j*np.pi*70*t)
def measure(path, bias):
    raw = path.read_bytes()
    count = int.from_bytes(raw[:4],'little')
    assert len(raw)==65540 and count>=6000
    rows = np.frombuffer(raw,dtype='<f4',offset=4).reshape(-1,4)
    x,u,y,v = np.roll(rows,-count%4096,axis=0)[-4000:].astype(float).T
    assert np.isfinite([x,u,y,v]).all() and np.ptp(x)<.01 and max(abs(y))<1
    assert np.allclose(u,bias+.04*carrier.imag,atol=1e-5)
    def tone(a):
        return 2*np.mean(a*carrier.conj())
    h = tone(y)/tone(u)
    split = 2*(y*carrier.conj()).reshape(2,-1).mean(1)/tone(u)
    residual = y-y.mean()-(tone(y)*carrier).real
    # 200 ms spans exactly 14 cycles. Parseval includes Nyquist only once.
    power = abs(np.fft.rfft(residual)/len(residual))**2
    power[1:-1] *= 2
    assert np.isclose(power.sum(), np.mean(residual**2), atol=1e-12)
    low = np.sqrt(power[:200].sum())
    high = np.sqrt(power[200:].sum())
    return np.array([np.degrees(x.mean()),abs(h),np.angle(h,deg=True),
                     abs(h-1)*40,1000*np.std(residual),1000*np.sqrt(np.mean((y-u)**2)),
                     abs(split[0]-split[1]),1000*abs(tone(v)),1000*low,1000*high])

if __name__ == '__main__':
    lines = ['# L9.6 锁轴补偿对照','',
             '70 Hz、40 mA 峰值。每档取最后 200 ms 共 14 周期。现有方案用实测相电流，指令方案按 Iq 指令和电角度换算相电流。两者补偿均为 100 ns、0.4 A 线性过渡。关闭组只关闭软件补偿。','',
             '基波误差为反馈与指令的复数幅值之差的模。剩余波动是去掉均值和 70 Hz 基波的反馈 RMS，含谐波和噪声。总误差为反馈减指令的 RMS，含直流偏差。ΔG 为前后两个 100 ms 段的复增益差的模。','',
             '|偏置 A|方案|角度 °|增益|相位 °|基波误差 mA|剩余波动 mA|总误差 mA|ΔG|Uq mV|剩余低于 1 kHz mA|剩余 1 kHz 及以上 mA|',
             '|---|---|---|---|---|---|---|---|---|---|---|---|']
    summary={label:[] for label in variants}
    for case,bias in cases.items():
        ref=measure(root/'V49L95'/(case+'.bin'),bias)
        for label,folder in variants.items():
            path=root/folder/(case+'.bin')
            if not path.exists():
                continue
            result=measure(path,bias)
            summary[label].append(result)
            assert abs(result[0]-ref[0])<.05, path
            lines.append(f'|{bias:+.2f}|{label}|'+ '|'.join(f'{v:.3f}' for v in result)+'|')
        check=root/'V49L95'/('baseline'+case+'.bin')
        if check.exists():
            lines.append(f'|{bias:+.2f}|复测|'+ '|'.join(f'{v:.3f}' for v in measure(check,bias))+'|')
    if all(len(rows)==6 for rows in summary.values()):
        lines.extend(['','## 六档等权算术平均','',
                      '|方案|基波误差 mA|剩余波动 mA|总误差 mA|低于 1 kHz mA|1 kHz 及以上 mA|',
                      '|---|---|---|---|---|---|'])
        for label,rows in summary.items():
            means=np.mean(rows,axis=0)[[3,4,5,8,9]]
            lines.append('|'+label+'|'+'|'.join(f'{v:.2f}' for v in means)+'|')
    lines.extend(['','各偏置只覆盖一个锁轴位置，未在不同电机或不同母线电压下复测。Iq 是板上滤波反馈，Uq 是调制前指令。'])
    (dest/'compare.md').write_text(chr(10).join(lines)+'\n',encoding='utf8')
    print(*lines[8:-2],sep=chr(10))
