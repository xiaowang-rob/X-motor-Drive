"""L9.8 locked vector test. Run from xdr-s."""
from pathlib import Path
import numpy as np

root = Path('build/V49L98')
carrier = np.exp(2j*np.pi*70*np.arange(4000)/20000)
dtype = np.dtype([('theta','<f4'),('measured','<f4',2),('ref','<i2',2)])

def analyze(path, deg):
    raw = path.read_bytes()
    n = int.from_bytes(raw[:4], 'little')
    assert len(raw)==65540 and n>=6000
    data = np.roll(np.frombuffer(raw,dtype,offset=4), -n%4096)[-4000:]
    theta = np.unwrap(data['theta'].astype(float))
    y = data['measured'].astype(float)
    u = data['ref']*1e-5
    assert np.isfinite(theta).all() and np.isfinite(y).all()
    assert np.ptp(theta)<.14 and np.linalg.norm(y,axis=1).max()<1
    direction=np.array([np.cos(np.radians(deg)),np.sin(np.radians(deg))])
    ref=(.2+.04*carrier.imag)[:,None]*direction
    assert np.max(abs(u-ref))<1.1e-5
    def tone(x):
        return 2*np.mean(x*carrier.conj())
    along=y@direction
    cross=y@np.array([-direction[1],direction[0]])
    h=tone(along)/tone(u@direction)
    angle=(np.degrees(theta.mean())+deg)%360
    return [angle,abs(h),np.angle(h,deg=True),40*abs(h-1),1000*abs(tone(cross)),1000*np.std(along-.04*(h*carrier).imag),np.ptp(theta)*180/np.pi/14,np.linalg.norm(y,axis=1).max()]

if __name__=='__main__':
    lines=['# L9.8 锁轴矢量方向扫描','',
           '固定转子，d/q 平面从 +d 轴向 +q 轴每隔 30° 取一点。偏置 0.2 A，沿同一方向叠加 70 Hz、40 mA 峰值正弦。每档独立使能 300 ms，使用末 200 ms。记录按 20 kHz 读取，逐帧核对两轴指令。','',
           '定子方向为反馈电角度加指令方向。增益和相位取沿指令方向投影，正交幅值表示垂直于指令方向的 70 Hz 电流。剩余波动扣除沿轴直流和基波。角度波动由电角反馈峰峰值除以极对数估算。','',
           '|d/q 方向 °|定子方向 °|增益|相位 °|基波误差 mA|正交幅值 mA|剩余 RMS mA|估算角度波动 °|峰值 A|',
           '|---|---|---|---|---|---|---|---|---|']
    values=[]
    for deg in range(0,360,30):
        path=root/f'v{deg}.bin'
        if not path.exists():
            continue
        result=analyze(path,deg)
        values.append(result)
        lines.append(f'|{deg}|'+ '|'.join(f'{v:.3f}' for v in result)+'|')
    if len(values)==12:
        a=np.asarray(values)
        h=a[:,1]*np.exp(1j*np.radians(a[:,2]))
        lines.extend(['','## 方向对称性','',
                      '比较两个方向之间的复增益差和相位差。旋转 120° 相当于循环置换三相，180° 对应电流矢量反向。只对本次锁轴角度和电流有效。','',
                      '|间隔|平均复增益差|平均绝对相位差 °|最大绝对相位差 °|',
                      '|---|---|---|---|'])
        for step in (1,2,3,4,5,6):
            other=np.roll(h,step)
            diff=np.abs(np.angle(h/other,deg=True))
            lines.append(f'|{step*30}°|{abs(h-other).mean():.3f}|{diff.mean():.2f}|{diff.max():.2f}|')
        phases=np.cos(np.radians(a[:,0,None]-np.array([0,120,240])))
        dominant=np.argmax(abs(phases),axis=1)
        polarity=phases[np.arange(12),dominant]>0
        lines.extend(['','## 按预计绝对电流最大的相分组','',
                      '由定子指令方向投影到 U、V、W 三个轴，按绝对值最大的相及其符号分类。分组来自指令，未独立测量三相。每相每种符号两个方向。','',
                      '|主相|符号|平均增益|平均滞后 °|平均剩余 RMS mA|',
                      '|---|---|---|---|---|'])
        for phase,label in enumerate(['U','V','W','全部']):
            for positive in (True,False):
                mask=(polarity==positive)&((dominant==phase) if phase<3 else True)
                group=a[mask]
                sign='正' if positive else '负'
                lines.append(f'|{label}|{sign}|{group[:,1].mean():.3f}|{-group[:,2].mean():.2f}|{group[:,5].mean():.2f}|')
        svg=['<svg xmlns="http://www.w3.org/2000/svg" width="980" height="490" viewBox="0 0 980 490">',
             '<rect width="980" height="490" rx="14" fill="#111c2c"/>',
             '<g font-family="Microsoft YaHei, sans-serif" font-size="15" fill="#e5eef8" text-anchor="middle">']
        def text(x,y,label,size=15):
            svg.append(f'<text x="{x}" y="{y}" font-size="{size}">{label}</text>')
        text(490,40,'70 Hz 电流跟踪   /   同一锁轴角度，六对相反方向',24)
        text(490,74,'相位滞后（°）     青色为标注方向，橙色为反向',16)
        top=max(50,10*np.ceil(-a[:,2].min()/10+0.3))
        scale=290/top
        for lag in range(0,int(top)+1,10):
            y=400-lag*scale
            svg.append(f'<path d="M65 {y} H950" stroke="#34465e"/>')
            text(40,y+5,lag)
        for j in range(6):
            cx=140+145*j
            text(cx,428,f'{j*30}° / {180+j*30}°')
            for idx,color,dx in [(j,'#52d6c7',-27),(j+6,'#ffb45d',27)]:
                lag=-a[idx,2]
                height=max(0,lag*scale)
                svg.append(f'<rect x="{cx+dx-23}" y="{400-height}" width="46" height="{height}" fill="{color}" rx="3"/>')
                text(cx+dx,391-height,f'{lag:.1f}')
        text(490,467,'d/q 指令方向    ·    0° 为 +d，90° 为 +q    ·    偏置 0.2 A，扰动峰值 40 mA')
        svg.append('</g></svg>')
        (root/'direction.svg').write_text(chr(10).join(svg),encoding='utf8')
        lines.extend(['','![方向对照](direction.svg)'])
    (root/'vectors.md').write_text('\n'.join(lines)+'\n',encoding='utf8')
    print(*lines[8:],sep='\n')
