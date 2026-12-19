"""Compare locked multitone runs, including bias and current ripple."""
import struct
import sys
from pathlib import Path
import numpy as np
from v49_sweep import analyze

folders = [Path('build/V49L911base'),Path('build/V49L912') if '--valley' in sys.argv else Path('build/V49L911')]
bins=np.array([3,7,17,31,61])
cases=dict(zip('EFCDAB',[-.05,.05,-.2,.2,-.4,.4]))
valley=folders[1].name=='V49L912'
out=['# '+('L9.12' if valley else 'L9.11')+' 过零及补偿退出测试','',
     '锁轴单一角度，五频各 20 mA。每档独立使能，分析末 200 ms。全部数值按原方案 → 候选列出。基波跟踪误差为每个频点复增益与 1 之差的模乘 20 mA，含相位影响。总误差取实测 Iq 与指令差值的 RMS，剩余波动剔除直流及五个注入分量。','',
     '|偏置 A|30 Hz mA|70 Hz mA|170 Hz mA|310 Hz mA|610 Hz mA|总误差 mA|剩余 RMS mA|峰流 A|',
     '|---|---|---|---|---|---|---|---|---|']
results=[]
detail=[]
for name,bias in cases.items():
    if not (folders[1]/(name+'.bin')).exists(): continue
    pair=[]
    for folder in folders:
        g,ft=analyze(folder,name,bias,bins,.02)
        blob=(folder/(name+'.bin')).read_bytes()
        n=int.from_bytes(blob[:4],'little')
        data=np.roll(np.frombuffer(blob,'<f4',offset=4).reshape(-1,4),-n%4096,axis=0)[-4000:].astype(float)
        x,u,y,v=data.T
        assert abs(np.degrees(x.mean())%360-303.75)<.25
        spec=np.fft.rfft(y)
        spec[0]=0
        spec[2*bins]=0
        row=[*abs(g.mean(0)-1)*20,np.sqrt(np.mean((u-y)**2))*1000,np.std(np.fft.irfft(spec))*1000,max(abs(y))]
        pair.append(row)
        detail.append([name,folder.name,bias,np.degrees(x.mean())%360,*abs(g.mean(0)),*np.angle(g.mean(0),deg=True),*abs(g[0]-g[1])])
    results.append(pair)
    out.append(f'|{bias:+.2f}|'+ '|'.join(f'{a:.2f} → {b:.2f}' for a,b in zip(*pair))+'|')

if len(results)==6:
    avg=np.mean(results,axis=0)
    out.append('|平均|'+ '|'.join(f'{a:.2f} → {b:.2f}' for a,b in avg.T)+'|')
    out.extend(['','## 最后一档 +0.4 A 的中断耗时','',
        '单位为 170 MHz 内核周期。峰顶总耗时包含进入中断前的延迟。半周期为 4250 个时钟。此处只记录每组最后一次运行的最大值，不等于所有工况的最坏情况。','',
        '|版本|控制回调|峰顶总耗时|距下一谷底|谷底总耗时|',
        '|---|---|---|---|---|'])
    for folder,label in zip(folders,['原方案','候选']):
        ctrl,peak,valley,*rest=struct.unpack('<9I?3x',(folder/('timB.bin' if valley and folder==folders[1] else 'tim.bin')).read_bytes())
        assert not rest[-1]
        out.append(f'|{label}|{ctrl}|{peak}|{4250-peak}|{valley}|')
    out.extend(['','±0.05 A 档的指令会过零，±0.2 A 档进入过渡区，±0.4 A 档在过渡区和原方案之间往返。每档每版本一次。仅验证了电流指令过零与补偿退出，未执行功率级饱和或大转矩突变。多频激励存在互调可能，尤其需结合两个周期复增益差判断高频数据。'])
    import csv
    with (folders[1]/'frequency.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['case','folder','bias_A','angle_deg']+[f'{item}_{b*10}Hz' for item in ('gain','phase_deg','delta_G') for b in bins])
        w.writerows(detail)
(folders[1]/'results.md').write_text(chr(10).join(out)+'\n',encoding='utf8')
print(*out[6:],sep='\n')


if valley and len(results)==6:
    d=folders[1]
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="800" height="350" font-family="Segoe UI" font-size="14"><rect width="100%" height="100%" fill="white"/>',
         '<text x="28" y="30" font-size="18">Iq tracking RMS (mA)</text><text x="510" y="30" fill="#556887">Baseline</text><text x="630" y="30" fill="#007c71">Valley trial</text>']
    for i,(bias,pair) in enumerate(zip(cases.values(), results)):
        x=42+125*i
        for j,color in enumerate(('#556887','#007c71')):
            value=pair[j][5]
            y=290-value*5
            svg.append(f'<rect x="{x+44*j}" y="{y}" width="40" height="{290-y}" fill="{color}"/><text x="{x+44*j+20}" y="{y-6}" text-anchor="middle">{value:.1f}</text>')
        svg.append(f'<text x="{x+42}" y="320" text-anchor="middle">{bias:+.2f} A</text>')
    (d/'rms.svg').write_text(''.join(svg)+'</svg>',encoding='utf8')
