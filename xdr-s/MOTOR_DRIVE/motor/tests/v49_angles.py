"""Compare 70 Hz locked-rotor trials, accounting for electrical angle wrap."""
from v49_compare import root, cases, measure
import numpy as np

out = ['# L9.7 两个锁轴位置的 70 Hz 对照','',
       '同一电机，14 极对。偏置上叠加峰值 40 mA 正弦。每次 300 ms，分析后 200 ms。电角变化按新旧机械角差乘 14，折回 ±180°。角度取各次通电期间均值。','',
       '|方案|偏置 A|原角 °|新角 °|电角变化 °|原相位 °|新相位 °|新增益|新基波误差 mA|新总误差 mA|',
       '|---|---|---|---|---|---|---|---|---|---|']
summary=[]
pairs=[]
biases=list(cases.values())
opposite=[biases.index(-v) for v in biases]
for label,old,new in [('现有','V49L95','V49L97base'),('关闭','V49L96off','V49L97off'),('指令','V49L96ref','V49L97ref')]:
    first=[]
    second=[]
    for key,bias in cases.items():
        file=root/new/(key+'.bin')
        if not file.exists():
            continue
        a=measure(root/old/file.name,bias)
        b=measure(file,bias)
        delta=((b[0]-a[0])*14+180)%360-180
        assert abs(b[0]%360-303.794)<.25
        first.append(a)
        second.append(b)
        out.append(f'|{label}|{bias:+.2f}|{a[0]%360:.3f}|{b[0]%360:.3f}|{delta:.2f}|{a[2]:.1f}|{b[2]:.1f}|{b[1]:.3f}|{b[3]:.2f}|{b[5]:.2f}|')
    if len(second)==6:
        def gain(rows):
            a=np.asarray(rows)
            return a[:,1]*np.exp(1j*np.radians(a[:,2]))
        old_h,new_h=gain(first),gain(second)
        same=abs(new_h-old_h)
        reverse=abs(new_h-old_h[opposite])
        mid=np.isclose(np.abs(biases),.2)
        pairs.append(f'|{label}|{same.mean():.3f}|{reverse.mean():.3f}|{same[mid].mean():.3f}|{reverse[mid].mean():.3f}|')
        for pos,rows in [('原',first),('新',second)]:
            avg=np.mean(rows,axis=0)[[3,5,8,9]]
            summary.append(f'|{label}|{pos}|'+ '|'.join(f'{v:.2f}' for v in avg)+'|')
out.extend(['','## 六档等权平均','',
            '|方案|锁轴点|基波误差 mA|总误差 RMS mA|剩余低于 1 kHz mA|剩余 1 kHz 及以上 mA|',
            '|---|---|---|---|---|---|',*summary,'',
            '## 正负偏置配对','',
            '以 70 Hz 反馈与指令的复数比作为增益。表中为新旧位置增益差的模取平均，越小越接近。反号配对指新位置 +I 对原位置 −I，反之亦然。','',
            '|方案|六档同号|六档反号|±0.2 A 同号|±0.2 A 反号|','|---|---|---|---|---|',*pairs,'',
            '基波误差为反馈与指令复数幅值相减后的模，剩余波动去掉均值和基波。两位置接近电角反相，不能代表整个电周期。每种方案每档一次。'])
(root/'V49L97'/'angles.md').write_text('\n'.join(out)+'\n',encoding='utf8')
print(*out[5:],sep='\n')

# Plot only complete comparisons. Positive heights denote phase lag.
if len(summary)==6:
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="990" height="430" viewBox="0 0 990 430">',
         '<rect width="990" height="430" rx="12" fill="#111c2c"/>',
         '<g font-family="Microsoft YaHei, sans-serif" fill="#dce8f6" font-size="15">']
    def label(x,y,msg,anchor='middle',size=15):
        svg.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}">{msg}</text>')
    label(32,40,'70 Hz 相位滞后（°）  ·  锁轴对照','start',22)
    colors=['#52d6c7','#ffb45d']
    for j,title in enumerate(['原位置 33.87°','新位置 303.79°']):
        x=592+j*181
        svg.append(f'<rect x="{x}" y="26" width="14" height="14" fill="{colors[j]}"/>')
        label(x+22,39,title,'start')
    for k,(title,old,new) in enumerate([('实测电流补偿','V49L95','V49L97base'),('关闭软件补偿','V49L96off','V49L97off'),('指令电流补偿','V49L96ref','V49L97ref')]):
        cx=175+320*k
        label(cx,86,title,'middle',18)
        for y in range(0,51,10):
            h=342-y*4.4
            svg.append(f'<path d="M{cx-120} {h}h250" stroke="#34465e"/>')
            label(cx-127,h+5,y,'end',12)
        for i,key in enumerate('CD'):
            c=cx-57+i*124
            label(c,368,['−0.2 A','+0.2 A'][i])
            for j,folder in enumerate([old,new]):
                value=-measure(root/folder/(key+'.bin'),cases[key])[2]
                x=c-24+j*48
                svg.append(f'<rect x="{x-20}" y="{342-value*4.4}" width="40" height="{value*4.4}" rx="3" fill="{colors[j]}"/>')
                label(x,333-value*4.4,f'{value:.1f}')
    label(495,408,'两锁轴点相差约 179° 电角度    ·    扰动峰值 40 mA    ·    每柱一次，分析末 14 个周期')
    svg.append('</g></svg>')
    (root/'V49L97'/'phase.svg').write_text('\n'.join(svg),encoding='utf8')
    path=root/'V49L97'/'angles.md'
    path.write_text(out[0]+'\n\n![相位对照](phase.svg)\n'+'\n'.join(out[1:])+'\n',encoding='utf8')
