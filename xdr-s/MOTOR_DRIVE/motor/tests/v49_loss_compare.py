from v49_vector import analyze
from pathlib import Path
import numpy as np
base=Path('build/V49L98')
test=Path('build/V49L910')
lines=['# L9.10 受限补偿实机对照','',
       '沿用 L9.8 同一锁轴角度的基线。每方向 0.2 A 直流偏置、70 Hz 和 40 mA 峰值扰动，取末 200 ms。每项按基线 → 候选列出。基波误差是反馈与指令复数幅值之差的模，正交值是垂直于指令方向的 70 Hz 峰值，剩余 RMS 已扣除直流与沿轴基波。','',
       '|方向 °|增益|滞后 °|基波误差 mA|正交 mA|剩余 RMS mA|',
       '|---|---|---|---|---|---|']
rows=[]
for deg in range(0,360,30):
    f=f'v{deg}.bin'
    if not (test/f).exists():continue
    a=np.array([analyze(folder/f,deg) for folder in [base,test]])
    assert abs(a[0,0]-a[1,0])<3
    a[:,2]*=-1
    rows.append(a)
    lines.append(f'|{deg}|'+ '|'.join(f'{x:.3f} → {y:.3f}' for x,y in a[:,1:6].T)+'|')
if len(rows)==12:
    r=np.array(rows)
    for name,values in [('平均',r.mean(0)),('最大',r.max(0))]:
        lines.append('|'+name+'|'+ '|'.join(f'{x:.3f} → {y:.3f}' for x,y in values[:,1:6].T)+'|')
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="960" height="520" viewBox="0 0 960 520">',
         '<rect width="960" height="520" rx="12" fill="#111c2c"/>',
         '<g font-family="Microsoft YaHei, sans-serif" fill="#e5eef8" font-size="14" text-anchor="middle">']
    def label(x,y,msg,size=14):
        svg.append(f'<text x="{x}" y="{y}" font-size="{size}">{msg}</text>')
    label(480,36,'L9.10     70 Hz 锁轴电流跟踪对照',22)
    for j,color in enumerate(['#ffa965','#51d4c2']):
        svg.append(f'<rect x="{320+180*j}" y="56" width="16" height="16" rx="3" fill="{color}"/>')
        label(395+j*180,70,['现有补偿','受限补偿'][j],16)
    for index,title,start,limit in [(2,'相位滞后 (°)',112,50),(3,'基波误差 (mA)',312,30)]:
        label(145,start-10,title,16)
        for tick in range(0,limit+1,10):
            y=start+140-140*tick/limit
            svg.append(f'<path d="M65 {y}H935" stroke="#35455a"/>')
            label(42,y+5,tick)
        for k in range(12):
            cx=105+k*72
            label(cx,start+162,f'{k*30}°')
            for j,color in enumerate(['#ffa965','#51d4c2']):
                val=r[k,j,index]
                h=140*val/limit
                svg.append(f'<rect x="{cx-23+24*j}" y="{start+140-h}" width="21" height="{h}" rx="2" fill="{color}"/>')
    label(480,505,'指令矢量方向     ·     同一锁轴位置     ·     偏置 0.20 A，正弦峰值 40 mA')
    svg.append('</g></svg>')
    (test/'compare.svg').write_text(chr(10).join(svg),encoding='utf8')
    lines.extend(['','![方向对照](compare.svg)'])
    for j in (2,3,4,5):
        print('metric',j,'improved',int(sum(r[:,1,j]<r[:,0,j])),'change %',round(100*(r[:,1,j].mean()/r[:,0,j].mean()-1),2))
    lines.extend(['','各方向各一次，尚未验证自由转动、其他电机、跨母线电压和较大电流。'])
(test/'compare.md').write_text('\n'.join(lines)+'\n',encoding='utf8')
print(*lines[6:],sep='\n')
