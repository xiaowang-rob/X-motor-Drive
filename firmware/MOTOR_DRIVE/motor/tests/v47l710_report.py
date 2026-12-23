"""Generate L7 short-run comparison from the four post-fix traces."""
from pathlib import Path
import numpy as np

root=Path('build/V47L710')
parts=['<svg xmlns="http://www.w3.org/2000/svg" width="1080" height="600" viewBox="0 0 1080 600"><rect width="1080" height="600" fill="#101924"/><g font-family="Segoe UI,Microsoft YaHei" fill="#e3eef6">']
def label(x,y,text,size=15):
    parts.append(f'<text x="{x}" y="{y}" font-size="{size}">{text}</text>')
label(40,42,'L7.10B    |    同一机械角区间的速度反馈    ·    1 kHz',23)
label(40,73,'蓝色为关闭补偿，橙色为开启补偿。虚线为目标 2 rad/s。反转速度已乘以 −1，负值表示瞬时反向。')
table=[]
for j,d in enumerate(('正转','反转')):
    y0=105+j*221
    label(25,y0+17,d)
    for v in (-2,0,2,4,6,8,10):
        y=y0+(10-v)*14
        label(73,y+5,v)
        color='#c3ccd8' if v==2 else '#344557'
        parts.append(f'<path d="M102 {y} h905" stroke="{color}" stroke-dasharray="5 3"/>')
    for angle in np.arange(.3,2.01,.2):
        label(96+905*(angle-.3)/1.7,y0+192,f'{angle:.1f}',13)
    for group,color in [('A','#56bbf7'),('B','#ffb45d')]:
        name=group+str(5+j)
        a=np.load(root/(name+'.npy'))
        assert np.isfinite(a).all() and np.all(np.diff(a[:,2])==1)
        q,v=a[600:2300,3:5].T
        v=v*(1-2*j)
        keep=(q>=.3)&(q<=2.)
        assert q.min()<.3 and q.max()>2.
        q,v=q[keep],v[keep]
        std=v.std()
        rmse=np.mean((v-2)**2)**.5
        rev=(v<0).mean()*100
        table.append(f'| {name} | {d} | {"关闭" if group=="A" else "开启"} | {len(v)} | {v.mean():.3f} | {std:.3f} | {rmse:.3f} | {rev:.1f}% |')
        for x,w in zip(q,v):
            parts.append(f'<circle cx="{102+(x-.3)*905/1.7:.1f}" cy="{y0+(10-w)*14:.1f}" r="1.55" fill="{color}" opacity=".65"/>')
label(102,565,'横轴  机械角 (rad)                                           纵轴  沿指令方向的速度 (rad/s)')
(root/'comparison.svg').write_text(''.join(parts)+'</g></svg>',encoding='utf8')
body="""# L7 低速周期补偿实机验证

## 结论

在这台 14 极对电机上，正反向短时试验均观察到速度波动减小。仍存在短时反向，未达到连续匀速验收条件。补偿保持默认关闭，不固化电机系数。

## 实测对照

16 V 空载，速度 PI 为 0.15 / 0.30，目标 ±2 rad/s。按 B5、A6、A5、B6 顺序独立启停。每次使能不超过 2.8 s，指令限幅 2 A，相电流 2.5 A、电角速度 150 rad/s 保护。每次均已释放并恢复原参数。

统一取每次使能记录的第 600 至 2299 帧，再选择四次都经过的机械角 0.30～2.00 rad。时间采样等权，慢速段占比更高。速度来自编码器 PLL，未使用外部测速设备。速度单位为 rad/s，RMSE 对目标值计算，反向占比为方向归一后速度负值比例。

| 记录 | 方向 | 补偿 | 样本 | 均速 | 标准差 | RMSE | 反向占比 |
|---|---|---|---:|---:|---:|---:|---:|
"""+'\n'.join(table)+"""

![同角区间对照](comparison.svg)

## 辨识依据及局限

- 静态扫描在相对起点 3.516° 处出现约 3.9 Hz 持续往返并超时，未采用这段数据生成补偿表。
- 用 V4.5.15 保存的六份 500 Hz 记录，按有符号机械角计算速度平方的一半的空间频谱，正反向配对。第一对选四档共同的主阶次，另外两对验证。24、28 阶复测最大相位偏差约 4.14°、8.50°。这是成对平均值，单方向存在相位差。原始数据不包含同步扭矩，不能单独确定齿槽转矩和惯量。
- 相对形状按本次选定的 180 mA 幅值预算缩放。余弦、正弦系数按 mA 计，24 阶取 (35, −124)，28 阶取 (12, −50)。只用于此台架 RAM 对照。该幅值未经全局寻优。
- B3 有一帧 Iq 指令异常，旧固件用逐字节拷贝读浮点；已改为单次 32 位加载。不能仅凭订阅记录判断真实相电流。表中只使用修复后的四次数据，均无毫秒时间戳缺口。
- 每个方向每种状态仅一条修复后记录，角区间在采集后选取。不能外推到整圈、其他电机或带载。原始记录位于同目录的 A5.npy、A6.npy、B5.npy、B6.npy。
"""
(root/'L7.md').write_text(body,encoding='utf8')
print(*table,sep='\n')
