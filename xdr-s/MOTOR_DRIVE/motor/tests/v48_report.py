"""L8 offline validation. Inputs are the unedited, timed USB observations."""
from pathlib import Path
import numpy as np

out=Path('build/V48L84')
rows=[]
fig=['<svg xmlns="http://www.w3.org/2000/svg" width="980" height="560" viewBox="0 0 980 560"><rect width="980" height="560" fill="#111b28"/><g fill="#edf3fa" font-family="Segoe UI,Microsoft YaHei">']
def label(x,y,text,size=14):
    fig.append(f'<text x="{x}" y="{y}" font-size="{size}">{text}</text>')
label(38,39,'L8   /   同一机械角区间内的速度反馈',23)
label(38,70,'蓝色  0.15 / 0.30　　　　橙色  0.25 / 4　　　　绿色  0.25 / 4 加补偿　　　　虚线  目标速度')
for j,direction in enumerate(('正转','反转')):
    y0=98+200*j
    label(26,y0+20,direction)
    for v in [-2,0,2,4,6,8,10]:
        y=y0+(10-v)*13
        label(72,y+4,v)
        color='#c8cfda' if v==2 else '#324154'
        fig.append(f'<path d="M100 {y}h840" stroke="{color}" stroke-dasharray="5 3"/>')
    for i in range(6):
        label(95+168*i,y0+178,round(1+i*.2,1))
for folder,series in [('V48L81','CDEFGH'),('V48L84','H')]:
    for group in series:
        for k in range(1,5):
            if k>2 and group not in 'EGH':continue
            name=group+str(k)
            a=np.load(Path('build')/folder/(name+'.npy'))
            assert len(a)>2302 and np.isfinite(a).all() and np.all(np.diff(a[:,2])==1)
            sign=1 if k%2 else -1
            x=np.unwrap(a[:,3])
            t=np.arange(600,2300)
            assert x[t].min()<1 and x[t].max()>2
            t=t[(x[t]>=1)&(x[t]<=2)]
            v=(x[t+2]-x[t-2])*250*sign
            iq=a[t,5]
            metric=[v.mean(),v.std(),np.mean((v-2)**2)**.5,100*np.mean(v<-.2),
                    np.std(np.diff(iq)[np.diff(t)==1]),abs(a[:,5]).max()]
            rows.append((folder,name,*metric))
            if group=='C' or folder=='V48L84':
                color='#62adff' if group=='C' else '#5bdac1' if k>2 else '#ffac56'
                for q,w in zip(x[t],v):
                    fig.append(f'<circle cx="{100+840*(q-1):.2f}" cy="{98+(sign<0)*200+(10-w)*13:.2f}" r="1.6" fill="{color}" opacity=".68"/>')
label(90,512,'横轴为机械角 (rad)，纵轴为沿目标方向的速度 (rad/s)。负值表示瞬时反向。')
label(90,538,'速度由 1 kHz 机械角记录做 4 ms 中心差分得到。')
(out/'L8.svg').write_text(''.join(fig)+'</g></svg>',encoding='utf8')
for key in [('V48L81','C12'),('V48L81','G34'),('V48L81','H34'),('V48L84','H12'),('V48L84','H34')]:
    r=np.array([row[2:] for row in rows if row[0]==key[0] and row[1][0]==key[1][0] and row[1][1] in key[1]])
    print(key,r.round(4),r.mean(axis=0).round(4))
text="""# L8 速度环实机验证

16 V 空载，14 极对，目标 ±2 rad/s。每次测试独立使能，限时释放并恢复原参数。记录按方向归一，正反转分别取每次记录第 600 至 2299 帧中机械角 1～2 rad 的样本，采用 4 ms 中心差分。未使用外部测速仪。反向占比只计低于 −0.2 rad/s 的样本。ΔIq 为相邻 1 ms 指令差的标准差，不能直接推断发热。峰值取整段指令绝对值。

![同角区间速度](L8.svg)

## 条件

- V48L81 全程 PLL 750。V48L84 仅速度模式切换至 750，其他普通模式保持 300，磁链校准仍为 750。
- C、D、E、F、G、H 的速度 PI 分别为 0.15/0.30、0.20/0.50、0.25/1、0.30/2、0.30/4、0.25/4。
- 1、2 为关闭补偿的正、反转，3、4 为临时开启 L7 补偿的正、反转。H 在两版中采用相反测试顺序。原始数据在各自 build 子目录的同名 npy 中。
- 所有记录均无毫秒时间戳缺口。新参数只在 RAM 测试。各次旋转不足一圈，数据不能代表整圈表现。

|版本|记录|均速|标准差|目标 RMSE|反向占比 %|ΔIq A|峰值 A|
|---|---|---:|---:|---:|---:|---:|---:|
"""
for folder,name,*vals in rows:
    text+='|'+folder+'|'+name+'|'+'|'.join(f'{v:.3f}' for v in vals)+'|\n'
text+="""
## 选型和边界

H 作为当前电机后续试验候选。相较 G，补偿开启时 H 的指令变化较小，跟踪误差接近。未修改通用 PI 默认值。0.25 A 等效负载阶跃仅在离线模型施加，不能据此判定带载验收通过。现有证据仍可见周期性波动。实际负载、全圈恒速和其他编码器需要单独验证。
"""
(out/'L8.md').write_text(text,encoding='utf8')
