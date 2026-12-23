"""Run from xdr-s. Paired L8.4 through L8.6 runs in a common angle window."""
from pathlib import Path
import numpy as np

root=Path('build/V48L84')
out=[]
summary=[]
for folder,groups in [('V48L84','HJKL'),('V48L86','H')]:
    for g in groups:
        for on in range(1 if g=='L' else 2):
            metrics=[]
            for i,sign in enumerate((1,-1)):
                name=g+str(1+i+2*on)
                a=np.load(Path('build',folder,name+'.npy'))
                assert len(a)>2302 and np.all(np.diff(a[:,2])==1) and np.isfinite(a).all()
                x=np.unwrap(a[:,3])
                t=np.arange(600,2300)
                assert x[t].min()<1.1 and x[t].max()>3.9
                t=t[(x[t]>=1.1)&(x[t]<=3.9)]
                v=(x[t+2]-x[t-2])*250*sign
                di=np.diff(a[t,5])[np.diff(t)==1]
                row=[v.mean(),np.mean((v-2)**2)**.5,np.mean(v<-.2)*100,di.std(),abs(a[:,5]).max()]
                metrics.append(row)
                out.append(f'|{folder}/{name}|'+ '|'.join(f'{z:.4f}' for z in row)+'|')
            values=np.mean(metrics,axis=0)
            values[-1]=max(m[-1] for m in metrics)
            key=f"{dict(H=4,J=8,K=16,L=24)[g]} | {'开启' if on else '关闭'} | {'开启' if folder=='V48L86' else '关闭'}"
            summary.append('| '+key+' |'+'|'.join(f'{z:.4f}' for z in values)+'|')
print(*summary,sep='\n')
body="""# L8.5–L8.6 低速跟踪与扰动观测器对照

16 V 空载，机械目标 ±2 rad/s，Kp 为 0.25，速度 PLL 为 750。取 1 kHz 记录第 600 至 2299 帧中共同经过的 1.1～3.9 rad 区间，沿目标方向对机械角作 4 ms 中心差分。角区间在读取记录后确定，不能外推到整圈。反向指速度小于 −0.2 rad/s。ΔIq 表示相邻 1 ms 的 Iq 指令差的标准差，不代表实测相电流或损耗。正反方向等权平均，峰值为两次全程最大绝对值。每组各方向一次。

|Ki|周期补偿|观测器|均速 rad/s|RMSE rad/s|反向 %|ΔIq A|峰值指令 A|
|---:|---|---|---:|---:|---:|---:|---:|
"""+'\n'.join(summary)+"""

## 选择依据

不启用观测器。开周期补偿时，Ki 从 4 提到 8 的误差降幅不足 1%，反向占比及峰值电流指令均增加。优先保留 Ki=4 作为台架候选。未开启补偿时，Ki=8 是兼顾指令变化和误差的备选。没有修改通用默认值。

离线模型采用 0.25 A 等效负载阶跃和撤载，测试一阶低通扰动观测器，名义 Kt/J 为 1500，带宽参数 120，前馈比例 0.6，限幅 ±0.2 A。模型不能充分预测实机增益变化。空载数据只用于判断低速跟踪，不说明真实带载抗扰性能。试验源码差异保存在 ../V48L86/observer.patch。

## 原始记录索引

记录对应 build 下同名 npy，1、3 为正转，2、4 为反转。3、4 使用临时周期补偿。每条记录均检查了毫秒时间戳连续性。

|记录|均速 rad/s|RMSE rad/s|反向 %|ΔIq A|峰值指令 A|
|---|---:|---:|---:|---:|---:|
"""+'\n'.join(out)+'\n'
(root/'L8-observer.md').write_text(body,encoding='utf8')

