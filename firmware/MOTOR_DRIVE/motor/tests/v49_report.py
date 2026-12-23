from pathlib import Path
import numpy as np
root=Path('build/V49L91')
out=['# L9 小步距位置保持','', '每步 0.703125°。过冲以指令方向计算，末段统计最后 101 个采样点。前三组允许提前换点，D 组起要求每点至少 700 ms。末段合格要求连续 100 ms 误差 ≤0.125° 且速度 ≤0.15 rad/s。','', '|记录|点|时长 ms|过冲 °|末段最大误差 °|末段峰速 rad/s|峰值 Iq A|持续到位 ms|末段合格|','|---|---|---|---|---|---|---|---|---|']
out[2:2]=['K 组直接位置 PID 24 / 240 / 0.10，微分滤波系数 0.5，加减速限制 20 rad/s²。L 组仅将 K 组加减速限制降到 1 rad/s²。P 组仅将 L 组积分增益从 240 调至 360。Q 组仅将 P 组加减速限制降至 0.25 rad/s²。M 组在 L 组基础上将比例增益调至 48。G、J 组仅微分增益分别换为 0.26、0.06。末段合格仅评价最后 100 ms，仍须核对过冲和完整三点往返。','']
out.insert(2,'持续到位时间从指令记录点起算，要求自该时刻直到记录结束均满足位置和速度条件，至少覆盖 100 ms。时间包含主机通信延迟。')
holds = [
    '## 到达方向与保持电流',
    '',
    '同一往返内第 1、3 点目标相同，到达方向相反。取各点最后 100 ms 的实测 Iq 均值。速度峰值取第二步全过程。只统计三个点末段均合格的记录。实测 Iq 包含负载、摩擦与电流反馈误差，不能直接当作积分项。',
    '',
    '|记录|共同目标 °|首次 A|第二点 A|返回 A|同目标差值绝对值 A|第二步峰速 rad/s|',
    '|---|---|---|---|---|---|---|',
]
dwell = [
    '## 延长保持时间的对照',
    '',
    'R 组沿用 Q 组参数，S 组仅将 R 组微分增益从 0.10 降到 0.06。首尾两点分别延长至约 1150 ms，中间点约 700 ms。以各次指令的记录点为零时刻。比较同一往返首尾两点在相同时间窗的 Iq 均值之差，取绝对值。末窗另取编码器反馈相距目标小于半个计数的样本做配对，计数按每圈 16384 计算。每侧至少 20 个样本才列出配对结果。',
    '',
    '|记录|600～699 ms 差 A|1050～1149 ms 差 A|末窗平均位置差 °|目标计数样本数 首/尾|同计数电流差 A|',
    '|---|---|---|---|---|---|',
]
spectra = [
    '## 首点延长保持期间的波动',
    '',
    '包含未完成往返的首点。选取 800～1149 ms，在 1 kHz 记录上去均值、加 Hann 窗，搜索 10 Hz 以上主峰。窗口频率分辨率约 2.9 Hz。位置和速度共享编码器，不能据此单独判定机械振动。',
    '',
    '|记录|位置主峰 Hz|速度主峰 Hz|Iq 主峰 Hz|位置峰峰值 °|速度绝对峰值 rad/s|',
    '|---|---|---|---|---|---|',
]
for f in sorted(root.glob('*.cmd.npy')):
 n=f.name.split('.')[0]
 a=np.load(root/(n+'.npy'))
 b=np.load(f)
 currents=[]
 for i,(j,x,y) in enumerate(b):
  z=a[int(j):int(b[i+1,0]) if i+1<len(b) else len(a)]
  assert len(z) and np.isfinite(z).all() and np.all(np.diff(z[:,0])==1),n
  e=np.degrees(z[:,1]-y)
  over=max(0,max(e*np.sign(y-(x if not i else b[i-1,2]))))
  err=max(abs(e[-101:])); v=max(abs(z[-101:,2]))
  ok=len(z)>=101 and np.all(np.diff(z[-101:,0])==1) and err<=.125 and v<=.15
  if n.startswith(('R','S')) and i==0 and len(z)>=1150:
   signals=z[800:1150,1:4]
   window=np.hanning(len(signals))[:,None]
   spectrum=abs(np.fft.rfft((signals-signals.mean(axis=0))*window,4096,axis=0))
   frequencies=np.fft.rfftfreq(4096,.001)
   start=np.searchsorted(frequencies,10)
   peaks=frequencies[start+spectrum[start:].argmax(axis=0)]
   span=np.degrees(np.ptp(signals[:,0]))
   speed=max(abs(signals[:,1]))
   spectra.append(f'|{n}|{peaks[0]:.1f}|{peaks[1]:.1f}|{peaks[2]:.1f}|{span:.3f}|{speed:.3f}|')
  if ok:
   currents.append(z[-100:,3].mean())
  if i == 1:
   peak_speed=max(abs(z[:,2]))
  outside=np.flatnonzero((abs(e)>.125)|(abs(z[:,2])>.15))
  stable=(int(outside[-1])+1 if outside.size else 0) if ok else '-'
  out.append(f'|{n}|{i+1}|{len(z)-1}|{over:.3f}|{err:.3f}|{v:.3f}|{max(abs(z[:,3])):.3f}|{stable}|{"是" if ok else "否"}|')
 if len(b)==3 and len(currents)==3 and abs(b[0,2]-b[2,2])<1e-6:
  first,second,last=currents
  if n.startswith(('R','S')):
   left,right=(a[int(j):int(j)+1150] for j in b[::2,0])
   if b[1,0]-b[0,0]>=1150 and len(right)==1150:
    def gap(u,v):
     return abs(u[:,3].mean()-v[:,3].mean())
    early=gap(left[600:700],right[600:700])
    u,v=left[1050:],right[1050:]
    delta=abs(np.degrees(u[:,1].mean()-v[:,1].mean()))
    same=[w[abs(w[:,1]-b[0,2])<np.pi/16384] for w in (u,v)]
    counts=list(map(len,same))
    matched=f'{gap(*same):.3f}' if min(counts)>=20 else '—'
    dwell.append(f'|{n}|{early:.3f}|{gap(u,v):.3f}|{delta:.4f}|{counts[0]}/{counts[1]}|{matched}|')
  holds.append(f'|{n}|{np.degrees(b[0,2]):.3f}|{first:.3f}|{second:.3f}|{last:.3f}|{abs(first-last):.3f}|{peak_speed:.3f}|')
out.extend(['',*holds,'',*spectra,'',*dwell])
(root/'L9.md').write_text('\n'.join(out)+'\n',encoding='utf8')
print('\n'.join(out[-5:]))
