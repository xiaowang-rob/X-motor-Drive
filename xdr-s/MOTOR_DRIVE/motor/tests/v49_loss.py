"""Offline V4.6.7 fit, L9 independent bench validation. Run from xdr-s."""
from pathlib import Path
import csv,json
import numpy as np

root=Path('build')
dest=root/'V49L910'
dest.mkdir(exist_ok=True)
R=json.loads((root/'V49L95/filter.json').read_text())['motor_rs']
rows=list(csv.DictReader((root/'V467/windows.csv').open()))
train=[]
for row in rows:
    if float(row['target_A'])>.401: continue
    sign=1 if row['axis'][1]=='+' else -1
    train.append([sign*float(row['current_A']),sign*float(row['loss_V'])])
i,y=np.array(train).T
assert len(i)==48
def basis(a):
    # shared per-leg function, common-mode voltage cancels
    return np.stack([a,a*abs(a),a*a,abs(a)],axis=-1)
def model(a):
    return (basis(a)-basis(-.5*a))*2/3
params=[]
for k in [1,2,3,4]:
    b=np.zeros(4)
    b[:k]=np.linalg.lstsq(model(i)[:,:k],y,rcond=None)[0]
    params.append(b)
    print(k,b,1000*np.mean((model(i)@b-y)**2)**.5)

def evaluate(axis,bias):
    return np.array([2/3*np.sum(axis*(basis(axis*bias)@b),axis=-1).mean() for b in params])
test=[]
for deg in range(0,360,30):
    a=np.genfromtxt(root/f'V49L99/v{deg}.csv',delimiter=',',names=True)
    axis=np.cos(np.radians(a['axis_deg'][:,None]-np.arange(3)*120))
    measured=np.mean(a['axis_pwm_V']-R*a['axis_A'])
    test.append(('vector',str(deg),measured,*evaluate(axis,.2)))
for src in ['V49L96off','V49L97off']:
    for key,bias in zip('ABCDEF',[-.4,.4,-.2,.2,-.05,.05]):
        raw=(root/src/(key+'.bin')).read_bytes()
        count=int.from_bytes(raw[:4],'little')
        data=np.frombuffer(raw,'<f4',offset=4).reshape(-1,4)
        x,u,iq,v=np.roll(data,-count%4096,axis=0)[-4000:].astype(float).T
        assert abs(u.mean()-bias)<1e-5
        phase=(x+.13934871554374695)*14+np.pi/2
        axis=np.cos(phase[:,None]-2*np.pi*np.arange(3)/3)
        test.append((src,str(bias),np.mean(v-R*iq),*evaluate(axis,u[:,None])))

lines=['# L9.10 锁轴电压残差模型','',
       '仅使用 V4.6.7 六方向、0.1～0.4 A 阶梯的 48 个窗口拟合。每相依次增加 I、I·|I|、I²、|I| 项。三项模型在零点可微，四项模型只作对照。系数只用于本台架 16 V 测试。','',
       '|验证集|样本|线性 mV|奇对称 mV|三项 mV|四项 mV|','|---|---|---|---|---|---|']
for name,sub in [('12 方向',[r for r in test if r[0]=='vector'])]+[(f'两角度 ±{v} A',[r for r in test if r[0]!='vector' and abs(float(r[1]))==v]) for v in (.05,.2,.4)]:
    z=np.array([r[2:] for r in sub])
    errors=(np.mean((z[:,1:]-z[:,:1])**2,axis=0)**.5)*1000
    lines.append(f'|{name}|{len(z)}|'+ '|'.join(f'{v:.2f}' for v in errors)+'|')
lines.extend(['','表中为直流投影残差预测 RMSE。方向组来自 L9.9 比较值换算的理想电压，另外两组锁轴位置来自 L9.6、L9.7 关闭软件补偿后的电压指令。均扣除绕组压降。这些量包含模型、采样及功率级误差，不能等同实测端电压。±0.4 A 叠加扰动后部分超出拟合范围。','',
              '三项系数为 '+str(params[2][:3].tolist())+'。实机候选只用 75% 预测值，按相限流输入 ±0.24 A，去除共模，沿用原有 100 ns 的补偿上限。'])
(dest/'model.md').write_text(chr(10).join(lines)+'\n',encoding='utf8')
print(*lines[5:10],sep=chr(10))

