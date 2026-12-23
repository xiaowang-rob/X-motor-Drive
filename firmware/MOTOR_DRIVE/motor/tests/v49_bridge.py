"""L9.9 replay. Read only the bench dump; run from xdr-s."""
from pathlib import Path
import struct
import numpy as np

root=Path('build/V49L99')
dtype=np.dtype([('adc','<u2',2),('ab','<f4',2),('bus','<f4'),('theta','<f4'),
                ('sample','<u2',3),('next','<u2',3),('seq','<u2'),('pair','u1'),('sector','u1')])
def analyze(path,deg,fixed=None):
    raw=path.read_bytes()
    n,period,*params=struct.unpack_from('<II5fI',raw)
    zero=np.array(params[:4],dtype=np.float32)
    scale,code=params[4:]
    assert n==6000 and code==deg//30+1 and period==4249 and len(raw)==72032,(n,code,period,len(raw))
    a=np.frombuffer(raw,dtype,offset=32)
    assert np.all(np.diff(a['seq'])==1)
    pair=a['pair']
    adc=a['adc']
    assert np.all(pair<3) and adc.min()>0 and adc.max()<4095
    assert np.all((a['bus']>15)&(a['bus']<17)) and np.ptp(np.unwrap(a['theta']))<.14
    expected=np.array([0,1,0,0,2,2,1])[a['sector']] if fixed is None else fixed
    assert np.all(pair==expected)
    curr=np.zeros((len(a),3),dtype=np.float32)
    ix=np.arange(len(a))
    curr[ix,np.where(pair==2,1,2)]=(zero[(pair==2).astype(int)]-adc[:,0])*scale
    curr[ix,(pair==1).astype(int)]=(zero[2+(pair==1).astype(int)]-adc[:,1])*scale
    curr[ix,np.array([1,0,2])[pair]]=-curr.sum(axis=1)
    assert np.abs(curr).max()<1
    u,v,w=a['sample'].T
    sector=np.where(v>w,np.where(u>v,1,np.where(u>w,2,3)),
                    np.where(v<w,np.where(u<v,4,np.where(u<w,5,6)),np.where(u==v,0,np.where(u>v,1,4))))
    assert np.array_equal(sector,a['sector'])
    lag=[np.mean(np.all(a['next'][:-j]==a['sample'][j:],axis=1)) for j in range(1,5)]
    ab=a['ab']*(1/a['bus'])[:,None]
    alpha=ab[:,0]
    beta=ab[:,1]*np.float32(.8660254035)
    base=np.column_stack((alpha,-.5*alpha+beta,-.5*alpha-beta))
    center=.5-.5*(base.max(1)+base.min(1))
    ticks=(base+center[:,None])*period
    comp=np.clip(curr*2.5,-1,1)*np.float32(100e-9*20000*period)
    comp[(ticks[:,0]==ticks[:,1])&(ticks[:,1]==ticks[:,2])]=0
    error=a['next'].astype(int)-np.floor(ticks+comp+.5)
    print(deg,'lag',np.round(lag,3),'mismatch',np.count_nonzero(error),abs(error).max(),'pairs',np.bincount(pair,minlength=3),'peak',np.max(abs(curr)))
    assert lag[1]==1 and abs(error).max()<=1
    angle=a['theta'].astype(float)+np.radians(deg)
    axis=np.cos(angle[:,None]-np.arange(3)*2*np.pi/3)
    direction=np.column_stack((np.cos(angle),np.sin(angle)))
    current=(curr*axis).sum(axis=1)*2/3
    voltage=(a['ab']*direction).sum(axis=1)
    pwm=(a['next'].astype(float)*axis).sum(axis=1)*2/3*a['bus']/period
    carrier=np.exp(2j*np.pi*70*ix/20000)
    def tone(signal):
        return 2*np.mean(signal*carrier.conj())
    h=tone(current)/(-.04j)
    dominant=np.argmax(np.abs(axis.mean(0)))
    missing=np.array([1,0,2])[pair]
    fraction=(missing==dominant).mean()
    switches=np.count_nonzero(np.diff(pair))
    name='UVW'[dominant]+('+' if axis[:,dominant].mean()>0 else '−')
    raw_angles=np.degrees(angle)%360
    table=np.column_stack([ix,a['seq'],adc,pair,sector,missing,curr,a['sample'],a['next'],a['bus'],a['ab'],raw_angles,voltage,pwm,current])
    np.savetxt(path.with_suffix('.csv'),table,delimiter=',',fmt='%.9g',comments='',
        header='tick,seq,ADC1,ADC2,pair_UW0_VW1_UV2,sector,reconstructed_U0_V1_W2,Iu,Iv,Iw,sampledU,sampledV,sampledW,nextU,nextV,nextW,vbus,alpha,beta,axis_deg,axis_cmd_V,axis_pwm_V,axis_A')
    return [deg,name,*np.bincount(pair,minlength=3),switches,100*fraction,abs(h),np.angle(h,deg=True),1000*abs(tone(voltage)),1000*abs(tone(pwm)),np.count_nonzero(error)]

if __name__=='__main__':
    lines=['# L9.9 采样与 PWM 回放','',
           '每方向分析末 100 ms 的 2000 个周期。ADC1 和 ADC2 同步采两个相电流，第三相按三相和为零重构。主相按电流指令绝对值最大的一相选取。原始投影未经过电流反馈滤波，幅相以 70 Hz 指令为参考。','',
           '每帧检查 ADC 序号、采样相和采样时比较值。用校准零偏还原相电流，再按母线、调制和软件死区补偿重算下一组比较值。PWM 电压由预载值理想换算，不代表桥臂端电压。','',
           '|方向 °|主相|UW 帧|VW 帧|UV 帧|切换次数|主相重构 %|增益|相位 °|补偿前 mV|PWM mV|比较值偏差个数|',
           '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for deg in range(0,360,30):
        path=root/f'v{deg}.bin'
        if not path.exists():
            continue
        row=analyze(path,deg)
        lines.append('|'+ '|'.join(f'{x:.3f}' if isinstance(x,float) else str(x) for x in row)+'|')
    lines.extend(['','## 固定采样对照','',
                  '仅改变使能时的采样对。UW 重构 V，VW 重构 U。三相电流由原始码和本次四路零点回放。相位为原始投影相对同拍指令，包含采样时序影响。','',
                  '|方向 °|采样|主相|主相重构 %|增益|相位 °|补偿前 mV|PWM mV|',
                  '|---|---|---|---|---|---|---|---|'])
    groups={}
    for deg in [90,270,120,300]:
        for fixed,label in [(None,'自动'),(0,'UW'),(1,'VW')]:
            folder=root if fixed is None else Path(str(root)+'p'+str(fixed))
            path=folder/f'v{deg}.bin'
            if path.exists():
                row=analyze(path,deg,fixed)
                groups[deg,label]=row
                lines.append(f'|{deg}|{label}|{row[1]}|{row[6]:.0f}|{row[7]:.3f}|{row[8]:.2f}|{row[9]:.2f}|{row[10]:.2f}|')
    if len(groups)==12:
        lines.extend(['','## 固定采样时的正反向差异','',
                      '相位差取负向滞后减正向滞后。每个条件仅一次，不能据此判定具体功率器件或 ADC 通道的误差。','',
                      '|主相|采样|正向滞后 °|负向滞后 °|相位差 °|正向增益|负向增益|',
                      '|---|---|---|---|---|---|---|'])
        for phase,pos,neg in [('V',90,270),('U',300,120)]:
            for label in ['自动','UW','VW']:
                a,b=groups[pos,label],groups[neg,label]
                lines.append(f'|{phase}|{label}|{-a[8]:.2f}|{-b[8]:.2f}|{a[8]-b[8]:.2f}|{a[7]:.3f}|{b[7]:.3f}|')
    lines.extend(['','原始 CSV 中 seq 是 16 位采样序号，sampled 是本次 ADC 对应的三相比较值，next 是本次计算后新写入的预载值。每个窗口均核对 next 与后两行的 sampled 一致。这是软件记录的时序关系，未测实际栅极脉冲或相端电压。'])
    (root/'bridge.md').write_text(chr(10).join(lines)+'\n',encoding='utf8')
    print(*lines[8:],sep=chr(10))

