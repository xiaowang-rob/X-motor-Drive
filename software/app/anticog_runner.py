"""USB calibration runner. Only explicit calibrate starts the rotor."""
import json
from time import monotonic, sleep

import numpy as np
from app import anticog, crawl_map, ripple
from app.mechanical import LOW_SPEED_CHANNELS, low_speed_report
from app.services import payload_codec as codec
from protocol import CmdId, PARAMETERS


def read_config(link):
    cfg={}
    for i in [2,4,*range(5,20),21,23,24,42,43,44,45,62,63,66,67,77,80,*range(81,100)]:
        meta=PARAMETERS[i]
        raw=link.request(CmdId.CMD_PARAM_READ,codec.pack_param_read(meta),match=lambda r:r and r[0]==i)
        _,cfg[meta.id_name[6:].lower()]=codec.unpack_param(raw)
    return cfg


def refine(table, frames, speed, cfg):
    """Learn the repeatable current correction on the visited arc, in mA."""
    rows=np.asarray(frames,dtype=float)
    v,_,theta=rows[600:3300].T
    theta=np.unwrap(theta)
    span=theta[-1]-theta[0]
    if (speed not in (1,2) or len(v)!=2700 or not np.isfinite(rows).all() or
            np.max(abs(np.diff(theta)))>.05 or abs(span-2.699*speed)>.3*speed):
        raise ValueError("机械角与指令不一致")
    # Project speed error onto the spatial grid. Normalise the two adjacent
    # bins independently so near-stalls do not dominate the fit.
    x=theta*(512/(2*np.pi))
    idx=np.floor(x).astype(int)
    frac=x-idx
    bins=np.r_[idx,idx+1]%512
    w=np.r_[1-frac,frac]
    density=np.bincount(bins,weights=w,minlength=512)
    error=speed-v
    signal=np.bincount(bins,weights=w*np.tile(error,2),minlength=512)
    signal/=np.maximum(density,.5)
    # Keep updates local. Avoid introducing an edge at the partial-turn seam.
    phase=(np.arange(512)*2*np.pi/512-theta[0])%(2*np.pi)
    signal*=np.clip(np.minimum(phase,span-phase)/.12,0,1)
    order=np.arange(257)
    omega=order*speed
    impedance=cfg['vlkp']+1j*(cfg['motor_j']*omega/cfg['motor_ke']-
                              cfg['vlki']/np.maximum(omega,1))
    band=np.clip((200-order)/12,0,1)*np.clip((order-6)/12,0,1)
    # Regularise the inverse at high orders and compensate interpolation delay.
    response=impedance*np.exp(1j*omega*.0007)
    correction=np.fft.irfft(np.fft.rfft(signal)*response*band)*680
    if np.max(abs(correction))<1:
        raise ValueError("没有可辨识的残差")
    y=table+correction*min(1,125/max(1,np.max(abs(correction))))
    for _ in range(12):
        y=np.clip(y-y.mean(),-600,600)
    return np.rint(y).astype('<i2')


def capture(link,cfg,current,speed,table,d,*,installed=None):
    d.mkdir()
    progress = getattr(link, "progress", None)
    if progress:
        number = int(d.name.split("-")[-1] if table is not None or installed else d.name[4:])+1
        stage = "采集基线" if table is None and not installed else "补偿复验"
        progress(f"{stage} · {speed} rad/s · 第 {number}/8 轮")
    def guard(idle=False):
        ts,h=link.last_heartbeat
        if (link.failed or monotonic()-ts>.4 or h[1] or h[0] not in (0,1,4)
                or not cfg['undervoltage_threshold']<h[2]<cfg['overvoltage_threshold']
                or (idle and (h[0] or h[6]))):
            raise RuntimeError("设备未就绪、故障或心跳中断")
    guard(True)
    if read_config(link)!=cfg:
        raise ValueError("校准期间设备配置变化")
    request=lambda data:link.request(CmdId.CMD_SPEED_RIPPLE,data)
    state,digest=anticog.status(request)
    if installed is not None:
        if (table is not None or speed not in (1,2) or state!=3 or
                digest!=''.join(installed['hashes']) or cfg!=installed['parameters']):
            raise ValueError("已启用的表与复验配置不一致")
    elif state:
        raise ValueError("请先清除整圈补偿")
    if ripple.unpack(request(ripple.pack(0)))[0]==2:
        raise ValueError("请先关闭所有补偿")
    if table is None:
        start=codec.pack_mechanical_sweep(cfg['motor_ke'],current,low_speed=True,hold=speed)
        if installed is not None:
            start=start[:8]+bytes([26+speed])
    else:
        blocks,start=crawl_map.packets(table,cfg['motor_ke'],current,speed)
        for packet,expected in blocks:
            if request(packet)!=expected:
                raise ValueError("整圈表回读不一致")
        table.tofile(d/'map.bin')
    (d/'tuned.json').write_text(json.dumps(cfg))
    decoder=codec.StreamDecoder(LOW_SPEED_CHANNELS,timed=True)
    raw,frames=[],[]
    active=False
    last=monotonic()
    def collect():
        nonlocal last
        guard()
        while link.stream_buf:
            last,data=link.stream_buf.popleft()
            frames.extend(decoder.decode_packet(data))
            raw.append(data)
        if decoder.missing or monotonic()-last>.2:
            raise RuntimeError("采样中断")
    link.stream_buf.clear()
    try:
        if link.request(CmdId.CMD_DATA_STREAM_SET,codec.pack_stream_set(LOW_SPEED_CHANNELS)+codec.STREAM_TIMED)!=b'\x91':
            raise RuntimeError("订阅失败")
        sleep(.18)
        collect()
        if len(frames)<150 or any(abs(v)>1 or abs(q)>.2 or not 0<=a<=6.284 for v,q,a in frames):
            raise RuntimeError("静止预检未通过")
        guard(True)
        frames.clear()
        raw.clear()
        t=monotonic()
        active=True
        link.send_nowait(CmdId.CMD_MECH_TUNNING,start)
        while monotonic()-t<5.2:
            sleep(.005)
            collect()
            replies=[b for at,c,b in list(link.frame_log) if at>=t and c==CmdId.CMD_MECH_TUNNING]
            if replies:
                if replies[0]!=b'\x91\x00':
                    raise RuntimeError("固件中止 "+replies[0].hex())
                break
        else:
            raise RuntimeError("辨识超时")
        sleep(.32)
        guard(True)
        active=False
    finally:
        try:
            if active:
                link.request(CmdId.CMD_DISABLE,b'',timeout=.6)
        finally:
            if link.request(CmdId.CMD_DATA_STREAM_SET,b'\0',timeout=.6)!=b'\x91':
                raise RuntimeError("退订失败")
    (d/'sweep.bin').write_bytes(b''.join(raw))
    (d/'status.json').write_text(json.dumps(dict(reply=replies[0].hex(),missing=decoder.missing,
                                                 heartbeat=link.heartbeat_dict())))
    rows=np.array(frames)
    report,=low_speed_report(rows,.001,hold=speed)
    if progress:
        progress(f"{speed} rad/s · 波动率 {report[2]/speed:.2%} · 最低百毫秒均速 {report[3]:.3f} rad/s")
    else:
        print(d.name,speed,round(report[2]/speed*100,2),flush=True)
    if abs(report[1]-speed)>.1*speed or report[3]<=0 or np.max(abs(rows[:,1]))>=2.5:
        raise ValueError("跟踪或电流异常")
    return rows,report[-1]


def calibrate(link,serial,current,directory):
    cfg=read_config(link)
    if (cfg['rotor_enc']!=3 or cfg['fw_enable'] or cfg['ripple_enable'] or
            not 0<current<=min(5,cfg['motor_rated_current'],cfg['motor_max_current']) or
            not all(cfg[k]>0 for k in ('motor_j','motor_ke','vlkp','vlki')) or cfg['motor_b']<0):
        raise ValueError("需 SPI、有效电机模型和速度环 PI，关闭弱磁与补偿，电流不超过额定值和 5 A")
    directory.mkdir()
    records=[]
    for i in range(8):
        frames,_=capture(link,cfg,current,2,None,directory/f'base{i}')
        records.append((frames,.001))
    return verify_tables(link,serial,current,directory,cfg,records)


def verify_tables(link,serial,current,directory,cfg,records):
    table,_=crawl_map.learn(records,cfg['motor_ke'],cfg['motor_j'],cfg['motor_b'])
    limit=min(600,int(120*current))
    table=np.rint(table*(limit/600)).astype('<i2')
    pairs=[]
    for n in (2,1):
        candidate=table if n==2 else accepted.copy()
        passed=[]
        for i in range(8):
            d=directory/f'hold{n}-{i}'
            frames,ok=capture(link,cfg,current,n,candidate,d)
            if ok:
                passed.append(d)
                if len(passed)==2:
                    break
            else:
                passed.clear()
                candidate=refine(candidate,frames,n,cfg)
                candidate=np.rint(candidate*min(1,limit/max(1,np.max(abs(candidate))))).astype('<i2')
        if len(passed)!=2:
            raise ValueError("未连续两次达标，保留记录，不生成配置")
        accepted=candidate
        pairs.insert(0,passed)
    return anticog.verified_profile(serial,pairs)
