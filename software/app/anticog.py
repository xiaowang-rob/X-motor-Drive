"""Verified forward-only anti-cogging profiles. No motion on import or install."""
import json
from pathlib import Path
import numpy as np
from app.crawl_map import packets
from app.mechanical import low_speed_report
from protocol import FbId


def verified_profile(serial, pairs):
    """pairs contains two consecutive successful capture directories per speed."""
    profile = dict(version=1, serial=serial, tables=[], hashes=[])
    if not serial or len(pairs)!=2:
        raise ValueError("需要设备序列号和两档复验")
    seen=set()
    for n, dirs in enumerate(pairs,1):
        if len(dirs)!=2:
            raise ValueError("每档需两轮独立复验")
        for src in dirs:
            d=Path(src)
            state=json.loads((d/'status.json').read_text())
            if state['missing'] or state['reply']!='9100' or state['heartbeat']['duty'] or state['heartbeat']['fault']!='NONE':
                raise ValueError("采样丢点、故障或未释放")
            cfg=json.loads((d/'tuned.json').read_text())
            if cfg != profile.setdefault("parameters",cfg):
                raise ValueError("复验参数不一致")
            raw=(d/'sweep.bin').read_bytes()
            if raw in seen:
                raise ValueError("复验数据重复")
            seen.add(raw)
            x=np.frombuffer(raw,dtype='u1,3<f4,<u4,<u4')
            if not np.all(x['f0']==3) or not np.all(np.diff(x['f2'])==1):
                raise ValueError("复验波形不连续")
            frames=x['f1'].astype(float)
            report,=low_speed_report(frames,.001,hold=n)
            angle=np.unwrap(frames[600:3300,2])
            if (not report[-1] or np.max(abs(np.diff(angle)))>.05 or
                    abs(angle[-1]-angle[0]-report[1]*2.699)>.1 or
                    np.min(angle[100:]-angle[:-100])<=.05*n):
                raise ValueError("复验速度或角位移未达标")
            z=np.fromfile(d/'map.bin',dtype='<i2')
            _,start=packets(z,cfg['motor_ke'],cfg['motor_rated_current'],n)
            if len(profile['tables'])<n:
                profile['tables'].append(z.tolist())
                profile['hashes'].append(start[9:].hex())
            elif profile['tables'][-1]!=z.tolist():
                raise ValueError("复验表不一致")
    return profile


def transactions(profile,serial,parameters):
    if (not serial or profile['version']!=1 or profile['serial']!=serial or
            parameters!=profile['parameters'] or parameters['rotor_enc']!=3 or
            parameters['fw_enable'] or parameters['ripple_enable'] or
            len(profile['tables'])!=2 or len(profile['hashes'])!=2):
        raise ValueError("设备或参数不匹配，请先核对电机、编码器和 PI")
    steps=[]
    hashes=b''
    for n,z in enumerate(profile['tables'],1):
        blocks,start=packets(z,parameters['motor_ke'],parameters['motor_rated_current'],n)
        digest=start[9:]
        if profile['hashes'][n-1]!=digest.hex():
            raise ValueError("整圈表校验失败")
        hashes+=digest
        steps.extend(blocks)
        steps.append((bytes([5+n])+digest,bytes([FbId.FB_EXECUTE,n])+hashes.ljust(8,b'\0')))
    ack=bytes([FbId.FB_EXECUTE,3])+hashes
    steps.extend([(bytes([8])+hashes,ack),(bytes([10]),ack)])
    return steps


def status(request):
    reply=request(bytes([10]))
    if not reply or len(reply)!=10 or reply[0]!=FbId.FB_EXECUTE or reply[1]>3:
        raise ValueError("无法读取整圈补偿状态")
    return reply[1],reply[2:].hex()


def clear(request):
    if request(bytes([9]))!=bytes([FbId.FB_EXECUTE])+bytes(9) or status(request)!=(0,'00'*8):
        raise ValueError("整圈补偿未确认关闭")


def install(request,profile,serial,parameters):
    steps=transactions(profile,serial,parameters)
    if status(request)[0]:
        raise ValueError("请先在停机状态清除已有整圈表")
    try:
        for packet,expected in steps:
            if request(packet)!=expected:
                raise ValueError("整圈表回读不一致")
    except Exception:
        clear(request)
        raise
