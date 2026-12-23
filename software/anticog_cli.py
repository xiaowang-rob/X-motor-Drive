"""USB calibration and profile management. Only calibrate starts motion."""
import argparse
import json
import time
from pathlib import Path
from app import anticog
from debug_cli import Link,codec,CmdId,scan_usb_devices
from app.anticog_runner import calibrate,read_config


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action",choices=("export","install","clear","status","calibrate"))
    parser.add_argument("--serial",required=True)
    parser.add_argument("--file",type=Path)
    parser.add_argument("--runs",nargs=4,help="1 rad/s twice, then 2 rad/s twice")
    parser.add_argument("--current",type=float)
    parser.add_argument("--start-unloaded",action="store_true",
                        help="Start up to 24 forward 1/2 rad/s holds, 4.25 s each, Ctrl+C to release")
    args=parser.parse_args()
    if args.action=="calibrate" and (not args.start_unloaded or not args.current or not args.file or args.file.exists()):
        parser.error("calibrate requires --start-unloaded --current A --file NEW.json")
    if args.action in ("install","export") and not args.file:
        parser.error("--file is required")
    if args.action=="export":
        if not args.runs:
            parser.error("--runs is required")
        profile=anticog.verified_profile(args.serial,[args.runs[:2],args.runs[2:]])
        anticog.transactions(profile,args.serial,profile["parameters"])
        with args.file.open("x",encoding="utf8") as f:
            json.dump(profile,f,indent=2,allow_nan=False)
        return
    devices=[d for d in scan_usb_devices() if (d["vid"],d["pid"])==(0x483,0x5760)]
    if len(devices)!=1:
        parser.error("需连接唯一 XDr-S 并退出图形上位机")
    link=Link(devices[0])
    def request(packet):
        return link.request(CmdId.CMD_SPEED_RIPPLE,packet)
    try:
        link.open()
        if link.transport._device.serial_number!=args.serial:
            raise ValueError("序列号不匹配")
        time.sleep(.35)
        ts,h=link.last_heartbeat
        if link.failed or time.monotonic()-ts>.4 or h[0] or h[6]:
            raise ValueError("请先释放电机")
        if args.action=="calibrate":
            profile=calibrate(link,args.serial,args.current,Path(str(args.file)+".runs"))
            with args.file.open("x",encoding="utf8") as f:
                json.dump(profile,f,indent=2,allow_nan=False)
            return
        if args.action=="clear":
            anticog.clear(request)
        if args.action=="install":
            profile=json.loads(args.file.read_text(encoding="utf8"))
            cfg=read_config(link)
            anticog.install(request,profile,args.serial,cfg)
        state,digest=anticog.status(request)
        print(("关闭","已加载第一档","已加载两档","已启用")[state],digest)
    finally:
        link.close()


if __name__=="__main__":
    main()
