"""V16.3 bidirectional 4-order auto-calibration and normal-mode verification CLI."""
import argparse
import json
import time
from pathlib import Path

import numpy as np

from app import anticog, directional_runner, ripple
from app.anticog_runner import read_config
from app.mechanical import LOW_SPEED_CHANNELS
from debug_cli import CmdId, Link, codec, scan_usb_devices
from protocol import eMotorState


def _run_normal_sequence(link, cfg, speeds, dwell_s=1.8):
    """Run normal velocity mode sequence (e.g. [5, 4, -4, -5, 0]) and record 1 kHz stream."""
    directional_runner._guard(link, cfg, idle=True)
    decoder = codec.StreamDecoder(LOW_SPEED_CHANNELS, timed=True)
    frames = []
    marks = []
    active = False
    last = time.monotonic()

    def collect():
        nonlocal last
        directional_runner._guard(link, cfg, idle=False)
        while link.stream_buf:
            last, data = link.stream_buf.popleft()
            frames.extend(decoder.decode_packet(data))
        if decoder.missing or time.monotonic() - last > 0.25:
            raise RuntimeError(f"采样中断 (missing={decoder.missing})")

    link.stream_buf.clear()
    try:
        if link.request(CmdId.CMD_DATA_STREAM_SET,
                        codec.pack_stream_set(LOW_SPEED_CHANNELS) + codec.STREAM_TIMED) != b"\x91":
            raise RuntimeError("订阅失败")
        time.sleep(0.18)
        collect()
        directional_runner._guard(link, cfg, idle=True)
        frames.clear()
        active = True
        link.send_nowait(CmdId.CMD_CTRL_CONFIG, codec.pack_ctrl_config(eMotorState.MOTOR_SPEED_MODE))
        time.sleep(0.08)
        for spd in speeds:
            collect()
            marks.append(len(frames))
            link.send_nowait(CmdId.CMD_PID_VEL_CTRL, codec.pack_single(float(spd)))
            t_step = time.monotonic()
            hold = 0.6 if spd == 0 else dwell_s
            while time.monotonic() - t_step < hold:
                time.sleep(0.01)
                collect()
        link.request(CmdId.CMD_DISABLE, b"", timeout=0.6)
        time.sleep(0.2)
        directional_runner._guard(link, cfg, idle=True)
        active = False
    finally:
        try:
            if active:
                link.request(CmdId.CMD_DISABLE, b"", timeout=0.6)
        finally:
            if link.request(CmdId.CMD_DATA_STREAM_SET, b"\x00", timeout=0.6) != b"\x91":
                raise RuntimeError("退订失败")

    return np.asarray(frames, dtype=float), np.asarray(marks, dtype=int)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("calibrate", "verify-normal"))
    parser.add_argument("--serial", required=True)
    parser.add_argument("--file", type=Path, required=True)
    parser.add_argument("--current", type=float, default=5.0)
    parser.add_argument("--out-dir", type=Path)
    parser.add_argument("--high-speed", action="store_true",
                        help="In verify-normal, also test +20/+60/-60/0 rad/s exit check")
    parser.add_argument("--start-unloaded", action="store_true",
                        help="Explicit safety flag required to spin the unloaded rotor")
    args = parser.parse_args()
    if not args.start_unloaded:
        parser.error("需要显式 --start-unloaded 确认空载台架安全")

    devices = [d for d in scan_usb_devices() if (d["vid"], d["pid"]) == (0x0483, 0x5760)]
    if len(devices) != 1:
        parser.error("需连接唯一 XDr-S 并关闭其他占用进程")

    link = Link(devices[0])
    request = lambda pkt: link.request(CmdId.CMD_SPEED_RIPPLE, pkt)
    try:
        link.open()
        if link.transport._device.serial_number != args.serial:
            raise ValueError("序列号不匹配")
        time.sleep(0.35)
        if args.action == "calibrate":
            if args.file.exists():
                raise ValueError(f"目标文件已存在: {args.file}")
            out_dir = args.out_dir or Path(str(args.file) + ".runs")
            profile = directional_runner.calibrate(link, args.serial, args.current, out_dir)
            args.file.write_text(json.dumps(profile, indent=2, allow_nan=False), encoding="utf-8")
            print(f"CALIBRATE_OK -> {args.file}", flush=True)
        elif args.action == "verify-normal":
            cfg = read_config(link)
            directional_runner._guard(link, cfg, idle=True)
            if anticog.status(request)[0]:
                raise ValueError("请先清除整圈补偿")
            if ripple.unpack(request(ripple.pack(0)))[0] == 2:
                raise ValueError("请先关闭当前谐波补偿")
            profile = json.loads(args.file.read_text(encoding="utf-8"))
            out_dir = args.out_dir or args.file.parent
            out_dir.mkdir(parents=True, exist_ok=True)
            seq = [5, 4, -4, -5, 0]
            print("[verify-normal] running baseline (off) ...", flush=True)
            off_arr, off_marks = _run_normal_sequence(link, cfg, seq)
            ripple.install_directional(request, profile, args.serial, cfg)
            try:
                print("[verify-normal] running compensated (on) ...", flush=True)
                on_arr, on_marks = _run_normal_sequence(link, cfg, seq)
                hi_arr, hi_marks = np.empty((0, 3)), np.empty((0,), dtype=int)
                if args.high_speed:
                    print("[verify-normal] running high-speed exit (+20/+60/-60/0) ...", flush=True)
                    hi_arr, hi_marks = _run_normal_sequence(link, cfg, [20, 60, -60, 0], dwell_s=1.2)
            finally:
                request(ripple.pack(3))
            np.savez_compressed(
                out_dir / "verify_normal.npz",
                off=off_arr, off_marks=off_marks,
                on=on_arr, on_marks=on_marks,
                hi=hi_arr, hi_marks=hi_marks,
            )
            print("VERIFY_NORMAL_OK", flush=True)
    finally:
        link.close()


if __name__ == "__main__":
    main()
