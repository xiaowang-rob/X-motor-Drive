"""USB bidirectional 4-order calibration runner for both GUI and CLI."""
import json
from time import monotonic, sleep

import numpy as np

from app import anticog, directional_cal as dcal, ripple
from app.anticog_runner import read_config
from app.mechanical import LOW_SPEED_CHANNELS
from app.services import payload_codec as codec
from protocol import CmdId


def _emit(link, text):
    progress = getattr(link, "progress", None)
    if progress:
        progress(text)
    else:
        print(text, flush=True)


def _guard(link, cfg, idle=False):
    cancelled = getattr(link, "cancelled", None)
    if cancelled is not None and cancelled.is_set():
        raise RuntimeError("操作已中止")
    ts, h = link.last_heartbeat
    if (link.failed or monotonic() - ts > 0.4 or h[1] or h[0] not in (0, 1, 4)
            or not cfg["undervoltage_threshold"] < h[2] < cfg["overvoltage_threshold"]
            or (idle and (h[0] or h[6]))):
        raise RuntimeError(f"设备未就绪、故障或心跳中断: hb={h}")


def run_e3_hold(link, cfg, current, speed, direction, terms=None):
    """Run one 4.25 s timed E3 hold (baseline if terms is None, else 29B 4-order trial)."""
    _guard(link, cfg, idle=True)
    if terms is None:
        if direction == 1:
            start = codec.pack_mechanical_sweep(cfg["motor_ke"], current, low_speed=True, hold=speed)
        else:
            start = dcal.pack_trial_sweep(cfg["motor_ke"], current, speed, -1,
                                          [(189, 1, 0), (190, 1, 0), (191, 1, 0), (192, 1, 0)])
    else:
        start = dcal.pack_trial_sweep(cfg["motor_ke"], current, speed, direction, terms)

    decoder = codec.StreamDecoder(LOW_SPEED_CHANNELS, timed=True)
    frames = []
    active = False
    last = monotonic()

    def collect():
        nonlocal last
        _guard(link, cfg, idle=False)
        while link.stream_buf:
            last, data = link.stream_buf.popleft()
            frames.extend(decoder.decode_packet(data))
        if decoder.missing or monotonic() - last > 0.25:
            raise RuntimeError(f"采样中断 (missing={decoder.missing})")

    link.stream_buf.clear()
    try:
        if link.request(CmdId.CMD_DATA_STREAM_SET,
                        codec.pack_stream_set(LOW_SPEED_CHANNELS) + codec.STREAM_TIMED) != b"\x91":
            raise RuntimeError("订阅失败")
        sleep(0.18)
        collect()
        if len(frames) < 150 or any(abs(v) > 1 or abs(q) > 0.25 for v, q, _ in frames):
            raise RuntimeError("静止预检未通过")
        _guard(link, cfg, idle=True)
        frames.clear()
        t0 = monotonic()
        active = True
        link.send_nowait(CmdId.CMD_MECH_TUNNING, start)
        while monotonic() - t0 < 5.5:
            sleep(0.005)
            collect()
            replies = [b for at, c, b in list(link.frame_log) if at >= t0 and c == CmdId.CMD_MECH_TUNNING]
            if replies:
                if replies[0] != b"\x91\x00":
                    raise RuntimeError("固件中止 " + replies[0].hex())
                break
        else:
            raise RuntimeError("辨识超时")
        sleep(0.32)
        _guard(link, cfg, idle=True)
        active = False
    finally:
        try:
            if active:
                link.request(CmdId.CMD_DISABLE, b"", timeout=0.6)
        finally:
            if link.request(CmdId.CMD_DATA_STREAM_SET, b"\x00", timeout=0.6) != b"\x91":
                raise RuntimeError("退订失败")

    arr = np.asarray(frames, dtype=float)
    metrics = dcal.evaluate_hold(arr, 0.001, speed, direction)
    if abs(metrics["mean"] - speed) > 0.1 * speed or metrics["min_100ms"] <= 0 or metrics["peak_iq"] >= 2.5:
        raise ValueError(f"跟踪或电流异常: {metrics}")
    return arr, metrics


def _calibrate_direction(link, cfg, current, direction, out_dir):
    tag = "正向" if direction == 1 else "反向"
    key = "fwd" if direction == 1 else "rev"
    _emit(link, f"[{tag}] 1/3 采集无补偿 4、5 rad/s 基线…")
    b4, m_b4 = run_e3_hold(link, cfg, current, 4, direction, terms=None)
    _emit(link, f"  {tag}基线 4 rad/s · 波动率 {m_b4['ripple_pct']:.2f}% · 最低百毫秒 {m_b4['min_100ms']:.3f}")
    b5, m_b5 = run_e3_hold(link, cfg, current, 5, direction, terms=None)
    _emit(link, f"  {tag}基线 5 rad/s · 波动率 {m_b5['ripple_pct']:.2f}% · 最低百毫秒 {m_b5['min_100ms']:.3f}")

    init_terms = dcal.select_initial_terms(b4, b5, 0.001, cfg, direction)
    _emit(link, f"[{tag}] 2/3 试补偿 {init_terms}…")
    t4, m_t4 = run_e3_hold(link, cfg, current, 4, direction, terms=init_terms)
    _emit(link, f"  {tag}试补偿 4 rad/s · 波动率 {m_t4['ripple_pct']:.2f}% · 最低百毫秒 {m_t4['min_100ms']:.3f}")
    t5, m_t5 = run_e3_hold(link, cfg, current, 5, direction, terms=init_terms)
    _emit(link, f"  {tag}试补偿 5 rad/s · 波动率 {m_t5['ripple_pct']:.2f}% · 最低百毫秒 {m_t5['min_100ms']:.3f}")

    ref_terms = dcal.refine_terms(b4, b5, t4, t5, 0.001, init_terms, cfg, direction)
    _emit(link, f"[{tag}] 3/3 精调复验 {ref_terms}…")
    r4, m_r4 = run_e3_hold(link, cfg, current, 4, direction, terms=ref_terms)
    _emit(link, f"  {tag}复验 4 rad/s · 波动率 {m_r4['ripple_pct']:.2f}% · 最低百毫秒 {m_r4['min_100ms']:.3f}")
    r5, m_r5 = run_e3_hold(link, cfg, current, 5, direction, terms=ref_terms)
    _emit(link, f"  {tag}复验 5 rad/s · 波动率 {m_r5['ripple_pct']:.2f}% · 最低百毫秒 {m_r5['min_100ms']:.3f}")

    trial_score = m_t4["ripple_pct"] + m_t5["ripple_pct"]
    ref_score = m_r4["ripple_pct"] + m_r5["ripple_pct"]
    if ref_score <= trial_score:
        best_terms, best_m4, best_m5, picked = ref_terms, m_r4, m_r5, "refined"
    else:
        best_terms, best_m4, best_m5, picked = init_terms, m_t4, m_t5, "trial_rollback"
        _emit(link, f"[{tag}] 精调未优于试补偿，已自动回退至试补偿系数")

    np.savez_compressed(
        out_dir / f"{key}_runs.npz",
        b4=b4, b5=b5, t4=t4, t5=t5, r4=r4, r5=r5,
    )
    summary = {
        "direction": direction,
        "picked": picked,
        "init_terms": [list(x) for x in init_terms],
        "refined_terms": [list(x) for x in ref_terms],
        "best_terms": [list(x) for x in best_terms],
        "baseline": {"4": m_b4, "5": m_b5},
        "trial": {"4": m_t4, "5": m_t5},
        "refined": {"4": m_r4, "5": m_r5},
    }
    if not (best_m4["passed"] and best_m5["passed"]
            and best_m4["ripple_pct"] < m_b4["ripple_pct"]
            and best_m5["ripple_pct"] < m_b5["ripple_pct"]):
        raise RuntimeError(f"[{tag}] 双向四阶校准未达验收门限")
    return best_terms, summary


def calibrate(link, serial, current, directory):
    """Run full forward + reverse 4-order calibration and return XDr-directional-v1 profile."""
    cfg = read_config(link)
    _guard(link, cfg, idle=True)
    if cfg["rotor_enc"] != 3 or cfg["fw_enable"] or cfg["ripple_enable"]:
        raise ValueError("仅支持 SPI 磁编且需关闭弱磁与谐波补偿")
    if current <= 0 or current > min(5.0, float(cfg["motor_rated_current"])):
        raise ValueError("校准电流必须大于 0 且不超过 5 A 与额定电流")
    request = lambda pkt: link.request(CmdId.CMD_SPEED_RIPPLE, pkt)
    if anticog.status(request)[0]:
        raise ValueError("请先清除整圈补偿")
    if ripple.unpack(request(ripple.pack(0)))[0] == 2:
        raise ValueError("请先关闭当前谐波补偿")
    directory.mkdir(parents=True, exist_ok=False)
    fwd, s_fwd = _calibrate_direction(link, cfg, current, 1, directory)
    rev, s_rev = _calibrate_direction(link, cfg, current, -1, directory)
    profile = dcal.build_profile(serial, cfg, fwd, rev)
    (directory / "summary.json").write_text(
        json.dumps({"serial": serial, "fwd": s_fwd, "rev": s_rev}, indent=2),
        encoding="utf-8",
    )
    return profile
