#!/usr/bin/env python3
"""无头硬件调试闭环：常驻守护进程 + Unix socket CLI。

守护进程独占 XDr USB Vendor Bulk 接口，每 200ms 发心跳维持固件
`_host_connected`（固件 1s 无心跳即停数据流），缓存回包与示波数据流，
掉线/复位后自动重连。CLI 通过 Unix socket 发 JSON 请求，跨进程可用，
适合脚本化「发送指令 → 观测回传 → 记录数据」的闭环调试。

复用 protocol 元数据、payload_codec 与 UsbTransport，不依赖 Qt。
与 GUI 上位机互斥：同一时刻只能有一个进程 claim 接口 0，使用前先断开 GUI。

用法（仓库根目录，.venv 解释器）：
  .venv/bin/python xdr-tool/debug_cli.py scan
  .venv/bin/python xdr-tool/debug_cli.py status            # 自动拉起守护进程
  .venv/bin/python xdr-tool/debug_cli.py param get motor_rs
  .venv/bin/python xdr-tool/debug_cli.py param set qclkp 0.5 --apply
  .venv/bin/python xdr-tool/debug_cli.py ask vbus
  .venv/bin/python xdr-tool/debug_cli.py stream current_q current_d_ref duty \
      --seconds 2 --csv /tmp/wave.csv
  .venv/bin/python xdr-tool/debug_cli.py stop

安全：连接与观测类命令不改变电机输出；ctrl / target / calib 会实际驱动
电机，仅在台架确认安全后使用。控制类命令固件成功时静默、失败才回包。
"""

import argparse
import csv
import json
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque

from protocol import (
    CmdId, FbId, PARAMETERS, PARAM_BY_NAME, OBSDATA, OBS_BY_NAME,
    Pidx, Didx, eMotorState,
)
from app.services import payload_codec as codec
from app.services.usb_discovery import scan_usb_devices
from app.services.usb_transport import UsbTransport, UsbFrameParser, build_usb_packet

if os.name == "nt":
    import tempfile
    import hashlib
    import hmac
    import queue
    import secrets
    from multiprocessing.connection import Client, Listener

    def _pipe(path):
        key = hashlib.sha256(os.path.abspath(path).encode()).hexdigest()[:32]
        return "\\\\.\\pipe\\xdr-" + key

    SOCK_PATH = os.path.join(tempfile.gettempdir(), "xdr-debug.sock")
    DAEMON_LOG = os.path.join(tempfile.gettempdir(), "xdr-debug-daemon.log")
else:
    SOCK_PATH = f"/tmp/xdr-debug-{os.getuid()}.sock"
    DAEMON_LOG = f"/tmp/xdr-debug-daemon-{os.getuid()}.log"
HEARTBEAT_INTERVAL_S = 0.2
LINK_RX_TIMEOUT_S = 3.0
STREAM_BUF_MAX = 8192
FRAME_LOG_MAX = 200

# 参数/观测项别名：id_name（PARAM_MOTOR_RS）与 field 名（motor_rs）都接受。
PARAM_ALIAS = {}
for _meta in PARAMETERS.values():
    PARAM_ALIAS[_meta.id_name] = _meta
    PARAM_ALIAS[_meta.field] = _meta
OBS_ALIAS = {}
for _meta in OBSDATA.values():
    OBS_ALIAS[_meta.id_name] = _meta
    OBS_ALIAS[_meta.field] = _meta
CMD_ALIAS = {name: getattr(CmdId, name) for name in dir(CmdId) if name.startswith("CMD_")}
MODE_ALIAS = {name: getattr(eMotorState, name) for name in dir(eMotorState)
              if name.startswith("MOTOR_")}

# 固件成功时静默的命令（失败才回 FB_FAILURE），发送后不等回包。
SILENT_ON_SUCCESS = frozenset((
    CmdId.CMD_CTRL_CONFIG, CmdId.CMD_OPENLOOP_CTRL, CmdId.CMD_CUR_TAU_CTRL,
    CmdId.CMD_PID_VEL_CTRL, CmdId.CMD_PID_POS_CTRL, CmdId.CMD_MIT_CTRL,
    CmdId.CMD_SET_ZERO_POS, CmdId.CMD_SYSTEM_RESET,
))


def resolve_param(key):
    if isinstance(key, int):
        return PARAMETERS[key]
    meta = PARAM_ALIAS.get(str(key))
    if meta is None:
        raise ValueError(f"未知参数：{key}（可用 id、PARAM_* 或 field 名）")
    return meta


def resolve_obs(key):
    if isinstance(key, int):
        return OBSDATA[key]
    meta = OBS_ALIAS.get(str(key))
    if meta is None:
        raise ValueError(f"未知观测项：{key}（可用 id、DATA_* 或 field 名）")
    return meta


def resolve_cmd(key):
    if isinstance(key, int):
        return key
    if str(key) in CMD_ALIAS:
        return CMD_ALIAS[str(key)]
    raise ValueError(f"未知命令：{key}")


def cmd_name(cmd_id):
    for name, value in CMD_ALIAS.items():
        if value == cmd_id:
            return name
    return f"0x{cmd_id:02X}"


def option_text(meta, value):
    if meta.options:
        for text, option in meta.options:
            if option == value:
                return text
    return value


class Waiter:
    __slots__ = ("cmd", "match", "event", "payload")

    def __init__(self, cmd, match):
        self.cmd = cmd
        self.match = match
        self.event = threading.Event()
        self.payload = None


class Link:
    """一条 USB 连接：读线程拆帧分发，心跳线程保活，写串行化。"""

    def __init__(self, entry, transport=None):
        self.entry = entry
        self.transport = transport if transport is not None else UsbTransport()
        self.parser = UsbFrameParser()
        self.write_lock = threading.Lock()
        self.waiters = []
        self.waiters_lock = threading.Lock()
        self.frame_log = deque(maxlen=FRAME_LOG_MAX)
        self.stream_buf = deque(maxlen=STREAM_BUF_MAX)
        self.stream_layout = ()
        self.capture = None
        self.last_heartbeat = None      # (ts, values)
        self.last_rx = 0.0
        self.fw_versions = None
        self.failed = None              # 失败原因字符串
        self.stop = threading.Event()
        self.threads = []

    def open(self):
        self.transport.open(self.entry)
        self.last_rx = self.opened_at = time.monotonic()
        for target, name in ((self._reader_loop, "UsbReader"),
                             (self._heartbeat_loop, "UsbHeartbeat")):
            thread = threading.Thread(target=target, daemon=True, name=name)
            thread.start()
            self.threads.append(thread)
        reply = self.request(CmdId.CMD_CONNECT, b"\x01", timeout=3.0)
        self.fw_versions = codec.unpack_connect_versions(reply)
        return self.fw_versions

    def close(self):
        self.stop.set()
        for thread in self.threads:
            if thread is not threading.current_thread():
                thread.join(timeout=2.0)
        try:
            self.transport.close()
        except Exception:
            pass
        self.fail_waiters("连接关闭")

    def fail_waiters(self, reason):
        with self.waiters_lock:
            waiters, self.waiters = self.waiters, []
        for waiter in waiters:
            waiter.payload = None
            waiter.event.set()
        self.failed = self.failed or reason

    # ---------- 收发 ----------
    def _write(self, cmd_id, payload):
        with self.write_lock:
            self.transport.write(build_usb_packet(cmd_id, payload))

    def request(self, cmd_id, payload=b"", timeout=2.0, match=None):
        """发送并等待同 ID 回包；match 可进一步按 payload 过滤。"""
        waiter = Waiter(cmd_id, match)
        with self.waiters_lock:
            self.waiters.append(waiter)
        try:
            self._write(cmd_id, payload)
            if not waiter.event.wait(timeout):
                raise TimeoutError(f"{cmd_name(cmd_id)} 等待回包超时（{timeout}s）")
            if waiter.payload is None:
                raise ConnectionError(self.failed or "连接中断")
            return waiter.payload
        finally:
            with self.waiters_lock:
                if waiter in self.waiters:
                    self.waiters.remove(waiter)

    def send_nowait(self, cmd_id, payload=b""):
        self._write(cmd_id, payload)

    def _reader_loop(self):
        while not self.stop.is_set():
            try:
                data = self.transport.read()
            except Exception as error:
                self.failed = f"USB 读取失败：{error}"
                self.fail_waiters(self.failed)
                return
            for cmd_id, payload in self.parser.feed(data):
                self._dispatch(cmd_id, payload)

    def _heartbeat_loop(self):
        while not self.stop.is_set():
            try:
                last = self.last_heartbeat[0] if self.last_heartbeat else self.opened_at
                if time.monotonic() - last > LINK_RX_TIMEOUT_S:
                    raise TimeoutError("未收到有效心跳")
                self._write(CmdId.CMD_HEARTBEAT, b"\x01")
            except Exception as error:
                self.failed = f"心跳发送失败：{error}"
                self.fail_waiters(self.failed)
                return
            self.stop.wait(HEARTBEAT_INTERVAL_S)

    def _dispatch(self, cmd_id, payload):
        now = time.monotonic()
        self.last_rx = now
        if cmd_id == CmdId.CMD_DATA_STREAM:
            self.stream_buf.append((now, payload))
            capture = self.capture
            if capture is not None and now <= capture["end"]:
                try:
                    values = codec.unpack_data_stream(payload, capture["layout"])
                except (TypeError, ValueError, struct.error):
                    capture["errors"] += 1
                else:
                    capture["rows"].append((now - capture["t0"], values))
            return
        if cmd_id == CmdId.CMD_HEARTBEAT:
            try:
                self.last_heartbeat = (now, codec.unpack_heartbeat(payload))
            except (TypeError, ValueError, struct.error):
                pass
            self._fulfill(cmd_id, payload)
            return
        self.frame_log.append((now, cmd_id, payload))
        self._fulfill(cmd_id, payload)

    def _fulfill(self, cmd_id, payload):
        with self.waiters_lock:
            for waiter in self.waiters:
                if waiter.cmd != cmd_id:
                    continue
                if waiter.match is not None and not waiter.match(payload):
                    continue
                waiter.payload = payload
                waiter.event.set()
                self.waiters.remove(waiter)
                break

    # ---------- 状态 ----------
    def rx_age(self):
        return time.monotonic() - self.last_rx if self.last_rx else None

    def heartbeat_dict(self):
        if self.last_heartbeat is None:
            return None
        ts, values = self.last_heartbeat
        state, fault, vbus, driver_temp, motor_temp = values[:5]
        result = {
            "age_s": round(time.monotonic() - ts, 3),
            "state": option_text(OBSDATA[Didx.DATA_MOTOR_STATE], state),
            "fault": option_text(OBSDATA[Didx.DATA_FAULT], fault),
            "vbus_V": vbus,
            "driver_temp_C": driver_temp,
            "motor_temp_C": motor_temp,
        }
        if len(values) >= 8:
            result.update(current_A=values[5], duty=values[6], rated_current_A=values[7])
        return result


class Session:
    """守护进程主体：socket 服务 + 连接监督（掉线自动重连）。"""

    def __init__(self, sock_path=SOCK_PATH, entry=None, transport_factory=None):
        self.sock_path = sock_path
        self.entry = entry
        self.transport_factory = transport_factory or UsbTransport
        self.link = None
        self.shutdown = False
        self.started = time.monotonic()
        self.reconnects = 0
        self.last_error = None
        self._next_attempt = 0.0
        self._server = None

    # ---------- 连接监督 ----------
    def _find_entry(self):
        entries = scan_usb_devices()
        if not entries:
            return None
        if self.entry:
            for item in entries:
                if item["device"] == self.entry["device"]:
                    return item
            # 复位/重烧后 bus:address 会变，按 VID/PID 兜底。
            for item in entries:
                if (item["vid"], item["pid"]) == (self.entry["vid"], self.entry["pid"]):
                    return item
            return None
        return entries[0]

    def _supervise(self):
        if self.shutdown:
            return
        link = self.link
        if link is not None:
            dead = link.failed or (link.rx_age() or 0) > LINK_RX_TIMEOUT_S
            if not dead:
                return
            self.last_error = link.failed or "心跳/回包超时"
            if link.capture is not None:
                link.capture["link_lost"] = True
            link.close()
            self.link = None
            self.reconnects += 1
        if time.monotonic() < self._next_attempt:
            return
        self._next_attempt = time.monotonic() + 0.5
        try:
            entry = self._find_entry()
            if entry is None:
                self.last_error = "未找到 XDr USB 设备"
                return
            link = Link(entry, self.transport_factory())
            try:
                link.open()
            except Exception:
                link.close()
                raise
        except Exception as error:
            self.last_error = f"连接失败：{error}"
            self._next_attempt = time.monotonic() + 1.0
            return
        self.link = link
        self.entry = entry
        self.last_error = None

    # ---------- socket 服务 ----------
    def _serve_pipe(self):
        # Windows Python lacks AF_UNIX. Keep local JSON RPC, never unpickle input.
        inbox = queue.Queue(maxsize=1)
        address = _pipe(self.sock_path)
        auth = secrets.token_bytes(32)
        with Listener(address, family="AF_PIPE") as listener:
            def accept():
                try:
                    inbox.put(listener.accept())
                except OSError as error:
                    inbox.put(error)

            with open(self.sock_path, "xb") as marker:
                marker.write(auth)
            worker = None
            try:
                while not self.shutdown:
                    self._supervise()
                    if worker is None:
                        worker = threading.Thread(target=accept, daemon=True)
                        worker.start()
                    try:
                        conn = inbox.get(timeout=0.2)
                    except queue.Empty:
                        continue
                    worker = None
                    if isinstance(conn, OSError):
                        raise conn
                    with conn:
                        try:
                            nonce = secrets.token_bytes(32)
                            conn.send_bytes(nonce)
                            if not conn.poll(2):
                                continue
                            raw = conn.recv_bytes(1048576)
                            mac = hmac.digest(auth, nonce + raw[32:], "sha256")
                            if not secrets.compare_digest(raw[:32], mac):
                                continue
                            request = json.loads(raw[32:])
                            response = self.handle(request["op"], request.get("args") or {})
                            conn.send_bytes(json.dumps(response).encode())
                        except (ValueError, OSError, EOFError, KeyError, TypeError):
                            continue
            finally:
                if worker is not None and worker.is_alive():
                    with Client(address, family="AF_PIPE"):
                        pass
                    worker.join(1)
                    if not inbox.empty():
                        pending = inbox.get()
                        if not isinstance(pending, OSError):
                            pending.close()
                self._cleanup()

    def serve(self):
        if os.name == "nt":
            return self._serve_pipe()
        self._bind_socket()
        try:
            while not self.shutdown:
                self._supervise()
                try:
                    conn, _ = self._server.accept()
                except socket.timeout:
                    continue
                with conn:
                    conn.settimeout(120.0)
                    try:
                        line = conn.makefile("r").readline()
                        if not line:
                            continue
                        request = json.loads(line)
                        response = self.handle(request.get("op"), request.get("args") or {})
                    except Exception as error:
                        response = {"ok": False, "error": f"{type(error).__name__}: {error}"}
                    try:
                        conn.sendall((json.dumps(response, ensure_ascii=False) + "\n").encode())
                    except OSError:
                        pass
        finally:
            self._cleanup()

    def _bind_socket(self):
        if os.path.exists(self.sock_path):
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                probe.settimeout(0.5)
                probe.connect(self.sock_path)
                raise SystemExit(f"守护进程已在运行：{self.sock_path}")
            except (ConnectionRefusedError, FileNotFoundError, socket.timeout):
                os.unlink(self.sock_path)
            finally:
                probe.close()
        self._server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._server.bind(self.sock_path)
        self._server.listen(8)
        self._server.settimeout(0.2)

    def _cleanup(self):
        if self.link is not None:
            try:
                self.link.send_nowait(CmdId.CMD_CONNECT, b"\x00")
            except Exception:
                pass
            self.link.close()
            self.link = None
        if self._server is not None:
            self._server.close()
        if os.path.exists(self.sock_path):
            os.unlink(self.sock_path)

    # ---------- 操作分发 ----------
    def handle(self, op, args):
        handler = getattr(self, f"op_{op}", None)
        if handler is None:
            return {"ok": False, "error": f"未知操作：{op}"}
        try:
            result = handler(args)
            return {"ok": True, **(result or {})}
        except Exception as error:
            return {"ok": False, "error": f"{type(error).__name__}: {error}"}

    def _link(self):
        if self.link is None or self.link.failed:
            raise ConnectionError(self.last_error or "设备未连接")
        return self.link

    def op_hello(self, args):
        return self.op_status(args)

    def op_status(self, args):
        link = self.link
        result = {
            "sock": self.sock_path,
            "uptime_s": round(time.monotonic() - self.started, 1),
            "reconnects": self.reconnects,
            "connected": link is not None and not link.failed,
            "device": self.entry["device"] if self.entry else None,
            "last_error": self.last_error,
        }
        if link is not None and not link.failed:
            result.update(
                fw_version=link.fw_versions[0] if link.fw_versions else None,
                hw_range=link.fw_versions[1:] if link.fw_versions else None,
                rx_age_s=round(link.rx_age(), 3),
                heartbeat=link.heartbeat_dict(),
                stream_layout=[OBSDATA[c].field for c in link.stream_layout],
                stream_buffered=len(link.stream_buf),
                capture_active=link.capture is not None,
            )
        return result

    def op_send(self, args):
        link = self._link()
        cmd = resolve_cmd(args["cmd"])
        payload = bytes.fromhex(args.get("payload_hex", ""))
        wait = args.get("wait", cmd not in SILENT_ON_SUCCESS)
        timeout = float(args.get("timeout", 1.0))
        if not wait:
            link.send_nowait(cmd, payload)
            return {"cmd": cmd_name(cmd), "sent": True, "response": None}
        match = None
        if cmd == CmdId.CMD_PARAM_READ and len(payload) == 1:
            match = lambda reply: reply and reply[0] == payload[0]
        try:
            reply = link.request(cmd, payload, timeout=timeout, match=match)
        except TimeoutError:
            return {"cmd": cmd_name(cmd), "sent": True, "response": None,
                    "note": "无回包（该类命令成功时固件静默）"}
        return {"cmd": cmd_name(cmd), "sent": True,
                "response_hex": reply.hex(" "),
                "decoded": decode_reply(cmd, payload, reply)}

    def op_param_get(self, args):
        link = self._link()
        meta = resolve_param(args["key"])
        reply = link.request(CmdId.CMD_PARAM_READ, codec.pack_param_read(meta),
                             match=lambda r: r and r[0] == meta.id)
        _, value = codec.unpack_param(reply)
        return {"param": meta.id_name, "name": meta.name, "value": value, "unit": meta.unit}

    def op_param_get_all(self, args):
        link = self._link()
        values = {}
        for meta in sorted(PARAMETERS.values(), key=lambda m: m.id):
            reply = link.request(CmdId.CMD_PARAM_READ, codec.pack_param_read(meta),
                                 match=lambda r, i=meta.id: r and r[0] == i)
            _, value = codec.unpack_param(reply)
            values[meta.field] = value
        return {"count": len(values), "values": values}

    def op_param_set(self, args):
        link = self._link()
        meta = resolve_param(args["key"])
        reply = link.request(CmdId.CMD_PARAM_WRITE, codec.pack_param(meta, args["value"]))
        ok = bool(reply) and reply[0] == FbId.FB_EXECUTE
        result = {"param": meta.id_name, "value": args["value"], "write_ok": ok}
        if ok and args.get("apply"):
            result["apply_ok"] = self.op_param_apply({})["apply_ok"]
        return result

    def op_param_apply(self, args):
        link = self._link()
        reply = link.request(CmdId.CMD_PARAM_WRITE,
                             codec.special_request("CMD_PARAM_WRITE", "apply"))
        return {"apply_ok": bool(reply) and reply[0] == FbId.FB_EXECUTE}

    def op_param_save(self, args):
        link = self._link()
        reply = link.request(CmdId.CMD_PARAM_SAVE, b"", timeout=5.0)
        return {"save_ok": bool(reply) and reply[0] == FbId.FB_EXECUTE}

    def op_param_reload(self, args):
        link = self._link()
        reply = link.request(CmdId.CMD_PARAM_RELOAD,
                             codec.special_request("CMD_PARAM_RELOAD", "all"))
        return {"reload_ok": bool(reply) and reply[0] == FbId.FB_EXECUTE}

    def op_ask(self, args):
        link = self._link()
        meta = resolve_obs(args["key"])
        reply = link.request(CmdId.CMD_DATA_ASK, bytes([meta.id]))
        value, size = codec.unpack_value(meta, reply)
        if size != len(reply):
            raise ValueError("观测回包长度无效")
        return {"obs": meta.id_name, "name": meta.name,
                "value": option_text(meta, value), "unit": meta.unit}

    def op_stream_set(self, args):
        link = self._link()
        ids = tuple(resolve_obs(key).id for key in args.get("channels", []))
        reply = link.request(CmdId.CMD_DATA_STREAM_SET, codec.pack_stream_set(ids))
        if reply != bytes([FbId.FB_EXECUTE]):
            raise ValueError("设备拒绝示波订阅")
        link.stream_layout = ids
        return {"channels": [OBSDATA[i].field for i in ids]}

    def op_stream_stop(self, args):
        return self.op_stream_set({"channels": []})

    def op_stream_tail(self, args):
        link = self._link()
        count = int(args.get("n", 10))
        layout = link.stream_layout
        if not layout:
            raise ValueError("当前无示波订阅，先执行 stream_set")
        frames = list(link.stream_buf)[-count:]
        rows = []
        for ts, payload in frames:
            try:
                rows.append({"t": round(ts, 6),
                             "values": codec.unpack_data_stream(payload, layout)})
            except (TypeError, ValueError, struct.error):
                rows.append({"t": round(ts, 6), "error": payload.hex(" ")})
        return {"channels": [OBSDATA[i].field for i in layout], "rows": rows}

    def op_stream(self, args):
        """订阅 → 采集指定时长 → 退订；可选写 CSV，返回统计与首尾样本。"""
        link = self._link()
        ids = tuple(resolve_obs(key).id for key in args.get("channels", []))
        if not ids:
            raise ValueError("至少一个示波通道")
        seconds = float(args.get("seconds", 1.0))
        if not 0 < seconds <= 120:
            raise ValueError("采集时长需在 (0, 120] 秒")
        reply = link.request(CmdId.CMD_DATA_STREAM_SET, codec.pack_stream_set(ids))
        if reply != bytes([FbId.FB_EXECUTE]):
            raise ValueError("设备拒绝示波订阅")
        link.stream_layout = ids
        time.sleep(0.01)
        link.stream_buf.clear()
        t0 = time.monotonic()
        capture = {"t0": t0, "end": t0 + seconds, "layout": ids,
                   "rows": [], "errors": 0, "link_lost": False}
        link.capture = capture
        try:
            while time.monotonic() < capture["end"] and not link.failed:
                time.sleep(0.02)
        finally:
            link.capture = None
            try:
                link.request(CmdId.CMD_DATA_STREAM_SET, codec.pack_stream_set(()))
                link.stream_layout = ()
            except Exception:
                pass
        rows = capture["rows"]
        duration = (rows[-1][0] - rows[0][0]) if len(rows) > 1 else 0.0
        fields = [OBSDATA[i].field for i in ids]
        stats = {}
        for index, field in enumerate(fields):
            column = [row[1][index] for row in rows
                      if index < len(row[1]) and isinstance(row[1][index], (int, float))
                      and math.isfinite(row[1][index])]
            if column:
                stats[field] = {"min": min(column), "max": max(column),
                                "mean": sum(column) / len(column), "n": len(column)}
        csv_path = args.get("csv")
        if csv_path and rows:
            with open(csv_path, "w", newline="") as handle:
                writer = csv.writer(handle)
                writer.writerow(["t_s", *fields])
                for t, values in rows:
                    writer.writerow([f"{t:.6f}", *values])
        return {
            "channels": fields, "rows": len(rows), "duration_s": round(duration, 4),
            "rate_hz": round(len(rows) / duration, 1) if duration > 0 else None,
            "decode_errors": capture["errors"], "link_lost": capture["link_lost"],
            "csv": csv_path if csv_path and rows else None,
            "stats": stats,
            "head": rows[:3], "tail": rows[-3:],
        }

    def op_calib(self, args):
        link = self._link()
        cmd = resolve_cmd(args["cmd"])
        if cmd not in codec.CALIBRATION_FIELDS:
            raise ValueError(f"不是校准命令：{args['cmd']}")
        payload = codec.pack_calibration(cmd, args.get("values") or {})
        reply = link.request(cmd, payload, timeout=float(args.get("timeout", 60.0)))
        if cmd == CmdId.CMD_OBS_TUNNING:
            return codec.unpack_encoder_feedback(reply)
        if cmd == CmdId.CMD_RL_DIAGNOSTIC:
            (failure, flags, r_status, l_status, rs, l0,
             residual, stage, peak, limit) = codec.unpack_rl_diagnostic(reply)
            return {"failure": failure, "flags": flags, "r_status": r_status,
                    "l_status": l_status, "rs_ohm": rs, "l0_H": l0,
                    "residual": residual, "stage": stage, "peak_A": peak, "limit_A": limit}
        return {"failure": codec.unpack_calibration_feedback(reply)}

    def op_ctrl(self, args):
        """配置控制模式（会使能电机）。MIT 分支带 kp/kd。"""
        link = self._link()
        mode = args["mode"]
        mode = MODE_ALIAS.get(mode, mode) if isinstance(mode, str) else mode
        if mode == eMotorState.MOTOR_MIT_MODE:
            payload = codec.pack_ctrl_config_mit(float(args.get("kp", 0)),
                                                 float(args.get("kd", 0)))
        else:
            payload = codec.pack_ctrl_config(mode, int(args.get("control", 0)))
        link.send_nowait(CmdId.CMD_CTRL_CONFIG, payload)
        time.sleep(0.3)
        heartbeat = link.heartbeat_dict()
        return {"mode": mode, "sent": True,
                "state_after": heartbeat["state"] if heartbeat else None,
                "fault_after": heartbeat["fault"] if heartbeat else None}

    def op_target(self, args):
        link = self._link()
        channel = args["channel"]
        value = float(args["value"])
        if channel in ("position", "位置"):
            cmd, payload = CmdId.CMD_PID_POS_CTRL, codec.pack_single(value)
        elif channel in ("mit", "MIT"):
            cmd, payload = CmdId.CMD_MIT_CTRL, codec.pack_mit_ctrl(value)
        elif channel in ("velocity", "速度"):
            cmd, payload = CmdId.CMD_PID_VEL_CTRL, codec.pack_single(value)
        elif channel in ("current", "torque", "电流", "力矩"):
            cmd, payload = CmdId.CMD_CUR_TAU_CTRL, codec.pack_current_torque(value)
        elif channel in ("openloop", "开环"):
            cmd = CmdId.CMD_OPENLOOP_CTRL
            payload = codec.pack_openloop_ctrl(float(args.get("duty", 0.0)), value)
        else:
            raise ValueError(f"未知目标通道：{channel}")
        link.send_nowait(cmd, payload)
        return {"cmd": cmd_name(cmd), "channel": channel, "value": value, "sent": True}

    def op_disable(self, args):
        link = self._link()
        reply = link.request(CmdId.CMD_DISABLE, b"")
        return {"disable_ok": bool(reply) and reply[0] == FbId.FB_EXECUTE}

    def op_set_zero(self, args):
        link = self._link()
        link.send_nowait(CmdId.CMD_SET_ZERO_POS, b"")
        return {"sent": True}

    def op_reset(self, args):
        link = self._link()
        kind = args.get("kind", "core")
        if kind == "core":
            reply = link.request(CmdId.CMD_CORE_NRST, b"")
            return {"reset": "core", "ack": bool(reply) and reply[0] == FbId.FB_EXECUTE}
        if kind == "system":
            link.send_nowait(CmdId.CMD_SYSTEM_RESET, b"")
            return {"reset": "system", "sent": True,
                    "note": "设备将复位重枚举，守护进程自动重连"}
        raise ValueError("kind 只能是 core 或 system")

    def op_log(self, args):
        link = self._link()
        count = int(args.get("n", 30))
        now = time.monotonic()
        return {"frames": [
            {"age_s": round(now - ts, 3), "cmd": cmd_name(cmd), "hex": payload.hex(" ")}
            for ts, cmd, payload in list(link.frame_log)[-count:]
        ]}

    def op_stop(self, args):
        self.shutdown = True
        return {"stopping": True}


def decode_reply(cmd, req_payload, reply):
    """尽力解码回包；无法识别时返回 None（原始 hex 仍在 response_hex）。"""
    try:
        if cmd == CmdId.CMD_CONNECT:
            app, hw_min, hw_max = codec.unpack_connect_versions(reply)
            return {"fw": app, "hw_min": hw_min, "hw_max": hw_max}
        if cmd == CmdId.CMD_HEARTBEAT:
            return {"values": codec.unpack_heartbeat(reply)}
        if cmd == CmdId.CMD_PARAM_READ and req_payload:
            meta, value = codec.unpack_param(reply)
            return {"param": meta.id_name, "value": value}
        if cmd == CmdId.CMD_DATA_ASK and len(req_payload) == 1:
            meta = OBSDATA.get(req_payload[0])
            if meta:
                value, _ = codec.unpack_value(meta, reply)
                return {"obs": meta.id_name, "value": value}
        if cmd in codec.CALIBRATION_FIELDS:
            if cmd == CmdId.CMD_OBS_TUNNING:
                return codec.unpack_encoder_feedback(reply)
            if cmd == CmdId.CMD_RL_DIAGNOSTIC:
                return {"rl_diagnostic": codec.unpack_rl_diagnostic(reply)}
            return {"failure": codec.unpack_calibration_feedback(reply)}
        if reply and reply[0] in (FbId.FB_EXECUTE, FbId.FB_FAILURE):
            return {"execute_ok": reply[0] == FbId.FB_EXECUTE}
    except (TypeError, ValueError, struct.error):
        pass
    return None


# ---------- CLI ----------
def rpc(sock_path, op, args=None, timeout=130.0):
    if os.name == "nt":
        with open(sock_path, "rb") as marker:
            auth = marker.read(32)
        with Client(_pipe(sock_path), family="AF_PIPE") as client:
            if len(auth) != 32 or not client.poll(timeout):
                raise ConnectionError("调试服务未就绪")
            nonce = client.recv_bytes(32)
            body = json.dumps({"op": op, "args": args or {}}).encode()
            client.send_bytes(hmac.digest(auth, nonce + body, "sha256") + body)
            if not client.poll(timeout):
                raise TimeoutError("守护进程无响应")
            return json.loads(client.recv_bytes())
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(timeout)
        client.connect(sock_path)
        client.sendall((json.dumps({"op": op, "args": args or {}}) + "\n").encode())
        line = client.makefile("r").readline()
    if not line:
        raise ConnectionError("守护进程无响应")
    return json.loads(line)


def ensure_daemon(sock_path):
    try:
        return rpc(sock_path, "hello", timeout=2.0)
    except (OSError, ConnectionError, ValueError):
        pass
    with open(DAEMON_LOG, "ab") as log:
        subprocess.Popen(
            [sys.executable, os.path.abspath(__file__), "--sock", sock_path, "daemon"],
            stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=os.name != "nt",
        )
    for _ in range(60):
        time.sleep(0.1)
        try:
            return rpc(sock_path, "hello", timeout=2.0)
        except (OSError, ConnectionError, ValueError):
            continue
    raise SystemExit(f"守护进程启动失败，查看日志：{DAEMON_LOG}")


def emit(result, as_json):
    if as_json:
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return
    if not result.get("ok", True):
        print(f"错误：{result.get('error')}")
        raise SystemExit(1)
    print(json.dumps(result, ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description="XDr 无头硬件调试闭环")
    parser.add_argument("--sock", default=SOCK_PATH, help="Unix socket 或 Windows 本地调试服务标记路径")
    parser.add_argument("--json", action="store_true", help="输出原始 JSON")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("scan", help="枚举 XDr USB 设备（不连接）")
    daemon_parser = sub.add_parser("daemon", help="前台运行守护进程")
    daemon_parser.add_argument("--device", help="指定 usb:vid:pid:bus:addr")
    sub.add_parser("status", help="连接与心跳状态")
    sub.add_parser("stop", help="断开设备并退出守护进程")

    send_parser = sub.add_parser("send", help="发送任意命令")
    send_parser.add_argument("cmd")
    send_parser.add_argument("--hex", default="", help="payload 十六进制")
    send_parser.add_argument("--timeout", type=float, default=1.0)
    send_parser.add_argument("--no-wait", action="store_true")

    param_parser = sub.add_parser("param", help="参数读写")
    param_sub = param_parser.add_subparsers(dest="param_op", required=True)
    get_parser = param_sub.add_parser("get")
    get_parser.add_argument("key", help="参数名或 all")
    set_parser = param_sub.add_parser("set")
    set_parser.add_argument("key")
    set_parser.add_argument("value", type=float)
    set_parser.add_argument("--apply", action="store_true", help="写入后立即应用")
    param_sub.add_parser("apply")
    param_sub.add_parser("save")
    param_sub.add_parser("reload")

    ask_parser = sub.add_parser("ask", help="单次观测数据查询")
    ask_parser.add_argument("key")

    stream_parser = sub.add_parser("stream", help="订阅示波并采集一段时间")
    stream_parser.add_argument("channels", nargs="+")
    stream_parser.add_argument("--seconds", type=float, default=1.0)
    stream_parser.add_argument("--csv", help="完整数据写入 CSV")

    sub.add_parser("stream-stop", help="退订示波")
    tail_parser = sub.add_parser("tail", help="查看最近示波帧（需已订阅）")
    tail_parser.add_argument("-n", type=int, default=10)

    calib_parser = sub.add_parser("calib", help="校准命令（会驱动电机）")
    calib_parser.add_argument("cmd")
    calib_parser.add_argument("--current", type=float, help="tune_current / A")
    calib_parser.add_argument("--vel", type=float, help="tune_vel / rad/s")
    calib_parser.add_argument("--timeout", type=float, default=60.0)

    ctrl_parser = sub.add_parser("ctrl", help="配置控制模式（会使能电机）")
    ctrl_parser.add_argument("mode", help="MOTOR_* 名称或数值")
    ctrl_parser.add_argument("--control", type=int, default=0)
    ctrl_parser.add_argument("--kp", type=float)
    ctrl_parser.add_argument("--kd", type=float)

    target_parser = sub.add_parser("target", help="发送控制目标（会驱动电机）")
    target_parser.add_argument("channel",
                               help="position|velocity|current|torque|openloop|mit")
    target_parser.add_argument("value", type=float)
    target_parser.add_argument("--duty", type=float, help="开环占空比 0~1")

    sub.add_parser("disable", help="释放电机")
    sub.add_parser("zero", help="设置零点")
    reset_parser = sub.add_parser("reset", help="复位")
    reset_parser.add_argument("kind", choices=["core", "system"])
    log_parser = sub.add_parser("log", help="最近非示波回包")
    log_parser.add_argument("-n", type=int, default=30)
    call_parser = sub.add_parser("call", help="直接调用守护进程操作")
    call_parser.add_argument("op")
    call_parser.add_argument("args_json", nargs="?", default="{}")

    args = parser.parse_args()
    sock = args.sock

    if args.command == "scan":
        entries = scan_usb_devices()
        emit({"ok": True, "devices": entries}, args.json)
        return
    if args.command == "daemon":
        entry = None
        if args.device:
            for item in scan_usb_devices():
                if item["device"] == args.device:
                    entry = item
                    break
            if entry is None:
                raise SystemExit(f"设备不存在：{args.device}")
        Session(sock_path=sock, entry=entry).serve()
        return
    if args.command == "stop":
        try:
            emit(rpc(sock, "stop"), args.json)
        except (OSError, ConnectionError):
            emit({"ok": True, "note": "守护进程未在运行"}, args.json)
        return

    ensure_daemon(sock)
    if args.command == "status":
        emit(rpc(sock, "status"), args.json)
    elif args.command == "send":
        emit(rpc(sock, "send", {"cmd": args.cmd, "payload_hex": args.hex,
                                "timeout": args.timeout, "wait": not args.no_wait}),
             args.json)
    elif args.command == "param":
        if args.param_op == "get":
            op = "param_get_all" if args.key == "all" else "param_get"
            emit(rpc(sock, op, {"key": args.key}), args.json)
        elif args.param_op == "set":
            emit(rpc(sock, "param_set",
                     {"key": args.key, "value": args.value, "apply": args.apply}), args.json)
        else:
            emit(rpc(sock, f"param_{args.param_op}"), args.json)
    elif args.command == "ask":
        emit(rpc(sock, "ask", {"key": args.key}), args.json)
    elif args.command == "stream":
        emit(rpc(sock, "stream", {"channels": args.channels, "seconds": args.seconds,
                                  "csv": args.csv}, timeout=args.seconds + 30), args.json)
    elif args.command == "stream-stop":
        emit(rpc(sock, "stream_stop"), args.json)
    elif args.command == "tail":
        emit(rpc(sock, "stream_tail", {"n": args.n}), args.json)
    elif args.command == "calib":
        values = {}
        if args.current is not None:
            values["tune_current"] = args.current
        if args.vel is not None:
            values["tune_vel"] = args.vel
        emit(rpc(sock, "calib", {"cmd": args.cmd, "values": values,
                                 "timeout": args.timeout}, timeout=args.timeout + 30),
             args.json)
    elif args.command == "ctrl":
        mode = args.mode
        if mode.isdigit():
            mode = int(mode)
        emit(rpc(sock, "ctrl", {"mode": mode, "control": args.control,
                                "kp": args.kp, "kd": args.kd}), args.json)
    elif args.command == "target":
        emit(rpc(sock, "target", {"channel": args.channel, "value": args.value,
                                  "duty": args.duty}), args.json)
    elif args.command == "disable":
        emit(rpc(sock, "disable"), args.json)
    elif args.command == "zero":
        emit(rpc(sock, "set_zero"), args.json)
    elif args.command == "reset":
        emit(rpc(sock, "reset", {"kind": args.kind}), args.json)
    elif args.command == "log":
        emit(rpc(sock, "log", {"n": args.n}), args.json)
    elif args.command == "call":
        emit(rpc(sock, args.op, json.loads(args.args_json)), args.json)


if __name__ == "__main__":
    main()
