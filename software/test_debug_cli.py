"""debug_cli 无头调试闭环回归：仿真固件应答，无需 Qt 或实际 USB 设备。

运行：PYTHONPATH=software python3 -B -m unittest discover -s software -p test_debug_cli.py
"""
import csv
import json
import os
import struct
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import debug_cli
from debug_cli import Session, rpc
from protocol import CmdId, FbId, PARAMETERS, OBSDATA, Didx
from app.services import payload_codec as codec
from app.services.usb_transport import UsbFrameParser, build_usb_packet


class FakeFirmware:
    """最小固件仿真：CONNECT/心跳/参数/观测/示波/校准应答，控制类成功静默。"""

    def __init__(self):
        self.parser = UsbFrameParser()
        self.out = bytearray()
        self.lock = threading.Lock()
        self.params = {m.id: codec.pack_value(m, m.default) for m in PARAMETERS.values()}
        self.stream_ids = ()
        self.last_stream = 0.0
        self.stream_value = 0.0
        self.broken = False

    def write(self, data):
        if self.broken:
            raise IOError("仿真设备掉线")
        with self.lock:
            for cmd, payload in self.parser.feed(data):
                self._handle(cmd, payload)

    def read(self, size):
        if self.broken:
            raise IOError("仿真设备掉线")
        with self.lock:
            now = time.monotonic()
            # Simulated 1 kHz device clock is independent of Windows sleep granularity.
            while self.stream_ids and now - self.last_stream >= 0.001:
                self.last_stream += 0.001
                self.stream_value += 0.01
                values = [self.stream_value + i for i in range(len(self.stream_ids))]
                self._send(CmdId.CMD_DATA_STREAM,
                           codec.pack_data_stream(self.stream_ids, values))
            chunk = bytes(self.out[:size])
            del self.out[:size]
        return chunk

    def _send(self, cmd, payload):
        self.out.extend(build_usb_packet(cmd, payload))

    def _handle(self, cmd, payload):
        if cmd == CmdId.CMD_CONNECT:
            if payload == b"\x00":
                self.stream_ids = ()
            self._send(cmd, struct.pack("<III", 0x00010203, 0x00010000, 0x00020000))
        elif cmd == CmdId.CMD_HEARTBEAT:
            base = codec.pack_heartbeat([0, 0, 24.0, 35, 30])
            self._send(cmd, base + struct.pack("<fff", 0.5, 0.1, 3.0))
        elif cmd == CmdId.CMD_PARAM_READ:
            pid = payload[0]
            self._send(cmd, bytes([pid]) + self.params.get(pid, b""))
        elif cmd == CmdId.CMD_PARAM_WRITE:
            if len(payload) >= 2:
                self.params[payload[0]] = payload[1:]
            self._send(cmd, bytes([FbId.FB_EXECUTE]))
        elif cmd in (CmdId.CMD_PARAM_SAVE, CmdId.CMD_PARAM_RELOAD):
            self._send(cmd, bytes([FbId.FB_EXECUTE]))
        elif cmd == CmdId.CMD_DATA_ASK:
            meta = OBSDATA[payload[0]]
            self._send(cmd, codec.pack_value(meta, 0 if meta.id == Didx.DATA_MOTOR_STATE else meta.id * 0.25))
        elif cmd == CmdId.CMD_DATA_STREAM_SET:
            count = payload[0]
            if len(payload) != count + 1:
                self._send(cmd, bytes([FbId.FB_FAILURE]))
                return
            self.last_stream = time.monotonic()
            self.stream_ids = tuple(payload[1:1 + count])
            self._send(cmd, bytes([FbId.FB_EXECUTE]))
        elif cmd == CmdId.CMD_DISABLE:
            self._send(cmd, bytes([FbId.FB_EXECUTE]))
        elif cmd in codec.CALIBRATION_FIELDS:
            self._send(cmd, bytes([FbId.FB_EXECUTE, 0]))
        # 控制/目标类命令成功时静默，与真实固件一致。


class FakeTransport:
    def __init__(self, firmware):
        self.firmware = firmware
        self.opened = False

    def open(self, entry):
        self.opened = True

    def read(self):
        data = self.firmware.read(64)
        if not data:
            time.sleep(0.002)
        return data

    def write(self, packet):
        self.firmware.write(packet)

    def close(self):
        self.opened = False


class DebugCliTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.sock = os.path.join(self.tmp.name, "debug.sock")
        self.firmwares = []

        def factory():
            firmware = FakeFirmware()
            self.firmwares.append(firmware)
            return FakeTransport(firmware)

        discovery = patch.object(debug_cli, "scan_usb_devices", return_value=[
            {"device": "usb:mock", "vid": 0x0483, "pid": 0x5760}])
        discovery.start()
        self.addCleanup(discovery.stop)
        self.session = Session(sock_path=self.sock, transport_factory=factory)
        self.thread = threading.Thread(target=self.session.serve, daemon=True)
        self.thread.start()
        self.addCleanup(self._shutdown)
        for _ in range(100):
            if os.path.exists(self.sock):
                break
            time.sleep(0.02)
        self._wait_connected()

    def _shutdown(self):
        self.session.shutdown = True
        self.thread.join(timeout=5)

    def _wait_connected(self, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            result = rpc(self.sock, "status", timeout=5)
            if result.get("connected"):
                return result
            time.sleep(0.05)
        self.fail("仿真设备连接超时")

    def test_status_and_heartbeat(self):
        status = self._wait_connected()
        self.assertEqual(status["fw_version"], "1.2.3")
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            heartbeat = rpc(self.sock, "status")["heartbeat"]
            if heartbeat:
                break
            time.sleep(0.05)
        self.assertIsNotNone(heartbeat)
        self.assertEqual(heartbeat["vbus_V"], 24.0)
        self.assertEqual(heartbeat["state"], "释放")
        self.assertAlmostEqual(heartbeat["current_A"], 0.5)

    def test_param_roundtrip_and_apply(self):
        result = rpc(self.sock, "param_get", {"key": "motor_rs"})
        self.assertTrue(result["ok"])
        self.assertAlmostEqual(result["value"], 0.5)
        result = rpc(self.sock, "param_set",
                     {"key": "motor_rs", "value": 0.04, "apply": True})
        self.assertTrue(result["write_ok"])
        self.assertTrue(result["apply_ok"])
        result = rpc(self.sock, "param_get", {"key": "PARAM_MOTOR_RS"})
        self.assertAlmostEqual(result["value"], 0.04, places=6)
        result = rpc(self.sock, "param_get_all")
        self.assertEqual(result["count"], len(PARAMETERS))

    def test_ask_and_raw_send(self):
        result = rpc(self.sock, "ask", {"key": "vbus"})
        self.assertTrue(result["ok"])
        self.assertAlmostEqual(result["value"], OBSDATA[19].id * 0.25)
        result = rpc(self.sock, "send",
                     {"cmd": "CMD_PARAM_READ", "payload_hex": "05"})
        self.assertEqual(result["decoded"]["param"], "PARAM_MOTOR_RS")
        result = rpc(self.sock, "send",
                     {"cmd": "CMD_CUR_TAU_CTRL", "payload_hex": "0000803f",
                      "wait": False})
        self.assertTrue(result["sent"])

    def test_stream_capture_csv_and_unsubscribe(self):
        csv_path = os.path.join(self.tmp.name, "wave.csv")
        result = rpc(self.sock, "stream",
                     {"channels": ["current_q", "duty"], "seconds": 0.4,
                      "csv": csv_path}, timeout=15)
        self.assertTrue(result["ok"], result)
        self.assertGreater(result["rows"], 20)
        self.assertGreater(result["rate_hz"], 100)
        self.assertEqual(result["decode_errors"], 0)
        self.assertFalse(result["link_lost"])
        with open(csv_path) as handle:
            rows = list(csv.reader(handle))
        self.assertEqual(rows[0], ["t_s", "current_q", "duty"])
        self.assertEqual(len(rows) - 1, result["rows"])
        self.assertEqual(self.firmwares[0].stream_ids, ())
        status = rpc(self.sock, "status")
        self.assertEqual(status["stream_layout"], [])

    def test_calibration_and_disable(self):
        result = rpc(self.sock, "calib",
                     {"cmd": "CMD_RL_TUNNING", "values": {"tune_current": 8.0}})
        self.assertTrue(result["ok"])
        self.assertIsNone(result["failure"])
        result = rpc(self.sock, "disable")
        self.assertTrue(result["disable_ok"])

    def test_reconnect_after_link_loss(self):
        self.firmwares[0].broken = True
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            status = rpc(self.sock, "status")
            if status.get("connected") and status["reconnects"] >= 1:
                break
            time.sleep(0.1)
        self.assertTrue(status["connected"])
        self.assertGreaterEqual(status["reconnects"], 1)
        self.assertEqual(status["fw_version"], "1.2.3")

    def test_stop_closes_socket(self):
        result = rpc(self.sock, "stop")
        self.assertTrue(result["stopping"])
        self.thread.join(timeout=5)
        self.assertFalse(self.thread.is_alive())
        self.assertFalse(os.path.exists(self.sock))


if __name__ == "__main__":
    unittest.main()
