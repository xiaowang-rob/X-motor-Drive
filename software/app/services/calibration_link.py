"""Exclusive adapter for anti-cogging on the GUI's existing USB session."""
from collections import deque
from threading import Condition, Event
from time import monotonic

from app.services import payload_codec as codec
from protocol import CmdId


class CalibrationLink:
    def __init__(self, service, progress):
        self.service = service
        self.session = service._session
        self.progress = progress
        self.cancelled = Event()
        self.condition = Condition()
        self.last_heartbeat = None
        self.frame_log = deque(maxlen=64)
        self.stream_buf = deque(maxlen=8192)
        self.overflow = False

    @property
    def failed(self):
        s = self.service
        return (self.cancelled.is_set() or self.overflow or self.session != s._session
                or not s.is_connected or s._stop.is_set() or s._closing)

    def receive(self, cmd, data):
        now = monotonic()
        if cmd == CmdId.CMD_DATA_STREAM:
            if len(self.stream_buf) == self.stream_buf.maxlen:
                self.overflow = True
            self.stream_buf.append((now, data))
            return True
        with self.condition:
            if cmd == CmdId.CMD_HEARTBEAT:
                self.last_heartbeat = now, codec.unpack_heartbeat(data)
            elif cmd in (CmdId.CMD_PARAM_READ, CmdId.CMD_SPEED_RIPPLE,
                         CmdId.CMD_DATA_STREAM_SET, CmdId.CMD_DISABLE, CmdId.CMD_MECH_TUNNING):
                self.frame_log.append((now, cmd, data))
            else:
                return False
            self.condition.notify_all()
        return cmd != CmdId.CMD_HEARTBEAT

    def heartbeat_dict(self):
        _, h = self.last_heartbeat
        return dict(fault=h[1] or "NONE", duty=h[6], vbus_V=h[2], state=h[0])

    def idle(self):
        with self.condition:
            self.condition.wait_for(lambda: self.last_heartbeat or self.failed, timeout=1)
        if self.failed or not self.last_heartbeat:
            raise RuntimeError("未收到设备心跳")
        ts, h = self.last_heartbeat
        if len(h)<8 or monotonic()-ts>.4 or h[0] or h[1] or h[6]:
            raise RuntimeError("请确认电机已释放、无故障并使用新版 USB 固件")

    def cancel(self):
        with self.condition:
            self.cancelled.set()
            self.condition.notify_all()

    def send_nowait(self, cmd, payload):
        with self.condition:
            cleanup = (cmd == CmdId.CMD_DISABLE or
                       (cmd == CmdId.CMD_DATA_STREAM_SET and payload == b'\0') or
                       (cmd == CmdId.CMD_SPEED_RIPPLE and payload in (b'\x09', b'\x0a')))
            if (self.failed and not cleanup) or self.service._session != self.session:
                raise RuntimeError("校准已取消或连接中断")
            if not self.service.send(cmd, payload, owner=self):
                raise RuntimeError("校准命令发送失败")

    def request(self, cmd, payload=b'', timeout=2., match=None):
        with self.condition:
            # Adjacent E8 replies can share one Windows clock tick.
            # Only one request is outstanding on this exclusive session.
            self.frame_log.clear()
            start = monotonic()
            self.send_nowait(cmd, payload)
            while True:
                for ts, key, data in self.frame_log:
                    if ts >= start and key == cmd and (match is None or match(data)):
                        return data
                left = start + timeout - monotonic()
                if left <= 0 or self.session != self.service._session:
                    raise RuntimeError(f"命令 0x{cmd:02X} 未确认，请核对设备状态")
                if self.cancelled.is_set() and cmd not in (CmdId.CMD_DISABLE, CmdId.CMD_DATA_STREAM_SET, CmdId.CMD_SPEED_RIPPLE):
                    raise RuntimeError("校准已取消")
                self.condition.wait(min(left, .1))
