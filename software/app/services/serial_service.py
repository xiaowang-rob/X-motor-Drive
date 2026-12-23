"""USB/串口/蓝牙传输层，共用命令发送队列与 frame_received 信号。

串口：[head][id][len:u8][payload][crc8(id,len,payload)][tail]
USB：A5 5A | id:u8 | len:u16 LE | payload | CRC16/CCITT-FALSE LE
业务 payload 编解码仍由 DeviceService 负责。
"""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import struct
import threading
import time
from queue import Empty, Full, Queue
from app.services import payload_codec as codec
from protocol import FbId

from PyQt5.QtCore import QCoreApplication, QObject, QTimer, pyqtSignal

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover - 运行环境缺少 pyserial
    serial = None

from protocol import CmdId, UartFrame


from app.services.usb_discovery import USB_DEVICES, scan_usb_devices
from app.services.usb_transport import (
    UsbTransport,
    UsbFrameParser,
    USB_MAX_PAYLOAD,
    build_usb_packet,
)

KNOWN_DEVICE_NAMES = set(USB_DEVICES.values())
MAX_PAYLOAD = 128
MAX_BUFFERED_STREAM_FRAMES = 512  # 256 ms at 2 kHz
AUTO_CONNECT = False  # 需要自动连接时改为 True
HEARTBEAT_INTERVAL_MS = 200
HEARTBEAT_TIMEOUT_S = 0.8


def _crc_entry(value):
    for _ in range(8):
        value = ((value << 1) ^ (7 if value & 128 else 0)) & 255
    return value


_CRC_TABLE = bytes(map(_crc_entry, range(256)))


class CommandQueue(Queue):
    """Disable cancels outstanding work. Never replay older targets after it."""

    def put_nowait(self, item):
        if item[0] != CmdId.CMD_DISABLE:
            return super().put_nowait(item)
        with self.not_full:
            keep = [packet for packet in self.queue if packet[0] == CmdId.CMD_DATA_STREAM_SET]
            cancelled = self._qsize() - len(keep)
            self.queue.clear()
            self.unfinished_tasks -= cancelled
            self._put(item)
            self.queue.extend(keep)
            self.unfinished_tasks += 1
            self.not_empty.notify()
            return cancelled


class SerialService(QObject):
    ports_changed = pyqtSignal(list)
    connected = pyqtSignal(object)
    disconnected = pyqtSignal(str)
    frame_received = pyqtSignal(int, bytes)
    log = pyqtSignal(str)
    error = pyqtSignal(str)
    _transport_failed = pyqtSignal(str, int)
    _incoming = pyqtSignal(int, bytes, int)
    _transition_finished = pyqtSignal()
    busy_changed = pyqtSignal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.serial_port = None
        self._usb = None
        self._calibration_link = None
        self._usb_parser = UsbFrameParser()
        self.is_connected = False
        self.port_entries = []
        self._attempted = set()
        self._auto_connect = AUTO_CONNECT
        self._send_queue = CommandQueue(maxsize=100)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._stream_lock = threading.Lock()
        self._stream_frames = deque(maxlen=MAX_BUFFERED_STREAM_FRAMES)
        self._stream_dropped = 0
        self._stream_gaps = self._stream_errors = self._stream_overruns = self._stream_received = 0
        self._reader_thread = None
        self._writer_thread = None
        self._buffer = bytearray()
        self._last_rx = time.monotonic()
        self.head = UartFrame.UART_PACKET_HEAD
        self.tail = UartFrame.UART_PACKET_TAIL

        self._io = ThreadPoolExecutor(max_workers=1, thread_name_prefix="DeviceLifecycle")
        self._scan = None
        self._busy = self._closing = False
        self._transition_finished.connect(self._finish_transition)
        self.release_on_close = False
        QCoreApplication.instance().aboutToQuit.connect(self.shutdown)
        self._session = 0
        self._decoder = self._pending_decoder = None
        self._incoming.connect(self._deliver)
        self._transport_failed.connect(self._lost)
        self.scan_timer = QTimer(self)
        self.scan_timer.timeout.connect(self.request_scan)
        self.scan_timer.start(2500)
        self.monitor_timer = QTimer(self)
        self.monitor_timer.timeout.connect(self._check_timeout)
        self.monitor_timer.start(100)

        if serial is None:
            self.error.emit("未安装 pyserial，串口功能不可用")
        QTimer.singleShot(0, self.request_scan)

    def request_scan(self):
        if not self.is_connected and not self._busy and (self._scan is None or self._scan.done()):
            self._scan = self._io.submit(self.scan_ports)

    def _finish_transition(self):
        self._busy = self._closing = False
        self.busy_changed.emit(False)

    def _transition(self, action, *args):
        if self._busy:
            return
        self._busy = True
        self.busy_changed.emit(True)

        def run():
            try:
                action(*args)
            finally:
                self._transition_finished.emit()
        self._io.submit(run)

    def request_open(self, entry):
        self._transition(self.connect_to, entry)

    def request_close(self, reason):
        if self._busy and not self._closing:
            QTimer.singleShot(20, lambda session=self._session: self._lost(reason, session))
            return
        if self._closing or not self.is_connected:
            return
        self._closing = True
        self._ready = False
        self._stop.set()
        self._transition(self.disconnect, reason)

    def shutdown(self):
        self.scan_timer.stop()
        self.monitor_timer.stop()
        self._io.shutdown(wait=True, cancel_futures=True)
        self.disconnect("程序退出")

    # ---------- 端口扫描 ----------
    def scan_ports(self):
        if self.is_connected:
            return
        entries = []
        try:
            entries.extend(scan_usb_devices())
            self._usb_scan_error = None
        except Exception as error:
            message = f"扫描 USB 失败：{error}"
            if message != getattr(self, "_usb_scan_error", None):
                self.error.emit(message)
                self._usb_scan_error = message
        try:
            ports = (
                list(serial.tools.list_ports.comports()) if serial is not None else []
            )
        except Exception as error:
            self.error.emit(f"扫描串口失败：{error}")
            ports = []
        for port in ports:
            kind = self._identify_device(port)
            if kind == "unknown":
                continue
            entries.append(
                {
                    "device": port.device,
                    "type": kind,
                    "display": f"{port.device} ({kind})",
                }
            )
        self.port_entries = entries
        self.ports_changed.emit(entries)

        if self._auto_connect and not self.is_connected:
            for entry in entries:
                if entry["type"] not in KNOWN_DEVICE_NAMES:
                    continue
                if entry["device"] in self._attempted:
                    continue
                self._attempted.add(entry["device"])
                if self.connect_to(entry):
                    break

    @staticmethod
    def _identify_device(port):
        hwid = (port.hwid or "").upper()
        desc = (port.description or "").upper()
        for (vendor_id, product_id), name in USB_DEVICES.items():
            vid, pid = f"{vendor_id:04X}", f"{product_id:04X}"
            patterns = (
                f"={vid}:{pid}",
                f"VID:{vid}:PID:{pid}",
                f"VID_{vid}&PID_{pid}",
                f"{vid}:{pid}",
            )
            if any(pattern in hwid for pattern in patterns):
                return name
        if any(
            key in hwid or key in desc for key in ("BTH", "BLUETOOTH", "蓝牙", "RFCOMM")
        ):
            return "bluetooth"
        return "unknown"

    # ---------- 连接 / 断开 ----------
    def connect_to(self, entry):
        if not entry or self.is_connected:
            return False
        if entry.get("transport") != "usb" and serial is None:
            self.error.emit("未安装 pyserial，串口功能不可用")
            return False
        try:
            if entry.get("transport") == "usb":
                self._usb = UsbTransport()
                self._usb.open(entry)
                self._usb_parser = UsbFrameParser()
            else:
                self.serial_port = serial.Serial(
                    port=entry["device"],
                    baudrate=115200,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=0.1,
                    write_timeout=0.5,
                    xonxoff=False,
                    rtscts=False,
                    dsrdtr=False,
                )
            self._send_queue = CommandQueue(maxsize=100)
            self._session += 1
            self._stream_gaps = self._stream_errors = self._stream_overruns = self._stream_received = 0
            self._heartbeat_format = b"\x01"
            self._last_heartbeat = time.monotonic()
            self._ready = False
            self.is_connected = True
            self._stop.clear()
            self._buffer.clear()
            self._reader_thread = threading.Thread(
                target=self._reader_loop, daemon=True, name="SerialReader"
            )
            self._writer_thread = threading.Thread(
                target=self._writer_loop, daemon=True, name="SerialWriter"
            )
            self._last_rx = time.monotonic()
            self._reader_thread.start()
            self._writer_thread.start()
            self._auto_connect = False
            kind = "USB" if self._usb is not None else "串口"
            self.log.emit(f"{kind}已打开：{entry['display']}")
            self.connected.emit(entry)
            self.send(CmdId.CMD_CONNECT, b"\x01")
            return True
        except Exception as error:
            self._close_transport()
            self.error.emit(
                f"连接失败：{error}；USB 请检查 libusb、设备权限或 WinUSB 驱动"
            )
            return False

    def disconnect(self, reason="手动断开"):
        if not self.is_connected and self.serial_port is None and self._usb is None:
            return
        if self._calibration_link is not None:
            self._calibration_link.cancel()
        self._stop.set()
        if self.is_connected:
            if self.release_on_close:
                self._write_packet(CmdId.CMD_DISABLE, b"")
                self.release_on_close = False
            self._write_packet(CmdId.CMD_CONNECT, b"\x00")
        self._close_transport()
        self.disconnected.emit(reason)

    def _close_transport(self):
        self.is_connected = False
        self._ready = False
        self._stop.set()
        # USB 读超时 100ms、写超时 500ms；线程退出后再释放接口，避免并发 dispose。
        current = threading.current_thread()
        for thread in (self._reader_thread, self._writer_thread):
            if thread and thread is not current and thread.is_alive():
                thread.join()
        self._session += 1  # invalidate events queued while joining
        port, self.serial_port = self.serial_port, None
        usb, self._usb = self._usb, None
        for transport in (port, usb):
            if transport is not None:
                try:
                    transport.close()
                except Exception as error:
                    self.error.emit(f"关闭设备失败：{error}")
        self._reader_thread = self._writer_thread = None
        self._buffer.clear()
        self.take_stream_frames()
        self._decoder = self._pending_decoder = None
        self._usb_parser = UsbFrameParser()
        self._send_queue = CommandQueue(maxsize=100)

    # ---------- 发送 ----------
    @property
    def is_usb(self):
        return self._usb is not None

    def begin_calibration(self, link):
        if (not self.is_usb or not self._ready or self._closing or self._busy or
                self._calibration_link or self._pending_decoder or not self._send_queue.empty()):
            raise RuntimeError("请等待 USB 连接和其他操作完成")
        self._calibration_link = link

    def end_calibration(self, link):
        if self._calibration_link is link:
            self._calibration_link = None

    def send(self, cmd_id, payload=b"", *, owner=None):
        if owner is not self._calibration_link:
            if owner is not None or cmd_id != CmdId.CMD_DISABLE:
                return False
            self._calibration_link.cancel()
        if not self.is_connected or self._stop.is_set():
            self.error.emit("尚未连接设备")
            return False
        payload = bytes(payload or b"")
        limit = USB_MAX_PAYLOAD if self._usb is not None else MAX_PAYLOAD
        if not 0 <= int(cmd_id) <= 255:
            self.error.emit("命令 ID 必须为 0..255")
            return False
        if len(payload) > limit:
            self.error.emit(f"发送载荷超过 {limit} 字节")
            return False
        try:
            if not self._ready and cmd_id not in (CmdId.CMD_CONNECT, CmdId.CMD_DISABLE):
                self.error.emit("握手尚未完成")
                return False
            if owner is None and cmd_id == CmdId.CMD_DATA_STREAM_SET:
                if not payload or self._pending_decoder is not None:
                    self.error.emit("示波订阅为空或仍在等待确认")
                    return False
                count = payload[0]
                suffix = payload[1 + count:]
                paired = suffix == codec.STREAM_PAIR and self.is_usb and count > 0
                if len(payload) < count + 1 or (suffix not in (b"", codec.STREAM_TIMED) and not paired):
                    self.error.emit("示波订阅格式错误")
                    return False
                try:
                    self._pending_decoder = codec.StreamDecoder(
                        payload[1:1 + count], timed=bool(suffix), paired=paired)
                except ValueError as error:
                    self.error.emit(str(error))
                    return False
            cancelled = self._send_queue.put_nowait((int(cmd_id), payload))
            if cancelled:
                self.log.emit(f"释放优先，取消 {cancelled} 条排队命令")
            return True
        except Full:
            if cmd_id == CmdId.CMD_DATA_STREAM_SET:
                self._pending_decoder = None
            self.error.emit("发送队列已满，数据包被丢弃")
            return False

    def _write_packet(self, cmd_id, payload):
        with self._lock:
            if self._stop.is_set() and cmd_id != CmdId.CMD_DISABLE and (cmd_id != CmdId.CMD_CONNECT or payload != b"\x00"):
                return False
            try:
                if self._usb is not None:
                    self._usb.write(build_usb_packet(cmd_id, payload))
                elif self.serial_port and self.serial_port.is_open:
                    self.serial_port.write(self._build_packet(cmd_id, payload))
                    self.serial_port.flush()
                else:
                    return False
                return True
            except Exception as error:
                self.error.emit(f"发送失败：{error}")
                return False

    def _writer_loop(self):
        period = HEARTBEAT_INTERVAL_MS / 1000
        deadline = time.monotonic() + period
        while not self._stop.is_set():
            now = time.monotonic()
            if now - self._last_heartbeat > HEARTBEAT_TIMEOUT_S:
                self._transport_failed.emit("心跳超时", self._session)
                break
            if now >= deadline:
                cmd_id, payload = CmdId.CMD_HEARTBEAT, self._heartbeat_format
                deadline = now + period
            else:
                try:
                    cmd_id, payload = self._send_queue.get(timeout=min(deadline - now, 0.1))
                except Empty:
                    continue
                self._send_queue.task_done()
            if self._stop.is_set():
                break
            if not self._write_packet(cmd_id, payload):
                self._transport_failed.emit("发送失败", self._session)
                break

    def _check_timeout(self):
        if self.is_connected and time.monotonic() - self._last_heartbeat > HEARTBEAT_TIMEOUT_S:
            self._lost("心跳超时")

    # ---------- 接收 / 拆帧 ----------
    def _reader_loop(self):
        while not self._stop.is_set() and self.is_connected:
            try:
                if self._usb is not None:
                    data = self._usb.read()
                    for cmd_id, payload in self._usb_parser.feed(data):
                        self._dispatch_frame(cmd_id, payload)
                else:
                    data = self.serial_port.read(min(self.serial_port.in_waiting or 1, 4096))
                    if not data:
                        continue
                    self._buffer.extend(data)
                    self._parse_buffer()
            except Exception as error:
                self._transport_failed.emit(f"接收失败：{error}", self._session)
                break

    def take_stream_frames(self):
        with self._stream_lock:
            frames = list(self._stream_frames)
            self._stream_frames.clear()
            dropped = self._stream_dropped
            self._stream_dropped = 0
        return frames, dropped

    def stream_stats(self):
        with self._stream_lock:
            decoder = self._decoder
            return (self._stream_received, self._stream_overruns, self._stream_errors,
                    decoder.sequence if decoder else None, decoder.tick_ms if decoder else None,
                    self._stream_gaps)

    def _dispatch_frame(self, cmd_id, payload):
        self._last_rx = time.monotonic()
        if cmd_id == CmdId.CMD_HEARTBEAT:
            try:
                codec.unpack_heartbeat(payload)
            except (ValueError, struct.error):
                return
            self._last_heartbeat = self._last_rx
        link = self._calibration_link
        if link is not None and link.session == self._session and link.receive(cmd_id, payload):
            return
        if cmd_id == CmdId.CMD_DATA_STREAM:
            decoder = self._decoder
            if decoder is None:
                return
            previous = decoder.missing
            try:
                samples = decoder.decode_packet(payload)
            except (ValueError, struct.error):
                with self._stream_lock:
                    self._stream_errors += 1
                    # In timed mode the next sequence gap already counts a bad frame.
                    if not decoder.timed:
                        self._stream_dropped += 1
                return
            with self._stream_lock:
                self._stream_received += len(samples)
                gap = decoder.missing - previous
                self._stream_gaps += gap
                self._stream_dropped += gap
                for sample in samples:
                    if len(self._stream_frames) == self._stream_frames.maxlen:
                        self._stream_dropped += 1
                        self._stream_overruns += 1
                    self._stream_frames.append(sample)
            return
        if cmd_id == CmdId.CMD_DATA_STREAM_SET and self._pending_decoder is not None:
            # Frames on the wire before the subscription ACK use the old layout.
            self.take_stream_frames()
            self._decoder = self._pending_decoder if payload == bytes([FbId.FB_EXECUTE]) else None
            self._pending_decoder = None
        self._incoming.emit(cmd_id, payload, self._session)

    def confirm_handshake(self, limit_flags=False):
        self._heartbeat_format = b"\x02" if limit_flags else b"\x01"
        self._ready = self.is_connected and not self._closing
        return self._ready

    def _deliver(self, cmd_id, payload, session):
        if session == self._session and not self._closing:
            self.frame_received.emit(cmd_id, payload)

    def _parse_buffer(self):
        while len(self._buffer) >= 5:
            index = self._buffer.find(self.head)
            if index < 0:
                self._buffer.clear()
                return
            if index:
                del self._buffer[:index]
            if len(self._buffer) < 3:
                return
            length = self._buffer[2]
            if length > MAX_PAYLOAD:
                del self._buffer[0]
                continue
            total = 5 + length
            if len(self._buffer) < total:
                return
            if self._buffer[total - 1] != self.tail:
                del self._buffer[0]
                continue
            payload = bytes(self._buffer[3 : 3 + length])
            check = self._buffer[3 + length]
            if check == self._crc8(bytes([self._buffer[1], length]) + payload):
                self._dispatch_frame(self._buffer[1], payload)
            del self._buffer[:total]

    def _lost(self, reason, session=None):
        if not self.is_connected or (session is not None and session != self._session):
            return
        self._auto_connect = AUTO_CONNECT
        self._attempted.clear()
        self.request_close(reason)

    # ---------- 组帧 / CRC ----------
    def _build_packet(self, cmd_id, payload):
        payload = bytes(payload or b"")
        length = len(payload)
        packet = bytearray([self.head, int(cmd_id), length])
        packet.extend(payload)
        packet.append(self._crc8(bytes([int(cmd_id), length]) + payload))
        packet.append(self.tail)
        return bytes(packet)

    @staticmethod
    def _crc8(data):
        crc = 0
        for byte in data:
            crc = _CRC_TABLE[crc ^ byte]
        return crc

    def reset_auto_connect(self):
        self._auto_connect = AUTO_CONNECT
        self._attempted.clear()
