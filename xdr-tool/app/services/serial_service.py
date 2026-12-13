"""USB/串口/蓝牙传输层，共用命令发送队列与 frame_received 信号。

串口：[head][id][len:u8][payload][crc8(id,len,payload)][tail]
USB：A5 5A | id:u8 | len:u16 LE | payload | CRC16/CCITT-FALSE LE
业务 payload 编解码仍由 DeviceService 负责。
"""

from collections import deque
import threading
import time
from queue import Full, Queue

from PyQt5.QtCore import QObject, QTimer, pyqtSignal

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
MAX_BUFFERED_STREAM_FRAMES = 256
AUTO_CONNECT = False  # 需要自动连接时改为 True
HEARTBEAT_INTERVAL_MS = 200
HEARTBEAT_TIMEOUT_S = 2.0


class SerialService(QObject):
    ports_changed = pyqtSignal(list)
    connected = pyqtSignal(object)
    disconnected = pyqtSignal(str)
    frame_received = pyqtSignal(int, bytes)
    log = pyqtSignal(str)
    error = pyqtSignal(str)
    _transport_failed = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.serial_port = None
        self._usb = None
        self._usb_parser = UsbFrameParser()
        self.is_connected = False
        self.port_entries = []
        self._attempted = set()
        self._auto_connect = AUTO_CONNECT
        self._send_queue = Queue(maxsize=100)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._stream_lock = threading.Lock()
        self._stream_frames = deque(maxlen=MAX_BUFFERED_STREAM_FRAMES)
        self._stream_dropped = 0
        self._reader_thread = None
        self._writer_thread = None
        self._buffer = bytearray()
        self._last_rx = time.monotonic()
        self.head = UartFrame.UART_PACKET_HEAD
        self.tail = UartFrame.UART_PACKET_TAIL

        self._transport_failed.connect(self._lost)
        self.scan_timer = QTimer(self)
        self.scan_timer.timeout.connect(self.scan_ports)
        self.scan_timer.start(2500)
        self.heartbeat_timer = QTimer(self)
        self.heartbeat_timer.timeout.connect(self._on_heartbeat_timer)
        self.heartbeat_timer.setInterval(HEARTBEAT_INTERVAL_MS)
        self.monitor_timer = QTimer(self)
        self.monitor_timer.timeout.connect(self._check_timeout)
        self.monitor_timer.start(500)

        if serial is None:
            self.error.emit("未安装 pyserial，串口功能不可用")
        QTimer.singleShot(0, self.scan_ports)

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
            self._send_queue = Queue(maxsize=100)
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
            self.heartbeat_timer.start()
            kind = "USB" if self._usb is not None else "串口"
            self.log.emit(f"{kind}已打开：{entry['display']}")
            self.send(CmdId.CMD_CONNECT, b"\x01")
            self.connected.emit(entry)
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
        self._stop.set()
        if self.is_connected:
            self._write_packet(CmdId.CMD_CONNECT, b"\x00")
        self._close_transport()
        self.disconnected.emit(reason)

    def _close_transport(self):
        self.is_connected = False
        self.heartbeat_timer.stop()
        self._stop.set()
        # USB 读超时 100ms、写超时 500ms；线程退出后再释放接口，避免并发 dispose。
        current = threading.current_thread()
        for thread in (self._reader_thread, self._writer_thread):
            if thread and thread is not current and thread.is_alive():
                thread.join()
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
        self._usb_parser = UsbFrameParser()
        self._send_queue = Queue(maxsize=100)

    # ---------- 发送 ----------
    @property
    def is_usb(self):
        return self._usb is not None

    def send(self, cmd_id, payload=b""):
        if not self.is_connected:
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
            self._send_queue.put_nowait((int(cmd_id), payload))
            return True
        except Full:
            self.error.emit("发送队列已满，数据包被丢弃")
            return False

    def _write_packet(self, cmd_id, payload):
        with self._lock:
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
        while not self._stop.is_set():
            try:
                cmd_id, payload = self._send_queue.get(timeout=0.1)
            except Exception:
                continue
            if self._stop.is_set():
                break
            if not self._write_packet(cmd_id, payload):
                self._transport_failed.emit("发送失败")
                break

    def _send_heartbeat(self):
        if self.is_connected:
            self.send(CmdId.CMD_HEARTBEAT, b"\x01")

    def _on_heartbeat_timer(self):
        self._send_heartbeat()

    def _check_timeout(self):
        if not self.is_connected:
            return
        if time.monotonic() - self._last_rx > HEARTBEAT_TIMEOUT_S:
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
                self._transport_failed.emit(f"接收失败：{error}")
                break

    def take_stream_frames(self):
        with self._stream_lock:
            frames = list(self._stream_frames)
            self._stream_frames.clear()
            dropped = self._stream_dropped
            self._stream_dropped = 0
        return frames, dropped

    def _dispatch_frame(self, cmd_id, payload):
        self._last_rx = time.monotonic()
        if cmd_id == CmdId.CMD_DATA_STREAM:
            with self._stream_lock:
                if len(self._stream_frames) == self._stream_frames.maxlen:
                    self._stream_dropped += 1
                self._stream_frames.append(payload)
            return
        if cmd_id == CmdId.CMD_DATA_STREAM_SET:
            # Frames on the wire before the subscription ACK use the old layout.
            self.take_stream_frames()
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

    def _lost(self, reason):
        if not self.is_connected:
            return
        self._close_transport()
        self._auto_connect = AUTO_CONNECT
        self._attempted.clear()
        self.disconnected.emit(reason)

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
            crc ^= byte
            for _ in range(8):
                crc = ((crc << 1) ^ 0x07) if (crc & 0x80) else (crc << 1)
            crc &= 0xFF
        return crc

    def reset_auto_connect(self):
        self._auto_connect = AUTO_CONNECT
        self._attempted.clear()
