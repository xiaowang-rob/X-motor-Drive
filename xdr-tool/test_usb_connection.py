"""运行真实连接/收发方法；仅替换 Qt 信号、定时器和硬件。"""
import ast
from collections import deque
from pathlib import Path
import threading
import time
from queue import Queue, Full
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from protocol import CmdId, UartFrame, FbId, Didx
from app.services import payload_codec as codec
from queue import Empty
from app.services.usb_transport import UsbFrameParser, USB_MAX_PAYLOAD, build_usb_packet


def load_service():
    path = Path(__file__).parent / 'app/services/serial_service.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "SerialService")
    helpers = [node for node in tree.body if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node is not cls]
    cls.bases = []
    cls.body = [node for node in cls.body
                if isinstance(node, ast.FunctionDef) and node.name != '__init__']
    namespace = dict(struct=codec.struct, codec=codec, FbId=FbId, Empty=Empty, HEARTBEAT_INTERVAL_MS=200, threading=threading, time=time, Queue=Queue, Full=Full,
                     CmdId=CmdId, UsbFrameParser=UsbFrameParser,
                     USB_MAX_PAYLOAD=USB_MAX_PAYLOAD, build_usb_packet=build_usb_packet,
                     UsbTransport=Mock(), serial=None, MAX_PAYLOAD=128,
                     AUTO_CONNECT=False, HEARTBEAT_TIMEOUT_S=1.0)
    exec(compile(ast.fix_missing_locations(ast.Module(body=helpers + [cls], type_ignores=[])),
                 str(path), 'exec'), namespace)
    namespace["_CRC_TABLE"] = bytes(map(namespace["_crc_entry"], range(256)))
    service = namespace['SerialService']()
    service._session = 0
    service._calibration_link = None
    service._busy = service._closing = False
    service._transition = lambda action, *args: action(*args)
    service._decoder = service._pending_decoder = None
    service._last_heartbeat = time.monotonic()
    service._ready = True
    service.release_on_close = False
    service._incoming = Mock()
    service._incoming.emit.side_effect = service._deliver
    for name in ('connected', 'disconnected', 'frame_received', 'error', 'log', '_transport_failed', 'heartbeat_timer'):
        setattr(service, name, Mock())
    service.serial_port = service._usb = None
    service._reader_thread = service._writer_thread = None
    service.is_connected = False
    service._stop = threading.Event()
    service._lock = threading.Lock()
    service._stream_lock = threading.Lock()
    from app.services.serial_service import MAX_BUFFERED_STREAM_FRAMES
    service._stream_frames = deque(maxlen=MAX_BUFFERED_STREAM_FRAMES)
    service._stream_dropped = 0
    service._stream_gaps = service._stream_errors = service._stream_overruns = service._stream_received = 0
    service._send_queue = Queue(maxsize=100)
    service._buffer = bytearray()
    service._usb_parser = UsbFrameParser()
    service._last_rx = time.monotonic()
    service.head = UartFrame.UART_PACKET_HEAD
    service.tail = UartFrame.UART_PACKET_TAIL
    service._attempted = set()
    return service, namespace


class UsbConnectionTests(unittest.TestCase):
    def setUp(self):
        self.service, self.namespace = load_service()
        self.transport = self.namespace['UsbTransport'].return_value
        self.entry = dict(transport='usb', display='(USB)XDr-S', device='usb:0483:5760:1:2')

    def connect(self):
        # 不启动后台循环，分别以确定性输入测试真实循环方法。
        with patch.object(threading, 'Thread'):
            self.assertTrue(self.service.connect_to(self.entry))

    def test_speed_test_disconnect_releases_first(self):
        self.connect()
        self.service.release_on_close = True
        self.service.disconnect()
        self.assertEqual([c.args[0] for c in self.transport.write.call_args_list], [
            build_usb_packet(CmdId.CMD_DISABLE, b""), build_usb_packet(CmdId.CMD_CONNECT, b"\x00")])
        self.assertFalse(self.service.release_on_close)

    def test_usb_connect_without_pyserial_sends_connect_and_cleans_on_disconnect(self):
        self.service._send_queue.put((99, b'old'))
        self.connect()
        self.transport.open.assert_called_once_with(self.entry)
        self.service.connected.emit.assert_called_once_with(self.entry)
        self.assertEqual(self.service._send_queue.get_nowait(), (int(CmdId.CMD_CONNECT), b'\x01'))
        self.assertTrue(self.service._send_queue.empty())
        self.service.disconnect()
        self.transport.write.assert_called_once_with(build_usb_packet(CmdId.CMD_CONNECT, b'\x00'))
        self.transport.close.assert_called_once()
        self.assertIsNone(self.service._usb)
        self.assertFalse(self.service.is_connected)
        self.assertFalse(self.service._ready)

    def test_stream_buffer_is_bounded_and_ack_separates_layouts(self):
        self.service._decoder = Mock(missing=0)
        self.service._decoder.decode_packet.side_effect = lambda data: (data,)
        self.service._pending_decoder = self.service._decoder
        for i in range(516):
            self.service._dispatch_frame(CmdId.CMD_DATA_STREAM, bytes((i % 256,)))
        self.service.frame_received.emit.assert_not_called()
        frames, dropped = self.service.take_stream_frames()
        self.assertEqual(dropped, 4)
        self.assertEqual(len(frames), 512)
        self.assertEqual(frames[0], b"\x04")

        self.service._dispatch_frame(CmdId.CMD_DATA_STREAM, b"old")
        self.service._dispatch_frame(CmdId.CMD_DATA_STREAM_SET, bytes([FbId.FB_EXECUTE]))
        self.service._dispatch_frame(CmdId.CMD_DATA_STREAM, b"new")
        self.service.frame_received.emit.assert_called_once_with(CmdId.CMD_DATA_STREAM_SET, bytes([FbId.FB_EXECUTE]))
        self.assertEqual(self.service.take_stream_frames(), ([b"new"], 0))

    def test_open_failure_cleans_up(self):
        self.transport.open.side_effect = RuntimeError('permission')
        self.assertFalse(self.service.connect_to(self.entry))
        self.transport.close.assert_called_once()
        self.assertIsNone(self.service._usb)
        self.service.connected.emit.assert_not_called()
        self.assertIn('permission', self.service.error.emit.call_args.args[0])

    def test_usb_reader_emits_frames_not_uart(self):
        self.service._usb = self.transport
        self.service.is_connected = True
        wire = build_usb_packet(12, b'data') + build_usb_packet(13)
        def read():
            self.service._stop.set()
            return wire
        self.transport.read.side_effect = read
        self.service._reader_loop()
        self.assertEqual([call.args for call in self.service.frame_received.emit.call_args_list],
                         [(12, b'data'), (13, b'')])
        self.service._transport_failed.emit.assert_not_called()

    def test_io_error_signals_main_thread_and_lost_releases(self):
        self.service._usb = self.transport
        self.service.is_connected = True
        self.transport.read.side_effect = IOError('unplugged')
        self.service._reader_loop()
        self.assertIn('unplugged', self.service._transport_failed.emit.call_args.args[0])
        self.service._lost('unplugged')
        self.transport.close.assert_called_once()
        self.service.disconnected.emit.assert_called_once_with('unplugged')

    def test_writer_builds_usb_frame_and_payload_limit_is_transport_specific(self):
        self.service._usb = self.transport
        self.service.is_connected = True
        self.assertTrue(self.service.send(3, bytes(4095)))
        self.assertFalse(self.service.send(3, bytes(4096)))
        def write(packet):
            self.assertEqual(packet, build_usb_packet(3, bytes(4095)))
            self.service._stop.set()
        self.transport.write.side_effect = write
        self.service._writer_loop()
        self.service._usb = None
        self.assertFalse(self.service.send(3, bytes(129)))

    def test_serial_connection_and_wire_format_remain_unchanged(self):
        serial = SimpleNamespace(Serial=Mock(), EIGHTBITS=8, PARITY_NONE='N', STOPBITS_ONE=1)
        self.namespace['serial'] = serial
        with patch.object(threading, 'Thread'):
            self.assertTrue(self.service.connect_to(dict(device='COM3', display='COM3 (bluetooth)')))
        self.assertIsNone(self.service._usb)
        self.assertTrue(self.service._write_packet(2, b'abc'))
        packet = serial.Serial.return_value.write.call_args.args[0]
        self.assertEqual(packet[:6], bytes([self.service.head, 2, 3]) + b'abc')
        self.assertEqual(packet[-1], self.service.tail)
        self.assertEqual(packet[-2], self.service._crc8(b'\x02\x03abc'))
        self.service._buffer.extend(packet)
        self.service._parse_buffer()
        self.service.frame_received.emit.assert_called_once_with(2, b'abc')
        self.service.disconnect()
        serial.Serial.return_value.close.assert_called_once()


    def test_handshake_session_and_heartbeat(self):
        self.connect()
        self.assertFalse(self.service.send(CmdId.CMD_CTRL_CONFIG, b"\x00\x00"))
        self.assertTrue(self.service.confirm_handshake())
        self.service._last_heartbeat = time.monotonic() - 5
        self.service._dispatch_frame(CmdId.CMD_HEARTBEAT, b"bad")
        self.service._dispatch_frame(CmdId.CMD_DATA_STREAM, b"data")
        session = self.service._session
        self.service._check_timeout()
        self.assertFalse(self.service.is_connected)
        self.service._deliver(CmdId.CMD_CONNECT, bytes(12), session)
        self.service.frame_received.emit.assert_not_called()

    def test_disable_preempts_saturated_queue(self):
        self.connect()
        self.service.confirm_handshake()
        for _ in range(99):
            self.assertTrue(self.service.send(CmdId.CMD_PID_POS_CTRL, bytes(4)))
        self.assertFalse(self.service.send(CmdId.CMD_PID_POS_CTRL, bytes(4)))
        self.assertTrue(self.service.send(CmdId.CMD_DISABLE))
        self.assertEqual(self.service._send_queue.get_nowait(), (CmdId.CMD_DISABLE, b""))
        self.assertTrue(self.service._send_queue.empty())

    def test_paired_stream_distinct_values_gaps_and_invalid_packet(self):
        self.connect()
        self.service.confirm_handshake()
        channels = (Didx.DATA_POSITION, Didx.DATA_VELOCITY, Didx.DATA_MOTOR_STATE)
        request = codec.pack_stream_set(channels) + codec.STREAM_PAIR
        self.assertTrue(self.service.send(CmdId.CMD_DATA_STREAM_SET, request))
        self.service._dispatch_frame(CmdId.CMD_DATA_STREAM_SET, bytes([FbId.FB_EXECUTE]))

        def record(seq, value):
            return codec.pack_data_stream(channels, [value, -value, 1]) + codec.struct.pack("<II", seq, 15)

        for pair in (record(0xffffffff, 1) + record(0, 2), record(1, 3) + record(1, 4),
                     record(3, 5) + record(5, 6)):
            self.service._dispatch_frame(CmdId.CMD_DATA_STREAM, pair)
        samples, dropped = self.service.take_stream_frames()
        self.assertEqual(samples, [(i, -i, 1) for i in (1, 2, 5, 6)])
        self.assertEqual(dropped, 3)
        self.assertEqual(self.service.stream_stats(), (4, 0, 1, 5, 15, 3))

    def test_paired_replay_distinguishes_sequence_gaps_from_queue_overruns(self):
        from collections import deque
        self.connect()
        self.service.confirm_handshake()
        channels = (Didx.DATA_POSITION,)
        request = codec.pack_stream_set(channels) + codec.STREAM_PAIR
        self.assertTrue(self.service.send(CmdId.CMD_DATA_STREAM_SET, request))
        self.service._dispatch_frame(CmdId.CMD_DATA_STREAM_SET, bytes([FbId.FB_EXECUTE]))
        self.service._stream_frames = deque(maxlen=3)
        for first in range(0, 2000, 2):
            if first == 100:
                continue
            packet = b"".join(codec.struct.pack("<BfII", 1, i * 0.25, i, i // 2)
                              for i in (first, first + 1))
            self.service._dispatch_frame(CmdId.CMD_DATA_STREAM, packet)
        self.assertEqual(self.service.stream_stats(), (1998, 1995, 0, 1999, 999, 2))
        self.assertEqual(self.service.take_stream_frames(),
                         ([(499.25,), (499.5,), (499.75,)], 1997))

    def test_uart_oversize_prefix_resync(self):
        s = self.service
        data = bytes([s.head, s.tail]) * 64
        s._buffer.extend(bytes([s.head, 3, 255]) + s._build_packet(4, data))
        s._parse_buffer()
        s.frame_received.emit.assert_called_once_with(4, data)
        self.assertFalse(s._buffer)

    def test_timed_stream_wrap_and_gap(self):
        self.connect()
        self.service.confirm_handshake()
        channels = (Didx.DATA_POSITION,)
        self.assertTrue(self.service.send(CmdId.CMD_DATA_STREAM_SET, codec.pack_stream_set(channels) + b"\xa1"))
        self.service._dispatch_frame(CmdId.CMD_DATA_STREAM_SET, bytes([FbId.FB_EXECUTE]))
        body = codec.pack_data_stream(channels, [1.25])
        for seq in (0xffffffff, 0, 3):
            self.service._dispatch_frame(CmdId.CMD_DATA_STREAM, body + codec.struct.pack("<II", seq, seq))
        self.assertEqual(self.service.take_stream_frames(), ([(1.25,)] * 3, 2))
        self.assertEqual(self.service._decoder.tick_ms, 3)

if __name__ == '__main__':
    unittest.main()
