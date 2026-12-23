import unittest
from unittest.mock import Mock, patch
from threading import Event
from app.services.calibration_link import CalibrationLink
from protocol import CmdId


class CalibrationSessionTests(unittest.TestCase):
    def setUp(self):
        self.service = Mock(_session=7, _stop=Event(), _closing=False, is_connected=True)
        self.link = CalibrationLink(self.service, None)

    def test_adjacent_same_clock(self):
        cmd = CmdId.CMD_SPEED_RIPPLE
        def send(key, payload, owner):
            self.assertIs(owner, self.link)
            owner.receive(key, payload)
            return True
        self.service.send.side_effect = send
        with patch("app.services.calibration_link.monotonic", return_value=1):
            self.assertEqual(self.link.request(cmd, b"first"), b"first")
            self.assertEqual(self.link.request(cmd, b"second"), b"second")

    def test_cancel_and_reconnect(self):
        self.link.cancel()
        with self.assertRaises(RuntimeError):
            self.link.send_nowait(CmdId.CMD_MECH_TUNNING,b"")
        self.service.send.assert_not_called()
        self.link.send_nowait(CmdId.CMD_DISABLE,b"")
        self.service._session += 1
        with self.assertRaises(RuntimeError):
            self.link.send_nowait(CmdId.CMD_DISABLE,b"")
        self.service.send.assert_called_once()

    def test_heartbeat_and_stream(self):
        import struct
        heartbeat=struct.pack("<BBHBBfff",0,0,4096,28,0,0,0,5)
        self.assertFalse(self.link.receive(CmdId.CMD_HEARTBEAT,heartbeat))
        self.link.idle()
        self.assertEqual(self.link.heartbeat_dict()['vbus_V'],16)
        self.assertTrue(self.link.receive(CmdId.CMD_DATA_STREAM,b"sample"))
        self.assertEqual(self.link.stream_buf.pop()[1],b"sample")
