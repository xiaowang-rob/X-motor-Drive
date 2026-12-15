"""不依赖 Qt 的协议生成与编解码回归测试。"""
import math
import struct
import unittest

from app.services import payload_codec as codec
from protocol import CmdId, Didx, FbId, PARAMETERS, Pidx, eCalibrationResult, eMotorState


class ProtocolTest(unittest.TestCase):
    def test_extended_heartbeat_keeps_legacy_fields(self):
        base = codec.pack_heartbeat([1, 0, 24.0, 35, 0])
        extension = struct.pack("<fff", 2.5, 0.375, 5.0)
        self.assertEqual(codec.unpack_heartbeat(base), [1, 0, 24.0, 35, 0])
        self.assertEqual(codec.unpack_heartbeat(base + extension),
                         [1, 0, 24.0, 35, 0, 2.5, 0.375, 5.0])

        self.assertEqual(codec.unpack_heartbeat(base + extension + b"\x05")[-1], 5)
        self.assertNotIn(0x45, PARAMETERS)
        self.assertNotIn(0x46, PARAMETERS)
        self.assertEqual(Pidx.PARAM_MOTOR_MAX_CURRENT, 0x4D)

    def test_calibration_feedback_is_separate_from_runtime_faults(self):
        self.assertIsNone(codec.unpack_calibration_feedback(bytes([FbId.FB_EXECUTE, 0])))
        self.assertEqual(codec.unpack_calibration_feedback(bytes([
            FbId.FB_FAILURE, eCalibrationResult.CAL_IMBALANCE,
        ])), "相电阻不平衡")
        for status in (FbId.FB_EXECUTE, FbId.FB_FAILURE):
            with self.subTest(status=status), self.assertRaises(ValueError):
                codec.unpack_calibration_feedback(bytes([status]))
        with self.assertRaises(ValueError):
            codec.unpack_calibration_feedback(bytes([FbId.FB_FAILURE, 0]))

    def test_fixed_payload_bytes(self):
        self.assertEqual(codec.pack_connect(True), b"\x01")
        self.assertEqual(codec.pack_openloop_ctrl(0.5, 1.0).hex(), "80000000803f")
        self.assertEqual(codec.pack_current_torque(2.0).hex(), "00000040")
        self.assertEqual(codec.pack_single(1.0).hex(), "0000803f")
        self.assertEqual(codec.pack_ctrl_config(eMotorState.MOTOR_OPENLOOP, 1),
                         bytes([eMotorState.MOTOR_OPENLOOP, 1]))
        self.assertEqual(codec.pack_ctrl_config_mit(1.0, 2.0),
                         bytes([eMotorState.MOTOR_MIT_MODE]) + bytes.fromhex("10000001000002"))

    def test_connect_versions(self):
        payload = bytes.fromhex("030201000001000007000200")
        self.assertEqual(codec.unpack_connect_versions(payload),
                         ("1.2.3", "0.1.0", "2.0.7"))
        with self.assertRaises(ValueError):
            codec.unpack_connect_versions(payload[:8])

    def test_parameters_and_special_requests(self):
        meta = PARAMETERS[Pidx.PARAM_MOTOR_RS]
        payload = codec.pack_param(meta, 1.25)
        self.assertEqual(payload[0], meta.id)
        returned, value = codec.unpack_param(payload)
        self.assertIs(returned, meta)
        self.assertAlmostEqual(value, 1.25)
        self.assertEqual(codec.pack_param_read(meta), bytes([meta.id]))
        self.assertEqual(codec.special_request("CMD_PARAM_WRITE", "apply"), b"\xff")
        self.assertEqual(codec.special_request("CMD_PARAM_RELOAD", "all"), b"\xff")
        with self.assertRaises(ValueError):
            codec.unpack_param(b"\xff\x00")

    def test_streams_and_dynamic_length_validation(self):
        channels = (Didx.DATA_POSITION, Didx.DATA_VBUS)
        subscription = codec.pack_stream_set(channels)
        self.assertEqual(subscription, bytes([2, *channels]))
        packet = codec.pack_data_stream(channels, (3.25, 48.0))
        values = codec.unpack_data_stream(packet, channels)
        self.assertAlmostEqual(values[0], 3.25)
        self.assertAlmostEqual(values[1], 48.0)
        with self.assertRaises(ValueError):
            codec.pack_stream_set(range(6))
        with self.assertRaises(ValueError):
            codec.unpack_data_stream(b"\x02\x00", channels)

    def test_heartbeat_scale_and_mit_round_trip(self):
        heartbeat = codec.pack_heartbeat([1, 0, 48.5, 40, 41])
        self.assertEqual(heartbeat.hex(), "010080302829")
        decoded = codec.unpack_heartbeat(heartbeat)
        self.assertEqual(decoded[:2], [1, 0])
        self.assertAlmostEqual(decoded[2], 48.5)
        self.assertEqual(decoded[3:], [40, 41])
        payload = codec.pack_mit_ctrl(-1.5, 2.5, -3.25, velocity_exp=6, torque_exp=8)
        self.assertEqual(len(payload), 8)
        self.assertEqual(payload.hex(), "0000fa8aa000c0fc")
        self.assertEqual(int.from_bytes(payload[:3], "little", signed=True), -393216)
        self.assertEqual(payload[3], 0x8A)
        with self.assertRaises(ValueError):
            codec.pack_mit_ctrl(0, velocity_exp=9)

    def test_rl_diagnostic_result_keeps_partial_measurement(self):
        packet = struct.pack("<BBBBBfffBff", FbId.FB_FAILURE, eCalibrationResult.CAL_INVALID_DATA,
                             6, 4, 7, 0.048, 120e-6, 0.42, 0, 1.25, 4.0)
        failure, flags, r_status, l_status, rs, l0, residual, stage, peak, limit = codec.unpack_rl_diagnostic(packet)
        self.assertEqual((stage, peak, limit), (0, 1.25, 4.0))
        self.assertIsNotNone(failure)
        self.assertEqual((flags, r_status, l_status), (6, 4, 7))
        self.assertAlmostEqual(rs, 0.048)
        self.assertAlmostEqual(l0, 120e-6)
        self.assertAlmostEqual(residual, 0.42)
        self.assertEqual(codec.pack_calibration(CmdId.CMD_RL_DIAGNOSTIC, {"tune_current": 2.0}),
                         struct.pack("<f", 2.0))

    def test_calibration_bytes(self):
        values = {"tune_current": 1.0, "tune_vel": -2.0}
        self.assertEqual(codec.pack_calibration(CmdId.CMD_RL_TUNNING,
                                               {"tune_current": 1.0}).hex(), "0000803f")
        self.assertEqual(codec.pack_calibration(CmdId.CMD_PSIF_TUNNING,
                                               {"tune_vel": -2.0}).hex(), "000000c0")
        for command in (CmdId.CMD_MECH_TUNNING, CmdId.CMD_OBS_TUNNING,
                        CmdId.CMD_PID_TUNNING, CmdId.CMD_MIT_TUNNING):
            self.assertEqual(codec.pack_calibration(command, values).hex(),
                             "0000803f000000c0")

    def test_mit_saturation_and_rounding(self):
        self.assertEqual(codec.pack_mit_ctrl(1000, 1000, -1000).hex(),
                         "ffff7f8aff7f0080")
        self.assertEqual(codec.pack_mit_ctrl(-0.5 / (1 << 18), -0.5, 0.5,
                                            velocity_exp=0, torque_exp=0).hex(),
                         "ffffff00ffff0100")
        for mode in (eMotorState.MOTOR_IDLE, eMotorState.MOTOR_MIT_MODE, 255):
            with self.assertRaises(ValueError):
                codec.pack_ctrl_config(mode)

    def test_limits_and_invalid_values(self):
        saturated = codec.pack_openloop_ctrl(1e9, 0)
        self.assertEqual(saturated[0:2], b"\xff\xff")
        with self.assertRaises(ValueError):
            codec.pack_openloop_ctrl(math.nan, 0)
        with self.assertRaises(ValueError):
            codec.unpack_heartbeat(b"\x01")
        with self.assertRaises(ValueError):
            codec.pack_value(PARAMETERS[Pidx.PARAM_MOTOR_RS], math.inf)


class PresetStorageTests(unittest.TestCase):
    def test_atomic_save_and_reserved_names(self):
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from app.services.config_store import ConfigStore
        with TemporaryDirectory() as directory:
            store = ConfigStore(directory)
            store.path("s5").write_text('{"params":{"PARAM_MOTOR_RATED_CURRENT":5,"PARAM_PRO_TOLERANCE":0.1,"PARAM_PRO_TOLERANCE_TIME_MS":2}}')
            self.assertEqual(store.load("s5"), {"PARAM_MOTOR_RATED_CURRENT":5, "PARAM_MOTOR_MAX_CURRENT":5.5})
            store.path("old").write_text('{"params":{"PARAM_DCLKP":0.12,"PARAM_MOTOR_RS":0.5}}')
            self.assertEqual(store.load("old"), {"PARAM_DCLKP": 0.0, "PARAM_MOTOR_RS": 0.5})
            store.save("new", {"PARAM_DCLKP": 0.12})
            self.assertEqual(store.load("new")["PARAM_DCLKP"], 0.12)
            store.save("实验", {"a": 1})
            with patch("app.services.config_store.os.replace", side_effect=OSError):
                with self.assertRaises(OSError):
                    store.save("实验", {"a": 2})
            self.assertEqual(store.load("实验"), {"a": 1})
            for name in ("../x", "config", "CONFIG", "CON", "a:b", "a."):
                with self.assertRaises(ValueError):
                    store.save(name, {})


if __name__ == "__main__":
    unittest.main()
