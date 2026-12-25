"""不依赖 Qt 的协议生成与编解码回归测试。"""
import math
import struct
import unittest

from app.services import payload_codec as codec
from protocol import CmdId, Didx, FbId, PARAMETERS, Pidx, eCalibrationResult, eMotorState


class ProtocolTest(unittest.TestCase):
    def test_classic_can_identifiers(self):
        from protocol import CAN_CODES
        self.assertEqual(len(CAN_CODES), 13)
        ids = set()
        for node in range(16):
            for command in CAN_CODES:
                for reply in (False, True):
                    ident = codec.pack_can_id(node, command, reply=reply)
                    self.assertEqual(codec.unpack_can_id(ident), (node, command, reply))
                    ids.add(ident)
        self.assertEqual(len(ids), 416)
        for ident in set(range(2048)) - ids:
            with self.assertRaises(ValueError):
                codec.unpack_can_id(ident)
        for bad in (-1, 16, 31, 712, 2.5):
            with self.assertRaises(ValueError):
                codec.pack_can_id(bad, CmdId.CMD_MIT_CTRL)
        self.assertEqual(codec.pack_can_id(1, CmdId.CMD_DISABLE), 0x021)
        self.assertEqual(codec.pack_can_id(1, CmdId.CMD_CTRL_CONFIG), 0x041)
        self.assertEqual(codec.pack_can_id(1, CmdId.CMD_MIT_CTRL), 0x061)
        self.assertEqual(codec.pack_can_id(1, CmdId.CMD_MIT_CTRL, reply=True), 0x071)
        self.assertEqual(len(codec.pack_ctrl_config_mit(1,.1)), 8)
        self.assertEqual(len(codec.pack_mit_ctrl(1,2,3)), 8)

    def test_can_target_reply(self):
        self.assertEqual(codec.unpack_can_target_reply(bytes([0x91])), (True, None))
        self.assertEqual(codec.unpack_can_target_reply(bytes([0x9E])), (False, None))
        self.assertEqual(codec.unpack_can_target_reply(bytes.fromhex("9e 00 00 00 80 00 80 13")),
                         (True, (0.158, None, None, 19)))
        for bad in (b"", bytes(1), bytes(2), bytes(7), bytes(9)):
            with self.assertRaises(ValueError):
                codec.unpack_can_target_reply(bad)

    def test_can_status(self):
        self.assertEqual(codec.pack_can_id(1, CmdId.CMD_CAN_STATUS), 0x1A1)
        self.assertEqual(codec.pack_can_id(1, CmdId.CMD_CAN_STATUS, reply=True), 0x1B1)
        self.assertEqual(codec.unpack_can_status(bytes.fromhex("24 fa ff 19 00 a7 f9 13")),
                         (-1.5, 2.5, -3.25, 19))
        self.assertEqual(codec.unpack_can_status(bytes.fromhex("00 00 80 00 80 00 80 ff")),
                         (None, None, None, 255))
        self.assertEqual(codec.unpack_can_status(bytes.fromhex("ff ff 7f 01 80 ff 7f 00")),
                         (8388.607, -3276.7, 65.534, 0))
        for n in (0, 1, 7, 9):
            with self.assertRaises(ValueError):
                codec.unpack_can_status(bytes(n))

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

    def test_encoder_poles(self):
        from protocol import eEncList
        ok = bytes([FbId.FB_EXECUTE, 0])
        bad = bytes([FbId.FB_FAILURE, eCalibrationResult.CAL_ENCODER_POLE_PAIRS])
        decode = codec.unpack_encoder_feedback
        for reason, hint in ((eCalibrationResult.CAL_INVALID_DATA, "对齐电流"),
                             (eCalibrationResult.CAL_NOT_READY, "电流环增益")):
            reply = bytes([FbId.FB_FAILURE, reason, eEncList.ENC_SINCOS, 7, 0])
            self.assertIn(hint, decode(reply)["failure"])
        self.assertFalse(decode(ok)["detail"])
        self.assertIn("匹配", decode(ok + bytes([eEncList.ENC_MT6816, 3, 3]))["detail"])
        self.assertIn("无感", decode(ok + bytes([eEncList.ENC_NONE, 14, 0]))["detail"])
        self.assertIn("当前配置 14，正反扫拟合为 3", decode(bad + bytes([eEncList.ENC_INT, 14, 3]))["failure"])
        self.assertIn("未得到可信", decode(bad + bytes([eEncList.ENC_MT6816, 14, 0]))["failure"])
        self.assertIn("无法独立核验", decode(ok + bytes([eEncList.ENC_SINCOS, 3, 0]))["detail"])
        self.assertIn("每圈 1 个", decode(ok + bytes([eEncList.ENC_SINCOS, 7, 7]))["detail"])
        self.assertIn("每圈 7 个", decode(ok + bytes([eEncList.ENC_SINCOS, 14, 2]))["detail"])
        self.assertIn("不兼容", decode(bad + bytes([eEncList.ENC_SINCOS, 7, 2]))["failure"])
        with self.assertRaises(ValueError):
            decode(ok + bytes([eEncList.ENC_SINCOS, 7, 2]))
        self.assertIn("无法推算", decode(bad + bytes([eEncList.ENC_SINCOS, 3, 0]))["failure"])
        with self.assertRaises(ValueError):
            decode(ok + bytes([eEncList.ENC_MT6816, 14, 3]))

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

    def test_invalid_version_codes(self):
        for versions in [(0x1000000, 0, 1), (1, 2, 1), (1, 0, 0x1000000)]:
            with self.subTest(versions=versions), self.assertRaises(ValueError):
                codec.unpack_connect_versions(struct.pack("<III", *versions))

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

    def test_paired_frame_is_atomic_for_all_widths(self):
        import struct
        for n in range(1, 4):
            ids = (Didx.DATA_POSITION, Didx.DATA_MOTOR_STATE, Didx.DATA_VELOCITY)[:n]
            decoder = codec.StreamDecoder(ids, paired=True)
            body = codec.pack_data_stream(ids, (1.25, 1, -2)[:n])
            first = body + struct.pack("<II", 0xffffffff, 1)
            second = body + struct.pack("<II", 0, 2)
            for invalid in (bytes([0]) + second[1:], second[:1]+struct.pack("<f",float("nan"))+second[5:]):
                with self.assertRaises(ValueError):
                    decoder.decode_packet(first+invalid)
                self.assertEqual((decoder.sequence,decoder.tick_ms,decoder.missing), (None,None,0))
            self.assertEqual(decoder.decode_packet(first+second), ((1.25,1,-2)[:n],)*2)
            self.assertEqual((decoder.sequence,decoder.tick_ms,decoder.missing), (0,2,0))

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

    def test_phase_reply(self):
        for code in (0,eCalibrationResult.CAL_IMBALANCE):
            packet = struct.pack("<BB3f", FbId.FB_FAILURE if code else FbId.FB_EXECUTE,
                                 code,.071,.070,.072)
            failure, phases = codec.unpack_rl_feedback(packet)
            self.assertEqual(bool(failure),bool(code))
            self.assertAlmostEqual(phases[1],.07)
            with self.assertRaises(ValueError):
                codec.unpack_rl_feedback(packet[:-1])
        self.assertEqual(codec.unpack_rl_feedback(bytes([FbId.FB_EXECUTE,0])),(None,None))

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

    def test_controller_tune_bytes(self):
        self.assertEqual(codec.pack_calibration(CmdId.CMD_PID_TUNNING, {"scope": 1}), bytes([1]))
        full = dict(scope=2, kt=.5, j=.25, b=0)
        self.assertEqual(codec.pack_calibration(CmdId.CMD_PID_TUNNING, full).hex(),
                         "020000003f0000803e00000000")
        for invalid in (dict(scope=2), dict(full, j=0), dict(full, b=-1)):
            with self.assertRaises(ValueError):
                codec.pack_calibration(CmdId.CMD_PID_TUNNING, invalid)
        for scope in (0, True, 3, None, 1.5):
            with self.assertRaises(ValueError):
                codec.pack_calibration(CmdId.CMD_PID_TUNNING, {"scope": scope})

    def test_calibration_bytes(self):
        values = {"tune_current": 1.0, "tune_vel": -2.0}
        self.assertEqual(codec.pack_calibration(CmdId.CMD_RL_TUNNING,
                                               {"tune_current": 1.0}).hex(), "0000803f")
        self.assertEqual(codec.pack_calibration(CmdId.CMD_PSIF_TUNNING,
                                               {"tune_vel": -2.0}).hex(), "000000c0")
        self.assertEqual(codec.pack_calibration(CmdId.CMD_OBS_TUNNING, {"tune_current": 1.0}).hex(), "0000803f")
        with self.assertRaises(ValueError):
            codec.pack_calibration(CmdId.CMD_MECH_TUNNING, values)
        for kt in (0, -1, float("nan")):
            with self.assertRaises(ValueError):
                codec.pack_mechanical_sweep(kt, 1.)
            with self.assertRaises(ValueError):
                codec.pack_mechanical_sweep(1., kt)
        self.assertEqual(codec.pack_mechanical_sweep(1., 20.).hex(), "0000803f0000a04101")
        self.assertEqual(codec.pack_mechanical_sweep(1., 20., low_speed=True)[-1], 2)
        for command in (CmdId.CMD_MIT_TUNNING,):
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
    def test_sincos_presets_do_not_inherit_another_motors_calibration(self):
        from tempfile import TemporaryDirectory
        from app.services.config_store import ConfigStore
        with TemporaryDirectory() as directory:
            store = ConfigStore(directory)
            params = {"PARAM_ROTOR_ENC": 5}
            store.save("s6", params)
            self.assertEqual(store.load("s6"), dict(params, PARAM_SINCOS_CROSS=2,
                                                     PARAM_SINCOS_RATIO=1))
            params["PARAM_SINCOS_CROSS"] = -0.04
            store.save("s7", params)
            self.assertEqual(store.load("s7"), dict(params, PARAM_SINCOS_RATIO=1))
            params["PARAM_SINCOS_RATIO"] = 3
            store.save("s8", params)
            self.assertEqual(store.load("s8"), params)
            store.save("spi", {"PARAM_ROTOR_ENC": 3})
            self.assertEqual(store.load("spi"), {"PARAM_ROTOR_ENC": 3})

    def test_legacy_weakening_defaults_off(self):
        import tempfile
        from pathlib import Path
        from app.services.config_store import ConfigStore
        with tempfile.TemporaryDirectory() as folder:
            store = ConfigStore(Path(folder))
            store.save("weak", {"PARAM_FW_CURRENT_RATIO": .5})
            self.assertIs(store.load("weak")["PARAM_FW_ENABLE"], False)
            store.save("weak", {"PARAM_FW_ENABLE": True})
            self.assertIs(store.load("weak")["PARAM_FW_ENABLE"], True)

    def test_atomic_save_and_reserved_names(self):
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from app.services.config_store import ConfigStore
        with TemporaryDirectory() as directory:
            store = ConfigStore(directory)
            store.path("s5").write_text('{"params":{"PARAM_MOTOR_RATED_CURRENT":5,"PARAM_PRO_TOLERANCE":0.1,"PARAM_PRO_TOLERANCE_TIME_MS":2}}')
            self.assertEqual(store.load("s5"), {"PARAM_MOTOR_RATED_CURRENT":5, "PARAM_MOTOR_MAX_CURRENT":5.5})
            store.path("old").write_text('{"params":{"PARAM_DCLKP":0.12,"PARAM_MOTOR_RS":0.5}}')
            self.assertEqual(store.load("old"), {"PARAM_DCLKP": 0.0, "PARAM_MOTOR_RS": 0.5,
                "PARAM_MOTOR_RU": 0., "PARAM_MOTOR_RV": 0., "PARAM_MOTOR_RW": 0.,
                "PARAM_PHASE_R_ENABLE": False,
                "PARAM_BOOST_ENABLE": False, "PARAM_BOOST_RATIO": .1,
                "PARAM_BOOST_FULL_SPEED": 10., "PARAM_BOOST_EXIT_SPEED": 30.,
                "PARAM_VSCHED_START": 5., "PARAM_VSCHED_END": 10.,
                "PARAM_VSCHED_ENABLE": False, "PARAM_VSCHED_RATIO": .6666667,
                "PARAM_RIPPLE_ENABLE": False, "PARAM_RIPPLE_ORDER1": 0, "PARAM_RIPPLE_ORDER2": 0,
                "PARAM_RIPPLE_COS1": 0, "PARAM_RIPPLE_COS2": 0,
                "PARAM_RIPPLE_SIN1": 0, "PARAM_RIPPLE_SIN2": 0})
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
