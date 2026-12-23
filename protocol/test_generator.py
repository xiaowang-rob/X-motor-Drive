"""协议元数据生成校验及手写 APP payload 宏的字节回归，不依赖 Qt。"""
import copy
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

from gen_protocol import _render_c_headers, _render_devices, _render_init
from schema import load_yaml, normalize

SOURCE = Path(__file__).resolve().parent
CC = os.environ.get("CC", "gcc" if os.name == "nt" else "cc")


def _write_protocol_headers(root, headers):
    for name, content in headers.items():
        (root / name).write_text(content, encoding="utf-8")
    (root / "payload.h").write_text(
        (SOURCE.parent / "firmware" / "MOTOR_DRIVE" / "app" / "payload.h").read_text(encoding="utf-8"),
        encoding="utf-8")


class GeneratorTest(unittest.TestCase):
    def test_device_ids_and_version_encoding(self):
        doc = load_yaml(SOURCE / "devices.yaml")
        header, module = _render_devices(doc)
        namespace = {}
        exec(module, namespace)
        expected = {"XDR_S_APP": 0x5760, "XDR_S_BL": 0x5761,
                    "XDR_P_APP": 0x5770, "XDR_P_BL": 0x5771}
        for name, pid in expected.items():
            self.assertEqual(namespace[name + "_USB_VID"], 0x0483)
            self.assertEqual(namespace[name + "_USB_PID"], pid)
            self.assertIn(f"#define {name}_USB_PID 0x{pid:04X}U", header)
        encode = namespace["VERSION_ENCODE"]
        cases = [(1, 2, 3), (0, 0, 0), (255, 255, 255), (256, 257, 258), (-1, -2, -3)]
        with tempfile.TemporaryDirectory(dir=os.environ.get("TMPDIR")) as directory:
            source = Path(directory) / "version.c"
            program = Path(directory) / "version"
            assertions = "\n".join(
                f'_Static_assert(VERSION_ENCODE({a}, {b}, {c}) == {encode(a, b, c)}U, "version");'
                for a, b, c in cases)
            source.write_text(header + assertions + "\nint main(void) { return 0; }\n")
            subprocess.run([CC, "-std=c11", str(source), "-o", str(program)], check=True)
            subprocess.run([str(program)], check=True)
        self.assertEqual(encode(1, 2, 3), 0x010203)

    def test_invalid_usb_id(self):
        doc = load_yaml(SOURCE / "devices.yaml")
        doc["devices"]["xdr_s"]["app"]["pid"] = 0x10000
        with self.assertRaises(ValueError):
            _render_devices(doc)

    def setUp(self):
        self.source = load_yaml(SOURCE / "cmd.yaml")
        self.types = load_yaml(SOURCE / "fieldvaluetype.yaml")
        self.obs = load_yaml(SOURCE / "obsdata.yaml")
        self.doc = normalize(self.source)

    def test_payload_descriptions_do_not_affect_generation(self):
        params = load_yaml(SOURCE / "parameter.yaml")
        changed = copy.deepcopy(self.source)
        for command in changed["commands"]:
            command["request"] = "仅供查阅，不要求布局有效"
            command.pop("response", None)
            command["request_variants"] = {"unused": None}
        normalized = normalize(changed)
        self.assertEqual(normalized, self.doc)
        headers = _render_c_headers(self.types, params, self.obs, normalized)
        self.assertEqual(headers, _render_c_headers(self.types, params, self.obs, self.doc))
        self.assertEqual(_render_init(self.types, params, self.obs, normalized),
                         _render_init(self.types, params, self.obs, self.doc))
        self.assertEqual(headers["cmd_list.h"].count("#define"), 1)  # include guard
        self.assertNotIn("#include", headers["cmd_list.h"])
        self.assertEqual(headers["cmd_list.h"].count("typedef enum"), 4)
        self.assertEqual(set(headers), {"cmd_list.h", "can_id.h", "fieldvaluetype.h",
                                        "parameter_list.h", "data_list.h"})

    def test_can_codes_are_distinct_six_bit_values(self):
        changed = copy.deepcopy(self.source)
        changed["commands"][0]["can_code"] = 63
        self.assertEqual(normalize(changed)["commands"][0]["can_code"], 63)
        for bad in (0, 64, True, 1):
            changed = copy.deepcopy(self.source)
            changed["commands"][0]["can_code"] = bad
            with self.assertRaises(ValueError):
                normalize(changed)

    def test_duplicate_command_id_rejected(self):
        changed = copy.deepcopy(self.source)
        changed["commands"][1]["id"] = changed["commands"][0]["id"]
        with self.assertRaises(ValueError):
            normalize(changed)

    def test_internal_scale_decode_macros(self):
        headers = _render_c_headers(self.types, load_yaml(SOURCE / "parameter.yaml"),
                                    self.obs, self.doc)
        program = '''#include "payload.h"
#include <assert.h>
#include <math.h>
int main(void) {
    unsigned char packet[] = {MOTOR_MIT_MODE, 16, 0, 128, 1, 0, 64, 0};
    int length = 0, mode = 0, control = 0;
    float kp = 0, kd = 0;
    DEPACK_CTRL_MODE_REQUEST(packet, mode);
    assert(mode == MOTOR_MIT_MODE);
    DEPACK_CTRL_CONFIG_MIT_REQUEST(packet, kp, kd);
    assert(mode == MOTOR_MIT_MODE && kp == 1.5f && kd == 0.25f);
    packet[1] = 8;
    DEPACK_CTRL_CONFIG_MIT_REQUEST(packet, kp, kd);
    assert(kp == 384.0f && kd == 64.0f);
    packet[1] = 0;
    DEPACK_CTRL_CONFIG_MIT_REQUEST(packet, kp, kd);
    assert(kp == 98304.0f && kd == 16384.0f);
    packet[1] = 32;
    DEPACK_CTRL_CONFIG_MIT_REQUEST(packet, kp, kd);
    assert(kp == 0x1.8p-16f && kd == 0x1p-18f);
    unsigned char high[] = {MOTOR_MIT_MODE, 16, 255, 255, 255, 0, 0, 128};
    DEPACK_CTRL_CONFIG_MIT_REQUEST(high, kp, kd);
    assert(kp > 255.99f && kd == 128.0f);
    for (unsigned exp = 0; exp < 256; ++exp) {
        high[1] = (unsigned char)exp;
        DEPACK_CTRL_CONFIG_MIT_REQUEST(high, kp, kd);
        assert(kp == (float)ldexp(16777215.0, -(int)exp));
        assert(kd == (float)ldexp(8388608.0, -(int)exp));
    }
    unsigned char normal[] = {MOTOR_OPENLOOP, 1};
    DEPACK_CTRL_MODE_REQUEST(normal, mode);
    assert(mode == MOTOR_OPENLOOP);
    DEPACK_CTRL_CONFIG_REQUEST(normal, control);
    assert(mode == MOTOR_OPENLOOP && control == 1);
    DEPACK_CTRL_CONFIG_REQUEST(normal, control);
    assert(control == 1);
    DEPACK_CTRL_CONFIG_REQUEST(normal, control);
    assert(control == 1);
    DEPACK_CTRL_CONFIG_REQUEST(normal, control);
    assert(control == 1);
    const unsigned char mit[] = {0, 0, 0xFA, 0x8A, 0xA0, 0, 0xC0, 0xFC};
    float position = 0, velocity = 0, torque = 0;
    DEPACK_MIT_CTRL_REQUEST(length, mit, position, velocity, torque);
    assert(length == 8 && position == -1.5f && velocity == 2.5f && torque == -3.25f);
    return 0;
}
'''
        with tempfile.TemporaryDirectory(dir=os.environ.get("TMPDIR")) as directory:
            root = Path(directory)
            _write_protocol_headers(root, headers)
            (root / "config.c").write_text(program)
            subprocess.run([CC, "-std=c99", "-Wall", "-Wextra", "-Werror",
                            str(root / "config.c"), "-o", str(root / "config")], check=True)
            subprocess.run([str(root / "config")], check=True)

    def test_c_field_value_type_sizes(self):
        for changed in (False, True):
            types = copy.deepcopy(self.types)
            if changed:
                types["value_type"]["FLD_I24"]["size"] = 2
            header = _render_c_headers(
                types, load_yaml(SOURCE / "parameter.yaml"),
                load_yaml(SOURCE / "obsdata.yaml"), self.doc)["fieldvaluetype.h"]
            assertions = "\n".join(
                f"    assert(field_value_type_size({name}) == {spec['size']}U);"
                for name, spec in types["value_type"].items())
            program = ('#include "fieldvaluetype.h"\n#include <assert.h>\n'
                       'int main(void) {\n' + assertions + '\n'
                       '    assert(field_value_type_size((eFieldValueType)-1) == 0U);\n'
                       '    assert(field_value_type_size((eFieldValueType)255) == 0U);\n'
                       '    return 0;\n}\n')
            with tempfile.TemporaryDirectory(dir=os.environ.get("TMPDIR")) as scratch:
                root = Path(scratch)
                (root / "fieldvaluetype.h").write_text(header, encoding="utf-8")
                source = root / "sizes.c"
                source.write_text(program, encoding="utf-8")
                for standard in ("c99", "c11"):
                    binary = root / standard
                    subprocess.run([CC, f"-std={standard}", "-Wall", "-Wextra", "-Werror",
                                    str(source), "-o", str(binary)], check=True,
                                   capture_output=True, text=True)
                    subprocess.run([str(binary)], check=True, capture_output=True, text=True)

    def test_c_macros_golden_bytes(self):
        headers = _render_c_headers(self.types, load_yaml(SOURCE / "parameter.yaml"),
                                    load_yaml(SOURCE / "obsdata.yaml"), self.doc)
        program = r'''
#include "payload.h"
#include <assert.h>
#include <math.h>
int main(void) {
    uint8_t packet[16], length = 0, mode = 0, id = 0;
    float value = 0, duty = 0, position = 0, velocity = 0, torque = 0, kp = 0, kd = 0;
    const uint8_t status[] = {0x24,0xfa,0xff,0x19,0,0xa7,0xf9,19};
    payload_can_status(packet, -1.5f, 2.5f, -3.25f, 19);
    assert(memcmp(packet, status, 8) == 0);
    payload_can_status(packet, NAN, INFINITY, -INFINITY, 255);
    assert(payload_i24(packet) == -8388608 && payload_i16(packet+3) == -32768);
    assert(payload_i16(packet+5) == -32768 && packet[7] == 255);
    payload_can_status(packet, 8389.f, -3277.f, 66.f, 0);
    assert(payload_i24(packet) == -8388608 && payload_i16(packet+3) == -32768);
    assert(payload_i16(packet+5) == -32768 && packet[7] == 0);
    payload_can_status(packet, 8388.607f, -3276.7f, 65.534f, 0);
    assert(payload_i24(packet) == 8388607 && payload_i16(packet+3) == -32767);
    assert(payload_i16(packet+5) == 32767);
    payload_can_status(packet, -8388.607f, 3276.7f, -65.534f, 0);
    assert(payload_i24(packet) == -8388607 && payload_i16(packet+3) == 32767);
    assert(payload_i16(packet+5) == -32767);
    payload_can_status(packet, -0.0005f, 0.05f, -0.001f, 0);
    assert(payload_i24(packet) == -1 && payload_i16(packet+3) == 1);
    assert(payload_i16(packet+5) == -1);
    const uint8_t heartbeat[] = {1, 2, 0x80, 0x30, 40, 0};
    payload_heartbeat(packet, 1, 2, 48.5f, 40);
    assert(memcmp(packet, heartbeat, sizeof(heartbeat)) == 0);
    payload_heartbeat(packet, 1, 2, NAN, -10.0f);
    assert(payload_u16(packet + 2) == 0 && packet[4] == 0);
    payload_heartbeat(packet, 1, 2, 500.0f, 300.0f);
    assert(payload_u16(packet + 2) == UINT16_MAX && packet[4] == UINT8_MAX);
    ENPACK_FEEDBACK(length, packet, true);
    assert(length == 1 && packet[0] == 0x91);
    ENPACK_FEEDBACK(length, packet, false);
    assert(length == 1 && packet[0] == 0x9E);
    DEPACK_CONNECT_REQUEST(length, packet, mode);
    assert(length == 1 && mode == 0x9E);
    DEPACK_PARAM_READ_REQUEST(length, packet, id);
    assert(length == 1 && id == 0x9E);
    DEPACK_DATA_ASK_REQUEST(length, packet, id);
    assert(length == 1 && id == 0x9E);
    const uint8_t versions[] = {3, 2, 1, 0, 0, 1, 0, 0, 7, 0, 2, 0};
    payload_connect_versions(packet, 0x010203, 0x000100, 0x020007);
    assert(CONNECT_RESPONSE_SIZE == sizeof(versions));
    assert(memcmp(packet, versions, sizeof(versions)) == 0);
    const uint8_t openloop[] = {0, 0x32, 0, 0, 0x80, 0x3F};
    DEPACK_OPENLOOP_CTRL_REQUEST(length, openloop, duty, value);
    assert(length == 6 && duty == 0.5f && value == 1.0f);
    const uint8_t current[] = {0, 0, 0, 0x40};
    DEPACK_CUR_TAU_CTRL_REQUEST(length, current, value);
    assert(length == 4 && value == 2.0f);
    DEPACK_PID_VEL_CTRL_REQUEST(length, current, velocity);
    assert(length == 4 && velocity == 2.0f);
    DEPACK_PID_POS_CTRL_REQUEST(length, current, position);
    assert(length == 4 && position == 2.0f);
    const uint8_t mit[] = {0, 0, 0xFA, 0x8A, 0xA0, 0, 0xC0, 0xFC};
    DEPACK_MIT_CTRL_REQUEST(length, mit, position, velocity, torque);
    assert(length == 8 && position == -1.5f);
    assert(velocity == 2.5f && torque == -3.25f);
    const uint8_t config[] = {MOTOR_MIT_MODE, 16, 0, 0, 1, 0, 0, 2};
    DEPACK_CTRL_MODE_REQUEST(config, mode);
    assert(mode == MOTOR_MIT_MODE);
    DEPACK_CTRL_CONFIG_MIT_REQUEST(config, kp, kd);
    assert(mode == MOTOR_MIT_MODE && kp == 1.0f && kd == 2.0f);
    return 0;
}
'''
        with tempfile.TemporaryDirectory(dir=os.environ.get("TMPDIR")) as scratch:
            root = Path(scratch)
            _write_protocol_headers(root, headers)
            source = root / "macros.c"
            source.write_text(program, encoding="utf-8")
            for standard in ("c99", "c11"):
                binary = root / standard
                subprocess.run([CC, f"-std={standard}", "-Wall", "-Wextra", "-Werror",
                                str(source), "-o", str(binary)], check=True, capture_output=True, text=True)
                subprocess.run([str(binary)], check=True, capture_output=True, text=True)


if __name__ == "__main__":
    unittest.main()
