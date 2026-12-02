"""在主机编译真实 usb_com，验证命令与参数解包及队列行为。"""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class UsbComTests(unittest.TestCase):
    def test_frame_unpacking(self):
        with tempfile.TemporaryDirectory() as tmp:
            binary = Path(tmp) / 'test_usb_com'
            subprocess.run([
                'gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                '-fsanitize=address,undefined', '-g',
                '-I' + str(ROOT / 'abs'),
                '-I' + str(ROOT / 'protocol'),
                str(Path(__file__).with_suffix('.c')),
                str(ROOT / 'abs/usb_com.c'),
                '-o', str(binary),
            ], check=True)
            result = subprocess.run([str(binary)], check=True, stdout=subprocess.PIPE, text=True, timeout=10)
            self.assertIn('usb_com tests passed', result.stdout)


if __name__ == '__main__':
    unittest.main()
