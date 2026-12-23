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
            sanitizers = ['-fsanitize=address,undefined']
            # MinGW may lack the ASan/UBSan runtime libraries. Probe separately
            # so compile errors or sanitizer findings in the real test still fail.
            probe = subprocess.run(['gcc', *sanitizers, '-x', 'c', '-', '-o',
                                    str(Path(tmp) / 'probe.exe')],
                                   input='int main(void) { return 0; }', text=True,
                                   capture_output=True)
            if probe.returncode:
                if 'mingw' not in subprocess.check_output(['gcc', '-dumpmachine'], text=True):
                    self.fail(probe.stderr)
                print('MinGW sanitizer runtime unavailable: UBSan trap mode only, no ASan')
                sanitizers = ['-fsanitize=undefined', '-fsanitize-undefined-trap-on-error']
            subprocess.run([
                'gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                *sanitizers, '-g',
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
