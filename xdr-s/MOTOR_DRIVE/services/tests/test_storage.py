"""在主机上编译真实 storage/parameters 实现，模拟 NOR 并验证参数重载。"""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class StorageTests(unittest.TestCase):
    def test_nor_storage_and_parameters(self):
        with tempfile.TemporaryDirectory(dir=ROOT.parent) as tmp:
            binary = Path(tmp) / 'test_storage'
            subprocess.run([
                'gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                '-I' + str(ROOT / 'services'),
                '-I' + str(ROOT / 'abs'),
                '-I' + str(ROOT / 'utils'),
                '-I' + str(ROOT / 'protocol'),
                '-I' + str(ROOT.parent / 'BSP/flash'),
                str(Path(__file__).with_name('test_storage.c')),
                str(ROOT / 'abs/storage.c'),
                str(ROOT / 'services/parameters.c'),
                str(ROOT / 'utils/crc.c'),
                '-o', str(binary),
            ], check=True)
            result = subprocess.run([str(binary)], check=True, stdout=subprocess.PIPE, text=True, timeout=10)
            self.assertIn('storage tests passed', result.stdout)
            print(result.stdout.strip())


if __name__ == '__main__':
    unittest.main()
