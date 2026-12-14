from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class AlternatingEmitterTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which('c++'), 'needs a C++14 compiler')
    def test_driver_frame_selection(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as tmp:
            binary = Path(tmp) / 'test-emitter'
            subprocess.run(['c++', '-std=c++14', '-Wall', '-Wextra', '-Werror', '-pthread',
                            '-I', root / 'docker/patches', Path(__file__).with_suffix('.cpp'),
                            '-o', binary], check=True)
            subprocess.run([binary], check=True, cwd=tmp)
