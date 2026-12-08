"""共有のセットアップ判定を、端末の役割と実行場所に応じて選ぶ。"""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/tools/setup-status.sh'


class SetupStatusTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.script = self.root / 'scripts/tools/setup-status.sh'
        self.script.parent.mkdir(parents=True)
        shutil.copy2(SCRIPT, self.script)
        self.write('scripts/lib/detect_host.sh', '''
detect_atd_host() { echo "$TEST_HOST"; }
atd_in_container() { [[ "$TEST_CONTAINER" = 1 ]]; }
''')
        self.write('scripts/lib/runtime.sh', 'atd_runtime_revision() { echo current; }\n')
        self.write('scripts/lib/container.sh', '''
atd_container_exec() { printf 'exec %s %s %s\\n' "$2" "$4" "$6"; shift 6; printf '[%s]\\n' "$@"; }
''')
        self.write('scripts/tools/docker.sh', "echo '[FAIL] storage unavailable'; exit 1")
        self.write('bin/docker', '#!/bin/sh\necho "${TEST_RUNNING:-false}"\n')
        self.write('bin/atd-web', '#!/bin/sh\n[ "$1" = check ]\n')
        self.write('bin/ros2', '#!/bin/sh\n[ "$*" = "pkg prefix atd_bringup" ]\n')
        (self.root / 'bin/python3').symlink_to(sys.executable)
        self.write('etc/runtime.ready', 'current\n')
        self.env = dict(PATH=str(self.root / 'bin') + os.pathsep + os.defpath, TEST_HOST='pc', TEST_CONTAINER='1',
                        ATD_DDS_CONFIG_DIR=str(self.root / 'etc'), ATD_RUNTIME_REV='current', ATD_RUNTIME_API='1',
                        ATD_SYSTEM_PYTHON=sys.executable,
                        ATD_WEB_RECORD_ROOT=str(self.root / 'records'), ATD_WEB_RESULT_ROOT=str(self.root / 'results'))

    def write(self, name, content):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)
        if name.startswith('bin/'):
            path.chmod(0o755)

    def invoke(self, *args, **env):
        return subprocess.run(['/bin/bash', str(self.script), *args], env=dict(self.env, **env), capture_output=True,
                              text=True, timeout=5)

    def test_host_reports_unavailable_docker_without_starting_it(self):
        result = self.invoke(TEST_CONTAINER='0')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('storage unavailable', result.stdout)
        self.assertIn('[未確認] Notebook Docker', result.stdout)
        result = self.invoke('--host', 'jetson', '--vehicle-profile', '/custom/車体 A.yaml',
                             TEST_CONTAINER='0', TEST_RUNNING='true')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('exec jetson /workspaces/atd/scripts/tools/setup-status.sh jetson', result.stdout)
        self.assertIn('[--vehicle-profile]\n[/custom/車体 A.yaml]', result.stdout)

    def test_notebook_and_jetson_use_their_own_shared_checks(self):
        self.write('tools/setup_progress/notebook.py', """
def notebook_progress(record_root, result_root, map_id=None):
    assert record_root.name == 'rosbags' and record_root.parent.name == 'records' and result_root.name == 'results'
    return {'steps': [dict(state='ready', title='Notebook 資産', detail=map_id or '自動', action='')]}
""")
        self.write('ros2_ws/src/atd_web_bridge/atd_web_bridge/setup_progress.py', """
def jetson_checks(**paths):
    assert all(path is None for path in paths.values())
    return {'steps': [dict(state='pending', title='車体 TF', detail='未設定', action='実測する'),
                      dict(state='unknown', title='FF 表', detail='未確認', action='保存先を調べる')]}
""")
        notebook = self.invoke()
        self.assertEqual(notebook.returncode, 0, notebook.stderr)
        self.assertIn('[確認済み] Notebook の Web UI', notebook.stdout)
        self.assertIn('[完了] Notebook 資産', notebook.stdout)
        self.assertIn('地図を Jetson に送信', notebook.stdout)
        self.assertNotIn('車体 TF', notebook.stdout)
        selected = self.invoke('--map', 'course-a')
        self.assertEqual(selected.returncode, 0, selected.stderr)
        self.assertIn('[完了] Notebook 資産　course-a', selected.stdout)
        forwarded = self.invoke('--map', 'course-a', TEST_CONTAINER='0', TEST_RUNNING='true')
        self.assertEqual(forwarded.returncode, 0, forwarded.stderr)
        self.assertIn('[--map]\n[course-a]', forwarded.stdout)
        self.assertIn('Notebook 専用', self.invoke('--map', 'course-a', TEST_HOST='jetson').stderr)
        self.assertEqual(self.invoke('--map', '../course-a').returncode, 2)
        jetson = self.invoke(TEST_HOST='jetson', ATD_RUNTIME_REV='old')
        self.assertEqual(jetson.returncode, 0, jetson.stderr)
        self.assertIn('[要確認] コンテナの初期化', jetson.stdout)
        self.assertIn('[要対応] 車体 TF', jetson.stdout)
        self.assertIn('次の作業　実測する', jetson.stdout)
        self.assertEqual(jetson.stdout.count('次の作業'), 1)
        self.assertIn('手順　保存先を調べる', jetson.stdout)

    def test_jetson_checks_use_requested_container_paths(self):
        self.write('ros2_ws/src/atd_web_bridge/atd_web_bridge/setup_progress.py', """
def jetson_checks(*, vehicle_profile, auto_calibration_path, feedforward_path):
    detail = f'{vehicle_profile}・{auto_calibration_path}・{feedforward_path}'
    return {'steps': [dict(state='ready', title='選択パス', detail=detail, action='')]}
""")
        options = ['--vehicle-profile', '/other/車体 A.yaml', '--feedforward-path', '/other/ff.json',
                   '--auto-calibration-path', '/other/drive.yaml']
        result = self.invoke(*options, TEST_HOST='jetson')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('/other/車体 A.yaml・/other/drive.yaml・/other/ff.json', result.stdout)
        self.assertIn('車体 TF が実機に適用', result.stdout)
        notebook = self.invoke(*options)
        self.assertEqual(notebook.returncode, 2)
        self.assertIn('Jetson 専用', notebook.stderr)
        invalid = self.invoke('--vehicle-profile', 'relative.yaml', TEST_HOST='jetson')
        self.assertEqual(invalid.returncode, 2)
        self.assertIn('絶対パス', invalid.stderr)

    def test_foreign_container_does_not_publish_setup_state(self):
        result = self.invoke(ATD_RUNTIME_API='')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('[未確認]', result.stdout)
        self.assertNotIn('[完了]', result.stdout)
        wrong_host = self.invoke('--host', 'jetson', TEST_HOST='pc')
        self.assertNotEqual(wrong_host.returncode, 0)
        self.assertIn('そのホスト上で確認', wrong_host.stderr)
