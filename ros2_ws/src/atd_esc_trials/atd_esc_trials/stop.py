"""試験の wait_stopped ステップで使う停止根拠。"""
import os
import select
import subprocess
import sys
import termios
from pathlib import Path


class VisualStop:
    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def begin(self, _index):
        # 過去の手順中の先行入力で次の停止確認を通過させない。
        termios.tcflush(sys.stdin.fileno(), termios.TCIFLUSH)
        print('制動を維持しています。車両の停止を目視したら STOP を入力してください。', flush=True)

    def evidence(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            line = os.read(sys.stdin.fileno(), 4096)
            if not line:
                raise RuntimeError('停止確認用の端末が閉じられました')
            if line.strip() == b'STOP':
                return 'Jetson 端末で車両の停止を目視確認'
        return None


class UiVisualStop:
    def __init__(self, store, key):
        self.store, self.key = store, key
        self.index = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def begin(self, index):
        self.index = index

    def evidence(self):
        trial = self.store.status()['trial']
        if (trial and trial['id'] == self.key and trial['status'] == 'running'
                and trial['esc_state'] == 'wait_stopped' and trial.get('step_index') == self.index
                and trial.get('ui_stopped_step') == self.index):
            return 'Notebook の ESC 試験画面で車両の停止を目視確認'
        return None


class LocalizationStop:
    """ESC 試験から停止監視の C++ ノードの応答を読む。"""

    def __enter__(self):
        from ament_index_python.packages import get_package_prefix

        executable = Path(get_package_prefix('atd_esc_trials')) / 'lib/atd_esc_trials/stop_observer'
        self.process = subprocess.Popen(
            [str(executable)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, encoding='utf-8', start_new_session=True,
            env={**os.environ, 'RCUTILS_LOGGING_USE_STDOUT': '0'},
        )
        try:
            if self._reply(5.) != 'ready':
                raise RuntimeError('停止推定用の ROS ノードを開始できません')
        except BaseException:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        self.process.stdin.close()
        try:
            self.process.wait(timeout=.5)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        finally:
            self.process.stdout.close()

    def _reply(self, timeout):
        if not select.select([self.process.stdout], [], [], timeout)[0]:
            raise RuntimeError('停止推定用の ROS ノードが応答しません')
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError('停止推定用の ROS ノードが終了しました')
        return line.rstrip('\n')

    def _request(self, command):
        self.process.stdin.write(command + '\n')
        self.process.stdin.flush()
        return self._reply(.2)

    def begin(self, _index):
        self._request('begin')

    def evidence(self):
        return self._request('poll') or None
