import os
from pathlib import Path
import signal
import subprocess

import pytest


@pytest.fixture
def native_monitor(tmp_path):
    """Exercise the installed C++ component's executable in the test ROS domain."""
    processes = []

    def start(name, domain, **parameters):
        from ament_index_python.packages import get_package_prefix

        executable = Path(get_package_prefix('atd_control')) / 'lib/atd_control' / name
        log = (tmp_path / f'{name}.log').open('w+')
        command = [str(executable), '--ros-args']
        for name, value in parameters.items():
            command.extend(('-p', f'{name}:={value}'))
        try:
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       env={**os.environ, 'ROS_DOMAIN_ID': str(domain)})
        except Exception:
            log.close()
            raise
        processes.append((process, log))

    yield start

    for process, log in processes:
        try:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                result = process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                raise
            log.seek(0)
            assert result in (0, -signal.SIGINT), log.read()
        finally:
            log.close()


@pytest.fixture
def control_monitor(native_monitor):
    return lambda domain, **params: native_monitor('control_monitor', domain, **params)


@pytest.fixture
def speed_monitor(native_monitor):
    return lambda domain, **params: native_monitor('speed_monitor', domain, **params)
