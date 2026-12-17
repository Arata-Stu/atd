"""HTTP adapters for the Jetson (via SSH) and Notebook Gazebo bridges."""
from __future__ import annotations

import atexit
import http.client
import json
import re
import shlex
import socket
import subprocess
import threading
import time
import uuid


class BridgeUnavailable(RuntimeError):
    pass


def gazebo_request(path: str, method: str, body: dict | None = None) -> dict:
    if (method, path) not in {('GET', '/live/status'), ('GET', '/live/monitoring/status'), ('POST', '/live/parameters')}:
        raise BridgeUnavailable('Gazebo に対応していない操作です')
    nonce = uuid.uuid4().hex
    # Fixed loopback socket: no SSH, proxy, redirects or browser-supplied address.
    bridge = http.client.HTTPConnection('127.0.0.1', 8791, timeout=7)
    try:
        bridge.request(method, path, body=json.dumps(body).encode() if body is not None else None,
                       headers={'Content-Type': 'application/json', 'X-ATD-Request': nonce})
        response = bridge.getresponse()
        raw = response.read(2097153)
        if len(raw) > 2097152:
            raise BridgeUnavailable('Gazebo bridge の応答が大きすぎます')
        return bridge_response(raw, nonce, 'Gazebo', environment='gazebo')
    except (OSError, http.client.HTTPException) as exc:
        raise BridgeUnavailable('Gazebo bridge に接続できません。Notebook で atd gazebo closed-loop --web を起動してください') from exc
    finally:
        bridge.close()


# The remote host needs only the Python standard library, not this repository.
REMOTE = r'''
import json, sys, urllib.request, urllib.error
request = json.load(sys.stdin)
port = request['port']
if type(port) is not int or not 1024 <= port <= 65535:
    raise ValueError('Invalid bridge port')
path = request['path']
allowed = {
    '/setup/progress': ('GET',),
    '/live/line': ('POST',),
    '/live/ftg-tuning': ('POST',),
    '/live/status': ('GET',), '/live/parameters': ('POST',), '/live/speed-table': ('PUT',),
    '/input/status': ('GET',), '/input/profile': ('GET', 'PUT'),
    '/input/reload': ('POST',), '/input/configure': ('POST',),
    '/teleop/status': ('GET',), '/teleop/profile': ('GET', 'PUT'),
    '/teleop/reload': ('POST',), '/teleop/configure': ('POST',),
    '/propo/status': ('GET',), '/propo/profile': ('GET', 'PUT'),
    '/propo/calibration': ('POST',),
    '/propo/reload': ('POST',), '/propo/configure': ('POST',),
    '/vehicle/status': ('GET',), '/vehicle/profile': ('GET', 'PUT'),
    '/vehicle/rpm-calibration': ('GET', 'POST'),
    '/vehicle/drive-files': ('GET', 'POST'),
    '/vehicle/auto-calibration-input': ('GET',),
    '/recording/status': ('GET',),
    '/esc/status': ('GET',), '/esc/prepare': ('POST',), '/esc/cancel': ('POST',),
    '/esc/request-start': ('POST',), '/esc/confirm-stopped': ('POST',), '/esc/calibration-check': ('POST',),
}
if path not in allowed or request['method'] not in allowed[path]:
    raise ValueError('Unsupported bridge operation')
data = json.dumps(request.get('body', {})).encode() if request['method'] != 'GET' else None
req = urllib.request.Request('http://127.0.0.1:%d%s' % (port, path), data=data,
    method=request['method'], headers={'Content-Type':'application/json', 'X-ATD-Request':request['nonce']})
try:
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(req, timeout=7) as response:
        result = response.read(2097153)
except urllib.error.HTTPError as error:
    result = error.read(2097153)
if len(result) > 2097152:
    raise ValueError('Bridge response too large')
sys.stdout.write(result.decode())
'''


# 起動時に指定した状態 GET だけを許可する。毎回異なる nonce で新たに読む。
STATUS_READER = r'''
import http.client, json, sys
port = int(sys.argv[1])
path = sys.argv[2]
if path not in ('/camera/calibration', '/camera/gyro', '/propo/status', '/live/monitoring/status', '/live/status'):
    raise ValueError('Invalid status path')
for line in sys.stdin:
    nonce = line.strip()
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=3)
    try:
        conn.request('GET', path, headers={'X-ATD-Request': nonce})
        data = conn.getresponse().read(2097153)
        if len(data) > 2097152:
            raise ValueError('Bridge response too large')
        print(json.dumps(json.loads(data), ensure_ascii=False, separators=(',', ':')), flush=True)
    finally:
        conn.close()
'''


class _StatusSession:
    """監視中だけ SSH と Jetson の Python を再利用し、応答や設定変更はキャッシュしない。"""

    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self.process = None
        self.timer = None

    def _close(self):
        if self.timer:
            self.timer.cancel()
            self.timer = None
        if self.process is not None:
            self.reader.close()
            self.channel.close()
            try:
                self.process.wait(timeout=.3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process = None

    def close(self):
        with self.lock:
            self._close()

    def _expire(self):
        with self.lock:
            if self.timer is not threading.current_thread():
                return
            remaining = self.deadline - time.monotonic()
            if remaining <= 0:
                self._close()
            else:
                self._schedule(remaining)

    def _schedule(self, seconds):
        self.timer = threading.Timer(seconds, self._expire)
        self.timer.daemon = True
        self.timer.start()

    def read(self, command, port, nonce):
        target = (*command, 'python3 -u -c ' + shlex.quote(STATUS_READER) + ' ' + str(port) + ' ' + shlex.quote(self.path))
        with self.lock:
            try:
                if self.process is None or self.process.poll() is not None or self.target != target:
                    self._close()
                    channel, peer = socket.socketpair()
                    try:
                        with peer:
                            self.process = subprocess.Popen(target, stdin=peer, stdout=peer)
                    except OSError:
                        channel.close()
                        raise
                    self.target = target
                    self.channel = channel
                    self.reader = channel.makefile('rb')
                    channel.settimeout(7)
                self.channel.sendall((nonce + '\n').encode())
                raw = self.reader.readline(2097153)
                if not raw.endswith(b'\n'):
                    raise BridgeUnavailable('状態監視の SSH 接続が切れたか、応答が大きすぎます')
                result = bridge_response(raw, nonce, 'Jetson', environment='jetson')
                self.channel.settimeout(3)
                self.deadline = time.monotonic() + 15
                if self.timer is None:
                    self._schedule(15)
                return result
            except (OSError, BridgeUnavailable) as exc:
                self._close()
                if isinstance(exc, BridgeUnavailable):
                    raise
                raise BridgeUnavailable('状態監視の SSH 接続を確認してください') from exc


_propo = _StatusSession('/propo/status')
_monitoring = _StatusSession('/live/monitoring/status')
_live = _StatusSession('/live/status')
_camera = _StatusSession('/camera/calibration')
_gyro = _StatusSession('/camera/gyro')
atexit.register(_gyro.close)
atexit.register(_camera.close)
atexit.register(_live.close)
atexit.register(_propo.close)
atexit.register(_monitoring.close)


def request(connection: dict, path: str, method: str = 'GET', body: dict | None = None) -> dict:
    host, user = connection.get('host', ''), connection.get('user', '')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.-]{0,252}', str(host)):
        raise BridgeUnavailable('Jetson の SSH 接続先を設定してください')
    if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_-]{0,63}', str(user)):
        raise BridgeUnavailable('Jetson の SSH ユーザーを設定してください')
    port, bridge_port = connection.get('port', 22), connection.get('bridge_port', 8790)
    if type(port) is not int or not 1 <= port <= 65535:
        raise BridgeUnavailable('SSH port が不正です')
    if type(bridge_port) is not int or not 1024 <= bridge_port <= 65535:
        raise BridgeUnavailable('Bridge port が不正です')
    nonce = uuid.uuid4().hex
    command = ['ssh', '-T']
    if path in ('/live/status', '/live/monitoring/status', '/camera/gyro'):
        # 速度・PWM 履歴の JSON は同じフィールドが多く、Wi-Fi の転送量を抑えられる。
        command.append('-C')
    command.extend(['-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
                    '-o', 'ConnectTimeout=5', '-o', 'ServerAliveInterval=5',
                    '-o', 'ServerAliveCountMax=1', '-p', str(port), f'{user}@{host}'])
    if path == '/live/status' and method == 'GET' and body is None:
        return _live.read(command, bridge_port, nonce)
    if path == '/camera/calibration' and method == 'GET' and body is None:
        return _camera.read(command, bridge_port, nonce)
    if path == '/camera/gyro' and method == 'GET' and body is None:
        return _gyro.read(command, bridge_port, nonce)
    if path == '/propo/status' and method == 'GET' and body is None:
        return _propo.read(command, bridge_port, nonce)
    if path == '/live/monitoring/status' and method == 'GET' and body is None:
        return _monitoring.read(command, bridge_port, nonce)
    command.append('python3 -c ' + shlex.quote(REMOTE))
    try:
        result = subprocess.run(command, input=json.dumps(dict(port=bridge_port, path=path,
            method=method, body=body or {}, nonce=nonce)), capture_output=True, text=True, timeout=14)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise BridgeUnavailable('Jetson bridge に接続できません。操作は自動再送しません') from exc
    if result.returncode:
        raise BridgeUnavailable('SSH / Jetson bridge 接続失敗: ' + result.stderr[-600:])
    return bridge_response(result.stdout, nonce, 'Jetson')


def bridge_response(raw: str | bytes, nonce: str, label: str, *, environment: str | None = None) -> dict:
    try:
        value = json.loads(raw)
        identity = value['identity']
        if (not isinstance(identity, dict) or identity.get('schema') != 'atd.web_bridge.v1'
                or not identity.get('instance_id') or value.get('request_id') != nonce
                or (environment is not None and identity.get('environment') != environment)):
            raise ValueError('identity mismatch')
    except (ValueError, KeyError, TypeError) as exc:
        raise BridgeUnavailable(f'{label} bridge の応答・識別情報が一致しません') from exc
    if value.get('error'):
        raise BridgeUnavailable(value['error'])
    if not isinstance(value.get('data'), dict):
        raise BridgeUnavailable(f'{label} bridge の応答データが不正です')
    return {**value['data'], 'identity': identity, 'connected': True}
