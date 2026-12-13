"""Pico Rev6 の CDC0 を排他使用するJoy 手動走行と ESC 試験用の JPB1 通信。"""
import binascii
import fcntl
import math
import os
from pathlib import Path
import re
import select
import stat
import termios
import time
from time import time_ns
import tty


_STATUS_FIELDS = ('sequence', 'rx_steer_us', 'rx_throttle_us', 'rx_mode_us', 'servo_us',
                  'esc_us', 'vbec_mv', 'selector', 'active_path', 'fault_bits')
# S は 50ms 周期。指令 timeout (200ms) より先にホスト側でもセッションを失効させる。
_FRESH_S = .15
_MODE_UNKNOWN = 1 << 3  # Rev6, 操作権スイッチの中間位置


def _serial(tty_device):
    actual = tty_device.resolve(strict=True)
    interface = None
    for node in (actual, *actual.parents):
        if interface is None and (node / 'bInterfaceNumber').is_file():
            interface = (node / 'bInterfaceNumber').read_text().strip()
        if (node / 'idVendor').is_file():
            attrs = {name: (node / name).read_text().strip() for name in ('idVendor', 'idProduct', 'product', 'serial')}
            if (interface == '00' and attrs['idVendor'].lower() == 'cafe' and attrs['idProduct'] == '4002'
                    and attrs['product'] == 'JPBB Rev6 Pico' and re.fullmatch('[0-9a-fA-F]{16}', attrs['serial'])):
                return attrs['serial']
            break
    raise ValueError('選択したポートは JPBB Rev6 Pico の CDC0 (if00) ではありません')


def _devices(sysfs, dev):
    candidates = []
    for tty_dir in sorted(sysfs.glob('ttyACM*')):
        try:
            serial = _serial(tty_dir / 'device')
            if (dev / tty_dir.name).is_char_device():
                candidates.append((str(dev / tty_dir.name), serial))
        except (ValueError, OSError):
            continue
    return candidates


def discover_ports(sysfs=Path('/sys/class/tty'), dev=Path('/dev')):
    return [port for port, _ in _devices(sysfs, dev)]


def _identify(fd, sysfs=Path('/sys/dev/char')):
    device = os.fstat(fd)
    if not stat.S_ISCHR(device.st_mode):
        raise ValueError('Pico Rev6 の CDC0 tty を指定してください')
    return _serial(sysfs / f'{os.major(device.st_rdev)}:{os.minor(device.st_rdev)}' / 'device')


def _packet(payload):
    return payload + b',' + f'{binascii.crc_hqx(payload, 0xffff):04X}\r\n'.encode('ascii')


def _decode(line):
    payload, _, crc = line.rpartition(b',')
    if (not re.fullmatch(rb'[0-9A-Fa-f]{4}', crc)
            or binascii.crc_hqx(payload, 0xffff) != int(crc, 16)):
        raise RuntimeError('Pico 状態フレームの CRC が一致しません')
    parts = payload.split(b',')
    if (parts[:2] != [b'JPB1', b'S'] or len(parts) != 12
            or any(not re.fullmatch(rb'[0-9]{1,10}', p) for p in parts[2:])):
        raise RuntimeError('Pico から不正な JPB1 状態フレームを受け取りました')
    fields = dict(zip(_STATUS_FIELDS, map(int, parts[2:]), strict=True))
    if (fields['sequence'] > 0xffffffff or fields['fault_bits'] > 0xffffffff or fields['vbec_mv'] > 65535
            or fields['selector'] > 1 or fields['active_path'] > 3
            or any(not 1000 <= fields[k] <= 2000 for k in ('esc_us', 'servo_us'))):
        raise RuntimeError('Pico の状態値が範囲外です')
    return fields


class _ControlPort:
    """CDC0 の識別と排他、CRC・連番を検査する JPB1 transport。"""

    def __init__(self, port, serial=''):
        self.port = port
        self._wanted_serial = serial
        self.fd = None
        self.serial = None
        self._sequence = 0
        self._buffer = bytearray()
        self._sample = None
        self._received = 0.
        self._report_stamp_ns = 0
        self._sent = 0.
        self._verified = False
        self._short_write = False

    def _open_port(self):
        if self.fd is not None:
            raise RuntimeError('CDC0 は開かれています')
        wanted = self._wanted_serial
        port = self.port
        if not port:
            devices = [(p, s) for p, s in _devices(Path('/sys/class/tty'), Path('/dev'))
                       if not wanted or wanted.casefold() == s.casefold()]
            if len(devices) != 1:
                raise RuntimeError(f'対象の Pico Rev6 CDC0 は {len(devices)} 件です。接続または固有 ID を確認してください')
            port, wanted = devices[0]
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC)
        try:
            self.serial = _identify(self.fd)
            if wanted and wanted.casefold() != self.serial.casefold():
                raise ValueError('選択した CDC0 の Pico 固有 ID が一致しません')
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            self._verified = True
            tty.setraw(self.fd, termios.TCSANOW)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except BaseException:
            self._close_port()
            raise

    def _close_port(self):
        if self.fd is not None:
            try:
                if self._verified and hasattr(termios, 'TIOCNXCL'):
                    fcntl.ioctl(self.fd, termios.TIOCNXCL)
            except OSError:
                pass
            finally:
                os.close(self.fd)
                self.fd = None
                self._verified = False

    def _write(self, throttle, enabled, reverse=False, steering=0.):
        milli = round(throttle * 1000)
        negative = max(0, -milli)
        forward, reverse_milli, brake = max(0, milli), negative if reverse else 0, 0 if reverse else negative
        flags = 3 if enabled else 1
        payload = f'JPB1,C,{self._sequence},{round(steering * 1000)},{forward},{reverse_milli},{brake},{flags}'
        frame = _packet(payload.encode('ascii'))
        # 途中で途切れた前の指令を firmware の行パーサで破棄してから disable を送る。
        if self._short_write:
            frame = b'\x00\n' + frame
        if os.write(self.fd, frame) != len(frame):
            self._short_write = True
            raise RuntimeError('Pico に制御フレーム全体を書き込めませんでした')
        self._short_write = False
        self._sequence = (self._sequence + 1) & 0xffffffff
        self._sent = time.monotonic()

    def _samples(self, wait=0.):
        if not select.select([self.fd], [], [], wait)[0]:
            return
        chunk = os.read(self.fd, 4096)
        if not chunk:
            raise RuntimeError('Pico との通信が切断されました')
        received_ns = time_ns()
        self._buffer.extend(chunk)
        while b'\n' in self._buffer:
            line, _, rest = self._buffer.partition(b'\n')
            self._buffer = bytearray(rest)
            line = bytes(line).rstrip(b'\r')
            if line.startswith(b'STATUS mode=') and getattr(self, '_await_settings', False):
                self.esc_limits_us = _parse_limits(line)
                self._await_settings = False
                continue
            sample = _decode(line)
            if self._sample and sample['sequence'] != ((self._sample['sequence'] + 1) & 0xffffffff):
                raise RuntimeError('Pico の状態シーケンスが途切れました')
            self._sample = sample
            self._received = time.monotonic()
            self._report_stamp_ns = received_ns
            yield sample
        if len(self._buffer) > 511:
            raise RuntimeError('Pico 状態フレームが長すぎます')


def _parse_limits(line):
    # 旧 Rev6 の既定端点は、既知の STATUS 形式が省略なく返った場合のみ使用。
    prefix = (rb'STATUS mode=(?:AUTO|MANUAL) usb=[01] vbec_mv=[0-9]+ '
              rb'rc1=[0-9]+/[01] rc2=[0-9]+/[01] rc3=[0-9]+/[01] servo=[0-9]+ esc=[0-9]+')
    match = re.fullmatch(prefix + rb'(?:; AUTH_CH=([0-9]+); SERVO_NEUTRAL_US=([0-9]+);'
                         rb'(?: PWM_LIMITS=([0-9]+),([0-9]+),([0-9]+),([0-9]+);)?)?', line)
    if not match:
        raise RuntimeError('Pico の STATUS から PWM 端点を取得できません')
    if match[1] is not None and not (3 <= int(match[1]) <= 16 and 1000 <= int(match[2]) <= 2000):
        raise RuntimeError('Pico の操作権または中立設定が範囲外です')
    if match[3] is None:
        return 1000, 2000
    low, high, forward, brake = map(int, match.groups()[2:])
    if not (1000 <= low < 1500 < high <= 2000 and low < int(match[2]) < high
            and 1000 <= forward < 1500 < brake <= 2000):
        raise RuntimeError('Pico の PWM 端点が範囲外です')
    return forward, brake


def _host_selected(sample):
    # Rev6 は受信機未検出時も selector=1 を返す。この場合、操舵・スロットル・操作権の受信値はすべて 0。
    return (sample['selector'] == 1 and sample['fault_bits'] == 0
            and 1700 <= sample['rx_mode_us'] <= 2000
            and all(1000 <= sample[k] <= 2000 for k in ('rx_steer_us', 'rx_throttle_us')))


class Board(_ControlPort):
    """Jetson 上で一試験だけを実行する。異常・disable後の再armには新しいセッションが必要。"""

    def __init__(self, port):
        super().__init__(port)
        self._armed = False
        self._ended = False

    def __enter__(self):
        if self._ended:
            raise RuntimeError('この試験のポートは使用済みです')
        self._open_port()
        try:
            self._write(0, False)
            self._await_settings = True
            request = b'STATUS\r\n'
            if os.write(self.fd, request) != len(request):
                raise RuntimeError('Pico に端点確認を送信できません')
            self._wait_path(0)
            return self
        except BaseException as error:
            self.__exit__(type(error), error, None)
            raise

    def __exit__(self, *exc):
        try:
            if self._verified and self.fd is not None:
                if exc[0] is None and not self._ended:
                    self.command(0, False)
                elif exc[0] is not None:
                    self._abort()
        finally:
            self._ended = True
            self._close_port()

    def _receive(self, *, wait=0., expected_path=None):
        for sample in self._samples(wait):
            if not _host_selected(sample):
                raise RuntimeError('プロポが HOST を許可していないか、Pico が異常を報告しました')
            if expected_path is not None and sample['active_path'] != expected_path:
                raise RuntimeError('Pico の操作権が変化しました')
            if expected_path == 2 and sample['servo_us'] != 1500:
                raise RuntimeError('試験中にステアリングが中立から変化しました')

    def _wait_path(self, target):
        # S の seq は基板独自の連番。実際に選ばれた path と PWM を確認する。
        deadline = time.monotonic() + _FRESH_S
        while (remaining := deadline - time.monotonic()) > 0:
            self._receive(wait=remaining)
            if not self._await_settings and self._sample and self._sample['active_path'] == target:
                if self._sample['servo_us'] != 1500 or self._sample['esc_us'] != 1500:
                    raise RuntimeError('Pico の中立出力を確認できません')
                return
        raise RuntimeError('Pico の操作権と中立出力を時間内に確認できません')

    def _fresh(self):
        # プロセス停止中に溜まった状態で操作権を復活させないよう、読む前に経過時間を検査。
        if time.monotonic() - self._received >= _FRESH_S or (self._armed and time.monotonic() - self._sent >= _FRESH_S):
            raise RuntimeError('Pico の状態または試験指令が古くなりました')
        self._receive(expected_path=2 if self._armed else 0)

    def _abort(self):
        self._ended = True
        try:
            self._write(0, False)
        except (OSError, RuntimeError):
            pass

    def feedback(self):
        if self.fd is None or self._ended:
            raise RuntimeError('試験用ポートが有効ではありません')
        try:
            self._fresh()
            return dict(self._sample)
        except (OSError, RuntimeError):
            self._abort()
            raise

    def command(self, throttle, enabled, *, reverse=False):
        if self.fd is None or (self._ended and enabled):
            raise RuntimeError('試験セッションが失効しています')
        try:
            if (isinstance(throttle, bool) or not math.isfinite(throttle) or abs(throttle) > 1 or not isinstance(enabled, bool)
                    or not isinstance(reverse, bool) or (not enabled and throttle != 0) or (reverse and throttle > 0)):
                raise ValueError('ESC 試験の指令値が不正です')
            if enabled:
                self._fresh()
                if not self._armed and throttle != 0:
                    raise RuntimeError('最初の指令は中立で arm してください')
            self._write(throttle, enabled, reverse)
            if enabled and not self._armed:
                self._wait_path(2)
            elif not enabled and not self._ended:
                self._wait_path(0)
            self._armed = enabled
            self._ended = not enabled
        except (ValueError, TypeError, OSError, RuntimeError):
            self._abort()
            raise


class ManualBoard(_ControlPort):
    """Joy 用の非ブロッキング CDC0 接続。arm と運転指令を別の S フレームで照合する。"""

    def __init__(self, port='', serial=''):
        super().__init__(port, serial)
        self._phase = 'idle'

    def open(self):
        self._open_port()
        self._buffer.clear()
        self._sample = None
        self._phase = 'disarming'
        try:
            # CDC0 は最初の JPB1,C の後で S の定期配信を始める。
            self._write(0., False)
            self._received = self._sent
        except BaseException:
            self._close_port()
            raise

    def latest_report(self):
        """最新 S の受信時刻と値を返す。状態監視では追加の USB I/O を行わない。"""
        if self.fd is None or self._sample is None:
            return None
        return self._report_stamp_ns, dict(self._sample)

    def poll(self):
        if self.fd is None:
            raise RuntimeError('Pico CDC0 が開いていません')
        try:
            now = time.monotonic()
            requesting = self._phase in ('arming', 'active')
            if now - self._received >= _FRESH_S or (requesting and now - self._sent >= _FRESH_S):
                raise RuntimeError('Pico の状態または Joy の指令が古くなりました')
            lost_selection = False
            # S は 50 ms 周期。150 ms 分を超える滞留を今回の受信時刻で新鮮にしない。
            for count, sample in enumerate(self._samples(), 1):
                if count > 3:
                    raise RuntimeError('CDC0 に古い Pico 状態フレームが滞留しています')
                path = sample['active_path']
                host = _host_selected(sample) and path in (0, 2)
                sample['host_selected'] = host
                lost_selection |= not host
                if not host and self._phase in ('arming', 'active'):
                    channels = (sample['rx_mode_us'], sample['rx_steer_us'], sample['rx_throttle_us'])
                    if sample['fault_bits'] not in (0, _MODE_UNKNOWN) or not all(1000 <= v <= 2000 for v in channels):
                        raise RuntimeError('プロポの受信が無効か、Pico が異常を報告しました')
                    self.disarm()  # 通常の操作権切替では CDC0 の受信を続ける。
                if self._phase == 'active' and path != 2:
                    raise RuntimeError('Pico の HOST 経路が解除されました')
                if self._phase == 'arming' and path == 2:
                    if sample['servo_us'] != 1500 or sample['esc_us'] != 1500:
                        raise RuntimeError('Pico の arm 時に中立出力を確認できません')
                    self._phase = 'active'
                elif self._phase == 'disarming' and path != 2:
                    self._phase = 'idle'
            if self._sample is None:
                return None
            # 同じ read に RC → HOST が届いても、呼び手が一度操作権を解放できるようにする。
            return dict(self._sample, host_selected=self._sample['host_selected'] and not lost_selection)
        except (OSError, ValueError, RuntimeError):
            self.close()
            raise

    def arm(self):
        sample = self.poll()
        if sample and not sample['host_selected']:
            return False
        if (self._phase != 'idle' or not sample or sample['active_path'] != 0
                or sample['servo_us'] != 1500 or sample['esc_us'] != 1500):
            raise RuntimeError('操作権スイッチの HOST 許可と Pico の中立待機を確認してください')
        self._phase = 'arming'
        try:
            self._write(0., True)
            return True
        except (OSError, RuntimeError):
            self.close()
            raise

    def drive(self, steering, throttle):
        sample = self.poll()
        if sample and not sample['host_selected']:
            return False
        try:
            if self._phase != 'active':
                raise RuntimeError('Pico の中立 arm 確認を待っています')
            if any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 1
                   for v in (steering, throttle)):
                raise ValueError('Joy の操舵・スロットルは −1〜1 を指定してください')
            # 負側のパルスは制動と後退で共通。物理 ESC の中立を介した入力履歴で決まる。
            self._write(throttle, True, reverse=throttle < 0, steering=steering)
            return True
        except (OSError, RuntimeError, ValueError):
            self.close()
            raise

    def disarm(self):
        if self.fd is not None and self._phase in ('arming', 'active'):
            self._write(0., False)
            self._phase = 'disarming'

    def close(self):
        try:
            self.disarm()
        except (OSError, RuntimeError):
            pass  # USB 断時は Pico の USB / 指令 watchdog が HOST 経路を解除する。
        finally:
            self._close_port()
            self._phase = 'idle'
