"""ROS-independent observation cache and input-profile persistence."""
from __future__ import annotations

import copy
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import threading
import time

from atd_joy_tools import profile as profiles
from atd_teleop_tools import profile as teleop_profiles
from atd_rc_tools import profile as rc_profiles
from atd_vehicle_layout import profile as vehicle_profiles


class Cache:
    def __init__(self, fresh_s=2.5):
        self.fresh_s = fresh_s
        self.lock = threading.RLock()
        self.samples = {}
        self.pose_window = deque(maxlen=240)
        self.plan_window = deque(maxlen=120)
        self.button_sequence = 0
        self.button_presses = deque(maxlen=16)

    def put(self, key, value):
        with self.lock:
            now = time.monotonic()
            if key == 'planning':
                previous = self.samples.get(key)
                if (not value.get('valid') or not previous or any(previous[1].get(k) != value.get(k)
                        for k in ('line_revision', 'line', 'session_id', 'epoch', 'map_id', 'map_sha256', 'hdmap_sha256'))):
                    self.plan_window.clear()
                if value.get('valid') and value.get('line_revision'):
                    pose = value['vehicle_pose']
                    if self.plan_window and value['stamp'] < self.plan_window[-1][0]:
                        self.plan_window.clear()
                    if not self.plan_window or value['stamp'] > self.plan_window[-1][0]:
                        self.plan_window.append((value['stamp'], pose['x'], pose['y'], value['estimated_speed_mps'],
                                                 value['lateral_error_m'], value['target_speed_mps']))
            if key == 'localization':
                previous = self.samples.get(key)
                pose = value.get('pose')
                if (not pose or not previous or value.get('state') != 'tracking'
                        or any(previous[1].get(k) != value.get(k) for k in
                               ('session_id', 'epoch', 'map_id', 'map_sha256', 'hdmap_sha256'))
                        or not 0 <= value['stamp'] - previous[1]['stamp'] <= .25):
                    self.pose_window.clear()
                if pose and value.get('state') == 'tracking':
                    if not self.pose_window or self.pose_window[-1][0] != value['stamp']:
                        self.pose_window.append((value['stamp'], pose['x'], pose['y']))
            if key == 'raw':
                self._capture_button_presses(value, now)
            self.samples[key] = (now, copy.deepcopy(value))

    def _capture_button_presses(self, raw, now):
        previous = self.samples.get('raw')
        if previous is None or now - previous[0] > self.fresh_s or previous[1]['frame'] != raw['frame']:
            self.button_presses.clear()
            return
        old = previous[1]
        presses = [
            dict(source='button', code=code, direction=1, threshold=.5)
            for code, (before, after) in enumerate(zip(old['buttons'], raw['buttons']))
            if after and not before
        ]
        if not presses:
            # DualSense reports the directional pad as Linux ABS_HAT0X/Y.
            # Stick and trigger axes are calibrated separately.
            presses = [
                dict(source='axis', code=code, direction=direction, threshold=.5)
                for code in (16, 17)
                if code < min(len(old['axes']), len(raw['axes']))
                for direction in (-1, 1)
                if old['axes'][code] * direction < .5 <= raw['axes'][code] * direction
            ]
        if presses:
            self.button_sequence += 1
            self.button_presses.append(dict(sequence=self.button_sequence, bindings=presses))

    def invalidate(self, *keys):
        with self.lock:
            for key in keys:
                self.samples.pop(key, None)

    def get(self, key):
        with self.lock:
            found = self.samples.get(key)
            if found is None:
                return None
            received, value = found
            age = max(0.0, time.monotonic() - received)
            result = {**copy.deepcopy(value), 'age_s': age, 'stale': age > self.fresh_s}
            if key == 'planning' and self.plan_window:
                result['experiment_samples'] = list(self.plan_window)
            if key == 'localization' and self.pose_window:
                result['trail'] = list(self.pose_window)
            return result

    def input_status(self):
        with self.lock:
            raw, normalized, status = (self.get(k) for k in ('raw', 'normalized', 'status'))
            button_capture = dict(sequence=self.button_sequence, presses=list(self.button_presses))
        fresh = bool(status and not status['stale'])
        # Raw and status must describe the same physical device generation.
        generation_ok = bool(raw and status and raw.get('frame') == 'atd_joy_raw_' + str(status.get('generation')))
        return dict(raw=raw, normalized=normalized, status=status, button_capture=button_capture,
                    device_connected=bool(fresh and status.get('connected') and raw and not raw['stale'] and generation_ok),
                    ready=bool(fresh and status.get('ready') and generation_ok and raw and not raw['stale'] and normalized and not normalized['stale']),
                    configuring=status.get('configuring') if fresh else None,
                    availability={k: 'missing' if v is None else 'stale' if v['stale'] else 'fresh'
                                  for k, v in (('raw', raw), ('normalized', normalized), ('status', status))})

    def teleop_status(self):
        status = self.get('teleop_status')
        fresh = bool(status and not status['stale'])
        return {'status': status, 'ready': bool(fresh and status.get('ready')),
                'configuring': status.get('configuring') if fresh else None,
                'availability': {'status': 'missing' if status is None else 'fresh' if fresh else 'stale'}}

    def propo_status(self):
        """Keep source telemetry age separate from periodic node publications."""
        board, inputs = self.get('pico_status'), self.get('rc_status')
        valid_signal = False
        if board:
            board['connected'] = bool(not board['stale'] and board.get('connected') is True)
            telemetry = board.get('telemetry')
            if isinstance(telemetry, dict):
                age = telemetry.get('age_s')
                timeout = board.get('telemetry_timeout_s', .3)
                age_valid = type(age) in (int, float) and math.isfinite(age) and age >= 0
                timeout_valid = type(timeout) in (int, float) and math.isfinite(timeout) and .01 <= timeout <= 5
                telemetry['age_s'] = age + board['age_s'] if age_valid else None
                channels = telemetry.get('channels')
                shape_valid = isinstance(channels, list) and len(channels) == 16 and all(
                    type(v) is int and 0 <= v <= 2047 for v in channels)
                same_session = bool(board.get('instance_id') and telemetry.get('instance_id') == board['instance_id']
                                    and telemetry.get('serial') == board.get('serial'))
                telemetry['stale'] = bool(telemetry.get('stale') is not False or not age_valid
                    or not timeout_valid or telemetry['age_s'] > timeout or board['stale']
                    or not same_session or not shape_valid or board.get('streaming') is not True
                    or not board['connected'])
                flags = telemetry.get('sbus_flags')
                valid_signal = bool(not telemetry['stale'] and telemetry.get('rc_valid') is True
                    and telemetry.get('sbus_fresh') is True and type(flags) is int and not flags & 12)
                telemetry['rc_valid'] = valid_signal
            else:
                board['telemetry'] = None
            board['streaming'] = bool(board['connected'] and isinstance(board['telemetry'], dict)
                                      and not board['telemetry']['stale'])
        same_input = bool(inputs and board and inputs.get('input_instance_id')
            and inputs['input_instance_id'] == board.get('instance_id')
            and inputs.get('serial') == board.get('serial'))
        input_fresh = bool(inputs and not inputs['stale'])
        if inputs:
            source_age = inputs.get('input_age_s')
            if type(source_age) in (int, float) and math.isfinite(source_age) and source_age >= 0:
                inputs['input_age_s'] = source_age + inputs['age_s']
                limit = board.get('telemetry_timeout_s', .3) if board else .3
                input_fresh = input_fresh and type(limit) in (int, float) and math.isfinite(limit) \
                    and .01 <= limit <= 5 and inputs['input_age_s'] <= limit
            else:
                input_fresh = False
            inputs['ready'] = bool(input_fresh and same_input and valid_signal
                                    and inputs.get('ready') is True and inputs.get('profile_valid') is True
                                    and inputs.get('configuring') is False)
        return {'board': board, 'input': inputs,
                'ready': bool(inputs and inputs['ready']), 'rc_valid': valid_signal,
                'input_current': bool(input_fresh and same_input and valid_signal),
                'configuring': inputs.get('configuring') if inputs and not inputs['stale'] else None,
                'availability': {key: 'missing' if value is None else 'stale' if value['stale'] else 'fresh'
                                 for key, value in (('board', board), ('input', inputs))}}

    def vehicle_status(self):
        status = self.get('vehicle_layout_status')
        if status:
            source_age = status.get('source_age_s')
            valid_age = type(source_age) in (int, float) and math.isfinite(source_age) and source_age >= 0
            status['age_s'] = source_age + status['age_s'] if valid_age else None
            status['stale'] = bool(status['stale'] or not valid_age or status['age_s'] > self.fresh_s)
        fresh = bool(status and not status['stale'])
        return {'status': status, 'ready': bool(fresh and status.get('profile_valid') is True
                                               and status.get('tf_published') is True),
                'availability': {'status': 'missing' if status is None else 'fresh' if fresh else 'stale'}}

    def recording_status(self):
        """Observe manager reports without inventing recording/result booleans."""
        status = self.get('recording_status')
        if status:
            source_age = status.get('source_age_s')
            valid_age = type(source_age) in (int, float) and 0 <= source_age <= 1e12 and math.isfinite(source_age)
            status['age_s'] = source_age + status['age_s'] if valid_age else None
            status['stale'] = bool(status['stale'] or not valid_age or status['age_s'] > self.fresh_s)
        return {'status': status, 'freshness_s': self.fresh_s, 'availability': {
            'status': 'missing' if status is None else 'stale' if status['stale'] else 'fresh'}}


def revision(profile):
    return hashlib.sha256(json.dumps(profile, sort_keys=True, allow_nan=False).encode()).hexdigest()


class ProfileStore:
    def __init__(self, path):
        self.path = Path(path).expanduser()
        self.lock = threading.RLock()

    def read(self):
        with self.lock:
            saved = self.path.exists()
            value = profiles.load(self.path) if saved else profiles.default_profile()
            return {'profile': value, 'revision': revision(value), 'saved': saved,
                    'path': str(self.path), 'axes': list(profiles.AXES), 'buttons': list(profiles.BUTTONS)}

    def write(self, value, expected, state):
        with self.lock:
            status = state.get('status')
            if not status or status.get('stale') or status.get('configuring') is not True:
                raise ValueError('新鮮な Joy 設定モード状態が必要です。先に設定開始を実行してください')
            if Path(status.get('profile_path', '')).expanduser().resolve() != self.path.resolve():
                raise ValueError('Joy node と bridge の profile_path が一致しません')
            current = self.read()
            if expected != current['revision']:
                raise ValueError('入力配置が変更されています。再取得してください')
            profiles.save(self.path, value)
            return {**self.read(), 'applied': False, 'message': '保存しました。再読込と入力出力再開は個別に実行してください'}


class TeleopProfileStore:
    """Persist role bindings without treating a saved file as active settings."""
    def __init__(self, path):
        self.path = Path(path).expanduser()
        self.lock = threading.RLock()

    def matches_path(self, status):
        path = status.get('profile_path')
        return isinstance(path, str) and bool(path) and Path(path).expanduser().resolve() == self.path.resolve()

    def read(self, state=None):
        with self.lock:
            saved = self.path.exists()
            value = teleop_profiles.load(self.path) if saved else teleop_profiles.default_profile()
            status = (state or {}).get('status')
            applied = False
            if saved and status and not status.get('stale') and status.get('profile_valid') is True and self.matches_path(status):
                try:
                    applied = teleop_profiles.validate(status.get('profile')) == value
                except (ValueError, TypeError):
                    pass
            return {'profile': value, 'revision': revision(value), 'saved': saved,
                    'path': str(self.path), 'axes': list(teleop_profiles.AXES),
                    'buttons': list(teleop_profiles.BUTTONS), 'applied': applied}

    def require_configuring(self, state):
        status = state.get('status')
        if not status or status.get('stale') or status.get('configuring') is not True:
            raise ValueError('新鮮な操作割り当ての設定モード状態が必要です。先に設定開始を実行してください')
        if not self.matches_path(status):
            raise ValueError('Teleop node と bridge の profile_path が一致しません')

    def write(self, value, expected, state):
        with self.lock:
            self.require_configuring(state)
            if expected != self.read()['revision']:
                raise ValueError('操作割り当てが変更されています。再取得してください')
            teleop_profiles.save(self.path, value)
            return {**self.read(state), 'applied': False,
                    'message': '保存しました。再読込と操作出力の再開は個別に実行してください'}


class VehicleProfileStore:
    """Persist layout without changing already-published static transforms."""
    def __init__(self, path):
        self.path = Path(path).expanduser()
        self.lock = threading.RLock()

    def read(self, state=None):
        with self.lock:
            saved = self.path.exists()
            value = vehicle_profiles.load(self.path) if saved else vehicle_profiles.default_profile()
            status = (state or {}).get('status')
            active = None
            if status:
                try:
                    active = vehicle_profiles.validate(status.get('active_profile'))
                except (ValueError, TypeError):
                    pass
            path = status.get('profile_path') if status else None
            matching_path = isinstance(path, str) and bool(path) and Path(path).expanduser().resolve() == self.path.resolve()
            applied = bool(saved and status and not status.get('stale') and status.get('profile_valid') is True
                           and status.get('tf_published') is True and matching_path and active == value)
            camera_tf = (applied and value['camera']['enabled'] and isinstance(status.get('published_frames'), list)
                         and vehicle_profiles.FRAMES['camera'] in status['published_frames'])
            return {'profile': value, 'revision': revision(value), 'saved': saved, 'path': str(self.path),
                    'camera_tf_instance': status.get('instance_id') if camera_tf else None,
                    'applied': applied, 'pending_restart': bool(saved and not applied), 'active_profile': active,
                    'frames': dict(vehicle_profiles.FRAMES), 'dimension_fields': list(vehicle_profiles.DIMENSIONS),
                    'sources': list(vehicle_profiles.SOURCES),
                    'cad_reference': copy.deepcopy(vehicle_profiles.CAD_REFERENCE)}

    def save_floor_correction(self, body, state):
        """測定時と同じ静的 TF が有効な場合だけ、床から求まる3値を更新する。"""
        with self.lock:
            current = self.read(state)
            node = current['camera_tf_instance']
            if not node or body.get('camera_tf_instance') != node:
                raise ValueError('カメラ TF を確認できないか、起動状態が変わりました。適用状態を確認して再測定してください')
            patch = body['floor_correction']
            if (not isinstance(patch, dict) or set(patch) != {'z', 'roll', 'pitch'}
                    or set(body) != {'floor_correction', 'camera_tf_instance', 'revision', 'instance_id'}):
                raise ValueError('床面補正には Z・ロール・ピッチだけを指定してください')
            profile = current['profile']
            camera = profile['camera']
            camera['translation_m']['z'] = patch['z']
            camera['rotation_rpy_rad'].update(roll=patch['roll'], pitch=patch['pitch'])
            return self.write(profile, body.get('revision'), state)

    def write(self, value, expected, state=None):
        with self.lock:
            if expected != self.read()['revision']:
                raise ValueError('車両配置が変更されています。再取得してください')
            vehicle_profiles.save(self.path, value)
            return {**self.read(state), 'message': '保存しました。静的TFへの反映には車両配置nodeの再起動が必要です'}


class PropoProfileStore:
    """Persist Jetson roles and reserve the Pico authority channel."""
    def __init__(self, path):
        self.path = Path(path).expanduser()
        self.lock = threading.RLock()

    def matches_path(self, status):
        path = status.get('profile_path')
        return isinstance(path, str) and bool(path) and Path(path).expanduser().resolve() == self.path.resolve()

    @staticmethod
    def authority_channel(state):
        board = (state or {}).get('board') or {}
        channel = board.get('authority_channel')
        if board.get('connected') and type(channel) is int and 3 <= channel <= 16:
            return channel
        inputs = (state or {}).get('input') or {}
        channel = inputs.get('authority_channel')
        if not inputs.get('stale') and type(channel) is int and 3 <= channel <= 16:
            return channel
        return rc_profiles.FIXED_ROLES['authority']

    def read(self, state=None):
        with self.lock:
            saved = self.path.exists()
            value = rc_profiles.load(self.path) if saved else rc_profiles.default_profile()
            status = (state or {}).get('input')
            applied = False
            if saved and status and not status.get('stale') and status.get('profile_valid') is True and self.matches_path(status):
                try:
                    applied = rc_profiles.validate(status.get('profile')) == value
                except (ValueError, TypeError):
                    pass
            authority = self.authority_channel(state)
            applied = applied and all(role['channel'] != authority for role in value['roles'].values())
            return {'profile': value, 'revision': revision(value), 'saved': saved, 'path': str(self.path),
                    'roles': list(rc_profiles.ROLES), 'channels': [ch for ch in rc_profiles.CHANNELS if ch != authority],
                    'fixed_roles': dict(rc_profiles.FIXED_ROLES, authority=authority), 'applied': applied}

    def require_configuring(self, state):
        status = state.get('input')
        if not status or status.get('stale') or status.get('configuring') is not True:
            raise ValueError('新鮮なプロポ役割の設定モード状態が必要です。先に設定開始を実行してください')
        if not self.matches_path(status):
            raise ValueError('プロポ node と bridge の profile_path が一致しません')

    def write(self, value, expected, state):
        with self.lock:
            self.require_configuring(state)
            if expected != self.read()['revision']:
                raise ValueError('プロポの役割が変更されています。再取得してください')
            value = rc_profiles.validate(value)
            authority = self.authority_channel(state)
            if any(role['channel'] == authority for role in value['roles'].values()):
                raise ValueError(f'CH{authority} は Pico の操作権に使用されています')
            rc_profiles.save(self.path, value)
            return {**self.read(state), 'applied': False,
                    'message': '保存しました。再読込とイベント出力再開は別々に実行してください'}


def validate_range(value, descriptor):
    """Validate numeric ROS descriptor ranges before an atomic service request."""
    for key, integral in (('integer_range', True), ('floating_point_range', False)):
        ranges = descriptor.get(key, [])
        if not ranges:
            continue
        if isinstance(value, bool) or (type(value) is not int if integral else type(value) not in (int, float)):
            raise ValueError('パラメータの数値型が一致しません')
        match = False
        for item in ranges:
            low, high, step = item['from_value'], item['to_value'], item['step']
            if low <= value <= high and (not step or abs((value-low)/step - round((value-low)/step)) < 1e-7):
                match = True
        if not match:
            raise ValueError('パラメータの範囲または step に一致しません')


def prepare_parameter_value(value, descriptor):
    """Convert JSON numbers and arrays to the input expected by the declared ROS type."""
    if descriptor['type'] == 5:
        if not isinstance(value, list) or any(type(v) is not int or not 0 <= v <= 255 for v in value):
            raise ValueError('byte 配列は 0〜255 の整数で指定してください')
        return [bytes([v]) for v in value]
    if descriptor['type'] == 7 and (not isinstance(value, list) or
            any(type(v) is not int or not -(2**63) <= v < 2**63 for v in value)):
        raise ValueError('整数配列は int64 の範囲で指定してください')
    if descriptor['type'] == 3 and type(value) is int:
        value = float(value)
    if descriptor['type'] == 8 and isinstance(value, list) and all(type(v) in (int, float) for v in value):
        value = [float(v) for v in value]
    numbers = value if isinstance(value, list) else [value]
    if any(type(v) in (int, float) and not math.isfinite(v) for v in numbers):
        raise ValueError('有限値を指定してください')
    if descriptor['type'] in (2, 3):
        validate_range(value, descriptor)
    return value
