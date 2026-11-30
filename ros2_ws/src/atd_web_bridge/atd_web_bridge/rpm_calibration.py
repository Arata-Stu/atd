"""Capture fresh Pico counter samples without issuing any vehicle commands."""
from pathlib import Path
from uuid import uuid4

from atd_localization.rpm_calibration import (
    COUNTER_MODULUS, RPM_CALIBRATION_PATH, load_calibration, save_calibration,
)


class RpmCalibration:
    # Called under the bridge's operation lock.
    def __init__(self, path=RPM_CALIBRATION_PATH):
        self.path = Path(path)
        self.measurement = None
        self.start_sample = None

    def status(self, board=None, expected_gid=None):
        current = None
        try:
            serial, session, _, edges = self.sample(board, expected_gid)
        except ValueError:
            pass
        else:
            seen = board['telemetry'].get('rpm_seen')
            same_session = (serial, session, expected_gid) == self.start_sample[:3] if self.start_sample else None
            current = dict(pico_serial=serial, edges=edges, rpm_seen=seen if type(seen) is bool else None,
                           same_session=same_session)
        return dict(saved=load_calibration(self.path), measurement=self.measurement, path=str(self.path), current=current)

    def operate(self, body, board, expected_gid):
        action = body.get('action')
        if action == 'start':
            serial, session, stamp, edges = self.sample(board, expected_gid)
            self.start_sample = (serial, session, expected_gid, stamp)
            self.measurement = dict(id=uuid4().hex, pico_serial=serial, start_edges=edges,
                                    end_edges=None, pulses=None)
        elif self.measurement is None or body.get('measurement_id') != self.measurement['id']:
            raise ValueError('測定が変わりました。校正画面を再取得してください')
        elif action == 'finish':
            if self.measurement['end_edges'] is not None:
                return self.status(board, expected_gid)
            serial, session, stamp, edges = self.sample(board, expected_gid)
            if (serial, session, expected_gid) != self.start_sample[:3] or stamp <= self.start_sample[3]:
                raise ValueError('開始時と同じ Pico 接続の新しいデータが必要です。再接続した場合は開始から測り直してください')
            pulses = (edges - self.measurement['start_edges']) % COUNTER_MODULUS
            if pulses == 0:
                raise ValueError(f'新しい Pico データは受信していますが、RPM カウントが {edges} から増えていません。'
                                 'モーター駆動中にセンサー入力が増えるか確認してください')
            self.measurement = dict(self.measurement, end_edges=edges, pulses=pulses)
        elif action == 'save':
            if self.measurement['pulses'] is None:
                raise ValueError('終了カウントを取得してください')
            save_calibration(self.path, self.measurement['pico_serial'],
                             self.measurement['pulses'], body.get('distance_m'))
        else:
            raise ValueError('RPM 校正の操作が不正です')
        return self.status(board, expected_gid)

    @staticmethod
    def sample(board, expected_gid):
        reading = (board or {}).get('telemetry') or {}
        serial, session = reading.get('serial'), reading.get('instance_id')
        stamp, edges = reading.get('board_us'), reading.get('rpm_edges')
        if (not expected_gid or not board or board.get('publisher_gid') != expected_gid
                or not board.get('streaming') or reading.get('stale') is not False
                or not isinstance(serial, str) or not serial or not isinstance(session, str) or not session
                or type(stamp) is not int or stamp < 0
                or type(edges) is not int or not 0 <= edges < COUNTER_MODULUS):
            raise ValueError('Pico の新しい RPM テレメトリが必要です。Jetson で atd bringup input を確認してください')
        return serial, session, stamp, edges
