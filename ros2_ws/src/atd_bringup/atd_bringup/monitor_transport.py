"""Fast DDS の経路診断と ROS 2 の UST 記録。センサー本体は購読しない。"""

import atexit
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET


_STATISTICS_XML = Path('/opt/atd/transport/statistics.xml')
_COUNTERS = ('RTPS_SENT_TOPIC', 'RTPS_LOST_TOPIC', 'HISTORY_LATENCY_TOPIC',
             'DATA_COUNT_TOPIC', 'RESENT_DATAS_TOPIC')
_FRAME_LIMIT = 16 * 1024 * 1024


def _local_profile() -> bool:
    """探索の前提が失われたら CLI を起動しない。上流は SUBNET で multicast peer を足す。"""
    if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'SYSTEM_DEFAULT':
        return False
    try:
        profile = ET.parse(os.environ['FASTDDS_DEFAULT_PROFILES_FILE'])
    except (KeyError, OSError, ET.ParseError, ValueError):
        return False
    participant = profile.find('./{*}profiles/{*}participant[@is_default_profile="true"]')
    if participant is None or participant.findtext('./{*}rtps/{*}useBuiltinTransports') != 'false':
        return False
    addresses = profile.findall('.//{*}address')
    return bool(addresses) and all(a.text == '127.0.0.1' for a in addresses)


def _stats_profile(base: Path) -> str:
    """ATD の transport / participant を残し、指定した統計 Writer の QoS だけを加える。"""
    original = base.read_text(encoding='utf-8')
    profiles = ET.fromstring(original).find('{*}profiles')
    if profiles is None or original.count('</profiles>') != 1:
        raise ValueError('ATD DDS profile の形式が不明です')
    writers = ET.parse(_STATISTICS_XML).findall('./{*}profiles/{*}data_writer')
    fragments = []
    for name in _COUNTERS:
        writer = next(w for w in writers if w.get('profile_name') == name)
        if any(w.get('profile_name') == name for w in profiles):
            raise ValueError('統計 Writer が重複しています')
        # 上流の名前空間は ATD と異なる。Fast DDS のタグ名は接頭辞なしに保つ。
        for tag in writer.iter():
            tag.tag = tag.tag.split('}')[-1]
        fragments.append(ET.tostring(writer, encoding='unicode'))
    merged = original.replace('</profiles>', ''.join(fragments) + '</profiles>')
    ET.fromstring(merged)
    with tempfile.NamedTemporaryFile('w', encoding='utf-8', prefix='atd-fastdds-',
                                     suffix='.xml', delete=False) as profile:
        atexit.register(Path(profile.name).unlink, missing_ok=True)
        profile.write(merged)
        return profile.name


def launch_environment(mode: str) -> dict[str, str]:
    """全 Participant の生成前に launch プロセスで一度だけ呼ぶ。"""
    if mode != 'diagnostic':
        return {'FASTDDS_STATISTICS': ''}
    # The monitor removes FASTDDS_STATISTICS before creating its own participant.
    disabled = {'FASTDDS_STATISTICS': '', 'ATD_MONITORING_DDS_STATS': '0'}
    if not shutil.which('transport_viz'):
        return disabled
    try:
        base = Path(os.environ.get('FASTDDS_DEFAULT_PROFILES_FILE', '/etc/atd/fastdds.xml'))
        profile = _stats_profile(base)
    except (ET.ParseError, OSError, ValueError, StopIteration) as exc:
        return {**disabled, 'ATD_MONITORING_ERROR': f'DDS 統計用 XML を準備できません ({exc})'}
    return {'FASTDDS_DEFAULT_PROFILES_FILE': profile, 'ATD_MONITORING_DDS_STATS': '1',
            'FASTDDS_STATISTICS': ';'.join(_COUNTERS)}


def _number(value):
    return value if type(value) in (int, float) and math.isfinite(value) and value >= 0 else None


def _edge(topic, pair):
    measured = pair['measured']
    reasons = pair['reasons']
    warnings = pair['warnings']
    transport = pair['transport']
    evidence = 'Predicted'
    notes = []
    if 'intra-process' in reasons:
        # 同一プロセスでも rclcpp 経由の実配信は DDS からは確認できない。
        transport = 'DDS IPC'
        notes.append('同一プロセス。rclcpp 内の配信は判別不可')
    elif transport == 'DATA_SHARING':
        if any(code.startswith('datasharing-confirmed-') for code in reasons):
            evidence = 'Measured'
    elif transport == 'NONE':
        evidence = 'Unknown'
    elif measured.get('transports') and measured.get('packets', 0) > 0:
        # RTPS counters are per participant and destination, not per topic.
        transport = ' / '.join(measured['transports'])
        evidence = 'Measured'
        notes.append('参加者・宛先単位のパケット統計')
    latency = _number((measured.get('latency_s') or {}).get('mean'))
    reliability = measured.get('reliability') or {}
    return {
        'topic': topic,
        'publisher': pair['writer_node'] or pair['writer_guid'],
        'subscriber': pair['reader_node'] or pair['reader_guid'],
        'transport': transport, 'evidence': evidence,
        'latency_ms': latency * 1000 if latency is not None else None,
        'hz': _number(measured.get('delivered_per_s')),
        'hz_lower_bound': bool(measured.get('delivered_per_s_lower_bound')),
        'lost_packets': _number(reliability.get('lost_packets')),
        'resent_datas': _number(reliability.get('resent_datas')),
        'reason': ' / '.join(notes + warnings + reasons),
    }


def parse_document(doc: dict) -> dict:
    """transport_viz v3.0.0 が --watch --json で出力する schema 1 の一行。"""
    if doc['schema_version'] != 1:
        raise ValueError('未対応の transport_viz schema')
    diagnostics = []
    if doc.get('discovery', {}).get('complete') is False:
        diagnostics.append('DDS の探索が完了していません')
    if doc.get('stats', {}).get('samples_lost'):
        diagnostics.append('DDS 統計に欠損あり。受信周波数は過小評価の可能性があります')
    edges = []
    for topic in doc['topics']:
        if not topic['is_ros_topic'] or topic['topic'].startswith('/atd/monitoring/'):
            continue
        for pair in topic['pairs']:
            if len(edges) >= 256:
                diagnostics.append('DDS 経路を先頭 256 件に制限しています')
                return {'edges': edges, 'diagnostics': diagnostics}
            edges.append(_edge(topic['topic'], pair))
    return {'edges': edges, 'diagnostics': diagnostics}


class TransportMonitor:
    """CLI の読み取りは別スレッド。集計周期には確定済みの最新フレームだけを返す。"""

    def __init__(self, mode: str, directory: Path):
        self.mode = mode
        self.directory = directory
        self._process = None
        self._thread = None
        self._session = None
        self._notes = []
        self._frame = (0., {'edges': [], 'diagnostics': []})

    def start(self):
        if self.mode == 'trace':
            self._start_trace()
        if self.mode != 'diagnostic' and not (
                self.mode in ('light', 'trace') and os.getenv('ATD_MONITORING_DISCOVERY') == '1'):
            return
        binary = shutil.which('transport_viz')
        if not binary:
            self._notes.append('transport_viz 未導入。通信診断対応イメージに再ビルドしてください')
            return
        if not _local_profile():
            self._notes.append('ATD の loopback 限定 DDS 設定を確認できず、通信経路の探索を省略しました')
            return
        args = [binary, '--watch', '--json', '--interval', '2' if self.mode == 'diagnostic' else '10']
        if self.mode == 'diagnostic':
            if os.getenv('ATD_MONITORING_DDS_STATS') == '1':
                args.append('--stats')
            else:
                self._notes.append(os.getenv('ATD_MONITORING_ERROR') or 'DDS 統計は無効。経路推定のみ')
        try:
            with (self.directory / 'transport.log').open('ab') as log:
                self._process = subprocess.Popen(
                    args, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=log,
                    env={k: v for k, v in os.environ.items() if k != 'FASTDDS_STATISTICS'})
        except OSError as exc:
            self._notes.append(f'transport_viz を起動できません ({exc})')
            return
        self._thread = threading.Thread(target=self._read, name='transport-viz', daemon=True)
        self._thread.start()

    def _read(self):
        with self._process.stdout as stream:
            for raw in iter(lambda: stream.readline(_FRAME_LIMIT), b''):
                if not raw.endswith(b'\n'):
                    while raw and not raw.endswith(b'\n'):
                        raw = stream.readline(_FRAME_LIMIT)
                    frame = {'edges': [], 'diagnostics': ['DDS 診断フレームが大きすぎるか不完全です']}
                else:
                    try:
                        frame = parse_document(json.loads(raw))
                    except (AttributeError, TypeError, KeyError, ValueError, OverflowError, RecursionError):
                        frame = {'edges': [], 'diagnostics': ['transport_viz の出力を解析できません']}
                self._frame = (time.monotonic(), frame)

    def snapshot(self) -> dict:
        at, frame = self._frame
        if self._process is not None:
            if self._process.poll() is not None or not self._thread.is_alive():
                frame = {'edges': [], 'diagnostics': ['transport_viz が終了しました。transport.log を確認してください']}
            elif not at or time.monotonic() - at > (8 if self.mode == 'diagnostic' else 25):
                frame = {'edges': [], 'diagnostics': ['DDS 診断の更新を待っています']}
        return {'edges': frame['edges'], 'diagnostics': self._notes + frame['diagnostics']}

    @staticmethod
    def _lttng(*args):
        subprocess.run(['lttng', *args], check=True, stdin=subprocess.DEVNULL,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=3)

    def _start_trace(self):
        name = 'atd-' + uuid.uuid4().hex
        try:
            self._lttng('create', name, '--output', str(self.directory / 'trace'))
            self._session = name
            common = ('--userspace', '--session', name)
            self._lttng('enable-channel', *common, '--subbuf-size=256K', '--num-subbuf=2',
                        '--tracefile-size=4M', '--tracefile-count=4', 'atd')
            self._lttng('add-context', *common, '--channel=atd', '--type=vpid',
                        '--type=vtid', '--type=procname')
            self._lttng('enable-event', *common, '--channel=atd', 'ros2:*')
            self._lttng('start', name)
        except (OSError, subprocess.SubprocessError) as exc:
            self._notes.append(f'ROS 2 トレース開始失敗 ({exc})')
            self._stop_trace()
        else:
            self._notes.append(f'LTTng セッション {name} を開始。イベントの有無は trace/ で確認')

    def _stop_trace(self):
        if self._session:
            try:
                self._lttng('destroy', self._session)
            except (OSError, subprocess.SubprocessError) as exc:
                print(f'LTTng セッション {self._session} を終了できません ({exc})', flush=True)
            self._session = None

    def close(self):
        if self._process is not None:
            self._process.terminate()
            try:
                self._process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait(timeout=1)
            self._thread.join(timeout=1)
            self._process = None
        self._stop_trace()
