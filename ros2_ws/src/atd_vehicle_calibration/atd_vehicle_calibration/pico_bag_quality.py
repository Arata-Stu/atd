"""Compare recorded Pico telemetry continuity without decoding camera streams."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

from .inputs import PICO_TOPIC, PICO_TYPE


def sequence_stats(samples):
    received = sessions = duplicates = 0
    gaps = Counter()
    previous = None
    for sample in samples:
        identity = (sample.serial, sample.instance_id)
        if not all(identity):
            raise ValueError('Pico の接続識別情報がありません')
        sequence = sample.sequence_number
        if previous is None or previous[0] != identity:
            sessions += 1
        else:
            advance = (sequence - previous[1]) & 0xffffffff
            if advance == 0:
                duplicates += 1
                continue
            if advance >= 0x80000000:
                raise ValueError('同じ Pico 接続内で連番が逆行しています')
            if advance > 1:
                gaps[advance - 1] += 1
        previous = identity, sequence
        received += 1
    if not received:
        raise ValueError('記録された Pico テレメトリがありません')
    missing = sum(length * count for length, count in gaps.items())
    return dict(received=received, sessions=sessions, duplicates=duplicates, missing=missing,
                gap_events=sum(gaps.values()), max_gap=max(gaps, default=0),
                gap_lengths=dict(sorted(gaps.items())), loss_percent=100 * missing / (received + missing))


def read_bag_stats(bag):
    import yaml
    import rosbag2_py
    from atd_interfaces.msg import PicoTelemetry
    from rclpy.serialization import deserialize_message

    try:
        metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())
    except yaml.YAMLError as error:
        raise ValueError('bag の metadata.yaml を読み込めません') from error
    info = metadata['rosbag2_bagfile_information']
    topic, = (entry['topic_metadata'] for entry in info['topics_with_message_count']
              if entry['topic_metadata']['name'] == PICO_TOPIC)
    if (topic['type'], topic['serialization_format']) != (PICO_TYPE, 'cdr'):
        raise ValueError('Pico テレメトリのメッセージ型または形式が一致しません')
    qos = topic.get('offered_qos_profiles') or []
    if isinstance(qos, str):
        try:
            qos = yaml.safe_load(qos) or []
        except yaml.YAMLError as error:
            raise ValueError('メタデータ内の Pico テレメトリ QoS を読み込めません') from error
    depths = sorted({profile['depth'] for profile in qos
                     if isinstance(profile, dict) and type(profile.get('depth')) is int and profile['depth'] > 0})
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=info['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[PICO_TOPIC]))

    def samples():
        while reader.has_next():
            _, data, _ = reader.read_next()
            yield deserialize_message(data, PicoTelemetry)

    return dict(bag=str(bag), publisher_depths=depths, **sequence_stats(samples()))


def main(argv=None):
    parser = argparse.ArgumentParser(description='記録済み Pico テレメトリの連番欠落を bag 間で比較します')
    parser.add_argument('before', type=Path, help='基準 bag ディレクトリ')
    parser.add_argument('after', type=Path, help='変更後の bag ディレクトリ')
    parser.add_argument('--json', action='store_true', help='比較結果を JSON で出力')
    args = parser.parse_args(argv)
    try:
        before, after = (read_bag_stats(bag.resolve(strict=True)) for bag in (args.before, args.after))
    except (OSError, ValueError, RuntimeError, ImportError, KeyError, TypeError) as error:
        print(f'Pico bag 比較エラー: {error}', file=sys.stderr)
        return 1
    difference = after['loss_percent'] - before['loss_percent']
    if args.json:
        print(json.dumps(dict(before=before, after=after, difference_percentage_points=difference),
                         ensure_ascii=False, indent=2))
    else:
        for label, report in (('変更前', before), ('変更後', after)):
            depth = ', '.join(map(str, report['publisher_depths'])) or '不明'
            print(f'{label} {report["bag"]}')
            print(f'  配信深さ {depth} / 記録 {report["received"]} 件 / 重複 {report["duplicates"]} 件 '
                  f'/ 同一接続内欠落 {report["missing"]} 件 ({report["loss_percent"]:.3f}%) '
                  f'/ 欠落箇所 {report["gap_events"]} / 最大連続欠落 {report["max_gap"]} 件 '
                  f'/ 接続区間 {report["sessions"]}')
        print(f'欠落率の差（変更後 − 変更前） {difference:+.3f} ポイント')
    return 0
