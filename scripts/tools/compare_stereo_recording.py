"""D455 の SDK 入口・ROS 配信・recorder 受信・MCAP 保存を同一区間で比較する。"""

import argparse
from bisect import bisect_right
import csv
from itertools import pairwise
import json
from pathlib import Path


IR = ('infra1', 'infra2')
IMAGE_TOPICS = {f'/camera/camera/{stream}/image_rect_raw': stream for stream in IR}
DIAGNOSTICS = '/diagnostics'
TRACE = 'stereo_recorder_receives.tsv'


def count_window(timestamps, start, end):
    if any(stamp <= 0 for stamp in timestamps):
        raise ValueError('左右 IR の有効な受信時刻が必要です')
    ordered = sorted(timestamps)
    return bisect_right(ordered, end) - bisect_right(ordered, start)


def summarize(snapshots, received, saved):
    snapshots = sorted(snapshots, key=lambda sample: sample[0])
    if len(snapshots) < 2 or snapshots[0][0] >= snapshots[-1][0]:
        raise ValueError('同一の診断メッセージに SDK 入口と配信数を含むサンプルが2点以上必要です')
    start, first = snapshots[0]
    end, last = snapshots[-1]
    output = {}
    for stream in IR:
        for (_, before), (_, after) in pairwise(snapshots):
            if before[stream][0] != after[stream][0] or any(
                    a > b for a, b in zip(before[stream][1:], after[stream][1:])):
                raise ValueError(f'{stream}: D455 の診断カウンタが途中でリセットされました')
        sdk, published = (b - a for a, b in zip(first[stream][1:], last[stream][1:]))
        recorder = count_window(received[stream], start, end)
        mcap = count_window(saved[stream], start, end)
        if mcap > recorder:
            raise ValueError(f'{stream}: 受信トレースと MCAP が対応していません')
        output[stream] = dict(sdk_callbacks=sdk, ros_published=published,
                              recorder_received=recorder, mcap_saved=mcap,
                              sdk_to_publish=sdk - published, publish_to_recorder=published - recorder,
                              publish_to_recorder_loss_pct=round(100 * (published - recorder) / published, 3)
                              if published else None,
                              recorder_to_mcap=recorder - mcap)
    return dict(seconds=round((end - start) / 1e9, 3), diagnostic_samples=len(snapshots),
                start_recv_ns=start, end_recv_ns=end, **output)


def pair_summary(images, start, end, fps):
    from atd_web_bridge.stereo_bag_diagnostics import pair_stamps

    window = {stream: [stamp for receipt, stamp in frames if start < receipt <= end]
              for stream, frames in images.items()}
    invalid = {stream: stamps.count(None) for stream, stamps in window.items()}
    if any(invalid.values()):
        raise ValueError(f'比較区間に無効な左右 IR の header.stamp があります: {invalid}')
    left, right = (sorted(set(window[stream])) for stream in IR)
    pairs = pair_stamps(left, right, 1e9 / (4 * fps))
    return dict(paired=pairs['paired'], left_only=pairs['left_only'], right_only=pairs['right_only'],
                tolerance_ms=pairs['tolerance_ms'], pairs_per_second=round(pairs['paired'] * 1e9 / (end - start), 3))


def read_bag(bag):
    import rosbag2_py as rosbag
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.serialization import deserialize_message
    from atd_web_bridge.realsense import ingress_sample
    from atd_web_bridge.stereo_bag_diagnostics import image_stamp

    received = {stream: [] for stream in IR}
    with (bag / TRACE).open(newline='') as handle:
        trace = csv.DictReader(handle, delimiter='\t')
        if trace.fieldnames != ['stream', 'recv_ns']:
            raise ValueError(f'{TRACE} の形式が不正です')
        for row in trace:
            stream = row['stream']
            if stream not in received:
                raise ValueError(f'{TRACE} の stream が不正です: {stream}')
            received[stream].append(int(row['recv_ns']))
    saved = {stream: [] for stream in IR}
    snapshots = []
    rates = set()
    reader = rosbag.SequentialReader()
    reader.open(rosbag.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag.ConverterOptions('', ''))
    reader.set_filter(rosbag.StorageFilter(topics=[DIAGNOSTICS, *IMAGE_TOPICS]))
    try:
        while reader.has_next():
            topic, data, receipt, _ = reader.read_next_ext()
            if topic in IMAGE_TOPICS:
                saved[IMAGE_TOPICS[topic]].append((receipt, image_stamp(data)))
                continue
            message = deserialize_message(data, DiagnosticArray)
            sample = ingress_sample(message, None, None)
            if not sample or receipt <= 0:
                continue
            ingress = {row['stream']: row for row in sample['streams']}
            for status in message.status:
                if status.name.rsplit(': ', 1)[-1] != 'IR ROS publish':
                    continue
                values = {pair.key: pair.value for pair in status.values}
                if all(stream in ingress and ingress[stream]['hardware_id'] == status.hardware_id
                       and values.get(f'{stream}_published', '').isdigit() for stream in IR):
                    snapshots.append((receipt, {
                        stream: (status.hardware_id, ingress[stream]['callback_frames'],
                                 int(values[f'{stream}_published'])) for stream in IR
                    }))
                    rates.update(ingress[stream]['expected_hz'] for stream in IR)
                    break
    finally:
        reader.close()
    report = summarize(snapshots, received, {
        stream: [receipt for receipt, _ in frames] for stream, frames in saved.items()
    })
    if len(rates) != 1:
        raise ValueError(f'左右 IR の診断で同じ固定 FPS を確認できません: {sorted(rates)}')
    fps = rates.pop()
    return dict(report, ir_fps=fps,
                stereo=pair_summary(saved, report['start_recv_ns'], report['end_recv_ns'], fps))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_directory', type=Path, help='実験の results.jsonl があるディレクトリ')
    parser.add_argument('--cache-mib', type=int, default=64)
    args = parser.parse_args()
    trials = {}
    for line in (args.run_directory / 'results.jsonl').read_text().splitlines():
        trial = json.loads(line)
        if trial['cache_mib'] == args.cache_mib and trial['success']:
            depth = trial.get('stereo_ir_queue_depth', 10)
            reliability = trial.get('stereo_ir_reliability', 'best_effort')
            placement = trial.get('recorder_placement', 'default')
            trials.setdefault((depth, reliability, placement), {})[trial['mode']] = trial
    if not trials:
        parser.error(f'{args.cache_mib} MiB の保存済み bag が必要です')
    for (depth, reliability, placement), modes in sorted(trials.items()):
        if not {'limited', 'full'} <= modes.keys():
            parser.error(f'{args.cache_mib} MiB・depth {depth}・{reliability}・{placement} の limited と full の bag が必要です')
        for mode in ('limited', 'full'):
            trial = modes[mode]
            condition = f'{mode}-{args.cache_mib}'
            if 'stereo_ir_queue_depth' in trial:
                condition += f'-depth{depth}'
            if 'stereo_ir_reliability' in trial:
                condition += f'-{reliability}'
            if placement != 'default':
                condition += f'-{placement}'
            try:
                summary = read_bag(Path(trial['bag_path']))
            except (OSError, ValueError, RuntimeError) as error:
                parser.exit(1, f'{condition}: {error}\n')
            print(json.dumps(dict(
                condition=condition, stereo_ir_queue_depth=depth, stereo_ir_reliability=reliability,
                recorder_placement=placement, recording_camera_components=trial.get('recording_camera_components'),
                stereo_ir_publisher_reliability=trial.get('stereo_ir_publisher_reliability'), **summary)),
                flush=True)


if __name__ == '__main__':
    main()
