"""Jetson 内で D455 の停車録画試験を順に実行する。"""

import argparse
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[2]
MODES = ('limited', 'full')
CACHE_MIB = (64, 256, 512)
CAMERA_ARGUMENTS = [
    f'enable_{stream}:=true' for stream in ('infra1', 'infra2', 'color', 'depth', 'accel', 'gyro')
]
CAMERA_TOPICS = [
    '/camera/camera/' + topic for topic in (
        'infra1/image_rect_raw', 'infra2/image_rect_raw', 'color/image_raw',
        'depth/image_rect_raw', 'accel/sample', 'gyro/sample',
    )
]
STATUS_TOPIC = '/recording/status'


def launch_command(mode, mib):
    config = ROOT / 'ros2_ws/src/atd_recording/config' / f'experiment_{mode}.yaml'
    return [
        'ros2', 'launch', 'atd_bringup', 'manual.launch.py',
        'joy_drive:=false', 'teleop:=false', 'propo:=false', *CAMERA_ARGUMENTS,
        f'recording_config:={config}', f'recording_max_cache_bytes:={mib * 1024 ** 2}',
    ]


def memory_kib():
    values = {}
    keys = {'MemTotal:', 'MemAvailable:', 'SwapTotal:', 'SwapFree:'}
    with open('/proc/meminfo', encoding='ascii') as meminfo:
        for line in meminfo:
            fields = line.split()
            if fields[0] in keys:
                values[fields[0]] = int(fields[1])
    return values['MemTotal:'], values['MemAvailable:'], values['SwapTotal:'] - values['SwapFree:']


def run_trial(node, spin_once, event_type, publisher, status, read_cache, load_yaml,
              directory, mode, mib, seconds, warmup):
    name = f'{mode}-{mib}'
    print(f'{name}: 起動中', flush=True)
    status.clear()
    with (directory / f'{name}.log').open('x') as log, \
            (directory / f'{name}-memory.tsv').open('x', newline='') as samples:
        writer = csv.writer(samples, delimiter='\t')
        writer.writerow(('unix_s', 'stage', 'total_kib', 'available_kib', 'swap_used_kib'))
        next_sample = 0.0
        peak_used = peak_swap = 0
        min_available = initial_swap = None
        process = subprocess.Popen(launch_command(mode, mib), stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)

        def wait_until(condition, timeout, stage, *, check_recorder=True):
            nonlocal next_sample, min_available, peak_used, initial_swap, peak_swap
            deadline = time.monotonic() + timeout
            while True:
                now = time.monotonic()
                if now >= next_sample:
                    total, available, swap = memory_kib()
                    writer.writerow((time.time(), stage, total, available, swap))
                    samples.flush()
                    min_available = available if min_available is None else min(min_available, available)
                    peak_used = max(peak_used, total - available)
                    initial_swap = swap if initial_swap is None else initial_swap
                    peak_swap = max(peak_swap, swap - initial_swap)
                    next_sample = now + 0.5
                if process.poll() is not None:
                    if not check_recorder:
                        return
                    raise RuntimeError(f'bringup が終了しました (code={process.returncode})')
                if check_recorder and status.get('state') == 'error':
                    raise RuntimeError(str(status.get('message')))
                if condition():
                    return
                if now >= deadline:
                    raise TimeoutError(f'{stage} がタイムアウトしました。最終状態: {status}')
                spin_once(node, timeout_sec=0.1)

        def send(action):
            message = event_type(source='joy', action=action)
            message.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(message)

        try:
            wait_until(lambda: status.get('state') == 'idle' and publisher.get_subscription_count() == 1
                       and all(node.count_publishers(topic) for topic in CAMERA_TOPICS),
                       60, 'ready')
            current_cache = read_cache(wait_until)
            if current_cache != mib * 1024 ** 2:
                raise RuntimeError(f'max_cache_bytes の適用値が異なります: {current_cache}')
            ready_at = time.monotonic()
            wait_until(lambda: time.monotonic() - ready_at >= warmup, warmup + 2, 'warmup')
            send(event_type.RECORD_START)
            wait_until(lambda: status.get('state') == 'recording', 30, 'start')
            bag_path = status['bag_path']
            print(f'{name}: {seconds:g} 秒録画 {bag_path}', flush=True)
            recording_since = time.monotonic()
            wait_until(lambda: status.get('state') != 'recording'
                       or time.monotonic() - recording_since >= seconds, seconds + 2, 'recording')
            if status.get('state') != 'recording':
                raise RuntimeError(f'録画が中断されました: {status}')
            send(event_type.RECORD_STOP)
            wait_until(lambda: (status.get('last_result') or {}).get('bag_path') == bag_path, 90, 'flush')
            result = status['last_result']
            if not result['success']:
                raise RuntimeError(f'bag の保存に失敗しました: {result}')
            bag = Path(bag_path)
            if not (bag / 'stereo_recorder_receives.tsv').is_file():
                raise RuntimeError(f'左右 IR の受信トレースがありません。atd_recording のビルドとログを確認してください: {bag}')
            metadata = load_yaml((bag / 'metadata.yaml').read_text())
            topics = {entry['topic_metadata']['name']: entry['message_count']
                      for entry in metadata['rosbag2_bagfile_information']['topics_with_message_count']}
            diagnostics = ('/diagnostics', '/system/jetson/diagnostics')
            if not all(topics.get(topic, 0) for topic in diagnostics):
                raise RuntimeError(f'bag に診断サンプルがありません: {bag_path}')
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    wait_until(lambda: False, 45, 'shutdown', check_recorder=False)
                except TimeoutError:
                    raise RuntimeError(f'bringup の終了を確認できません (pid={process.pid})') from None
    return dict(mode=mode, cache_mib=mib, **result, topic_counts=topics,
                min_available_kib=min_available, peak_used_kib=peak_used, peak_swap_growth_kib=peak_swap)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=180, help='各試行の録画秒数（既定 180）')
    parser.add_argument('--warmup', type=int, default=10, help='全ストリーム起動後の待ち秒数（既定 10）')
    parser.add_argument('--cache-mib', type=int, choices=CACHE_MIB, nargs='+', default=CACHE_MIB,
                        help='比較するキャッシュ容量（既定 64 256 512）')
    parser.add_argument('--dry-run', action='store_true', help='選んだ条件の起動コマンドを表示する')
    args = parser.parse_args()
    if args.seconds < 1 or args.warmup < 0:
        parser.error('--seconds は正、--warmup は 0 以上の整数を指定してください')
    trials = [(mode, mib) for mib in dict.fromkeys(args.cache_mib) for mode in MODES]
    if args.dry_run:
        for mode, mib in trials:
            print(shlex.join(launch_command(mode, mib)))
        return
    if os.environ.get('ATD_SERIAL_ACCESS') != '1':
        parser.error('Jetson の ATD コンテナ内で実行してください')

    import rclpy
    import yaml
    from atd_interfaces.msg import OperatorEvent
    from rcl_interfaces.srv import GetParameters
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('atd_recording_cache_experiment')
    status = {}

    def receive(message):
        status.update(yaml.safe_load(message.data))

    node.create_subscription(String, STATUS_TOPIC, receive, 1)
    publisher = node.create_publisher(OperatorEvent, '/teleop/events', 10)
    cache_client = node.create_client(GetParameters, '/atd_recording_node/get_parameters')

    def read_cache(wait_until):
        wait_until(cache_client.service_is_ready, 5, 'parameter-service')
        future = cache_client.call_async(GetParameters.Request(names=['max_cache_bytes']))
        wait_until(future.done, 5, 'parameter-value')
        values = future.result().values
        return values[0].integer_value if values else None

    directory = ROOT / 'logs/recording-ab' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    try:
        for mode, mib in trials:
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if node.count_publishers(STATUS_TOPIC) or any(node.count_publishers(t) for t in CAMERA_TOPICS):
                    raise RuntimeError('既存の録画 manager または D455 が稼働中です。終了してから実行してください')
            if (mode, mib) == trials[0]:
                directory = ROOT / 'logs/recording-ab' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
                directory.mkdir(parents=True)
                print(f'実験ログ: {directory}', flush=True)
            result = run_trial(node, rclpy.spin_once, OperatorEvent, publisher, status, read_cache,
                               yaml.safe_load, directory, mode, mib, args.seconds, args.warmup)
            with (directory / 'results.jsonl').open('a') as index:
                print(json.dumps(result, ensure_ascii=False), file=index)
            print(f'{mode}-{mib}: 保存確定', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, ValueError, RuntimeError) as error:
        sys.exit(str(error))
