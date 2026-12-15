"""Jetson 内で D455 の停車録画試験を順に実行する。"""

import argparse
import csv
from datetime import datetime, timedelta, timezone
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
IR_QUEUE_DEPTHS = (10, 50)
IR_RELIABILITY = ('best_effort', 'reliable')
RECORDER_PLACEMENTS = ('default', 'separate', 'shared')
CAMERA_ARGUMENTS = [
    f'enable_{stream}:=true' for stream in ('infra1', 'infra2', 'color', 'depth', 'accel', 'gyro')
]
IR_IMAGE_TOPICS = tuple(f'/camera/camera/{stream}/image_rect_raw' for stream in ('infra1', 'infra2'))
CAMERA_TOPICS = IR_IMAGE_TOPICS + tuple(
    '/camera/camera/' + topic for topic in ('color/image_raw', 'depth/image_rect_raw',
                                           'accel/sample', 'gyro/sample'))
STATUS_TOPIC = '/recording/status'


def trial_name(mode, mib, ir_depth, reliability, placement):
    name = f'{mode}-{mib}-depth{ir_depth}-{reliability}'
    return name if placement == 'default' else f'{name}-{placement}'


def launch_command(mode, mib, ir_depth, reliability, placement):
    config = ROOT / 'ros2_ws/src/atd_recording/config' / f'experiment_{mode}.yaml'
    return [
        'ros2', 'launch', 'atd_bringup', 'manual.launch.py',
        'joy_drive:=false', 'teleop:=false', 'propo:=false', *CAMERA_ARGUMENTS,
        f'recording_config:={config}', f'recording_max_cache_bytes:={mib * 1024 ** 2}',
        f'recording_stereo_ir_queue_depth:={ir_depth}',
        f'recording_stereo_ir_reliability:={reliability}',
        f'recording_placement:={placement}',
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


def ir_publisher_qos(node, require_reliable):
    offers = {}
    for topic in IR_IMAGE_TOPICS:
        endpoints = node.get_publishers_info_by_topic(topic)
        if len(endpoints) != 1 or (endpoints[0].node_namespace, endpoints[0].node_name) != ('/camera', 'camera'):
            raise RuntimeError(f'D455 の publisher を一意に特定できません: {topic}')
        offers[topic] = endpoints[0].qos_profile.reliability.name.lower()
    if require_reliable and any(value != 'reliable' for value in offers.values()):
        raise RuntimeError(f'左右 IR が reliable を提供していません。録画開始前に中断します: {offers}')
    return offers


def run_trial(node, spin_once, event_type, publisher, status, read_parameters, read_components, load_yaml,
              directory, mode, mib, ir_depth, reliability, placement, require_reliable, seconds, warmup):
    name = trial_name(mode, mib, ir_depth, reliability, placement)
    print(f'{name}: 起動中', flush=True)
    status.clear()
    with (directory / f'{name}.log').open('x') as log, \
            (directory / f'{name}-memory.tsv').open('x', newline='') as samples:
        writer = csv.writer(samples, delimiter='\t')
        writer.writerow(('unix_s', 'stage', 'total_kib', 'available_kib', 'swap_used_kib'))
        next_sample = 0.0
        peak_used = peak_swap = 0
        min_available = initial_swap = None
        process = subprocess.Popen(launch_command(mode, mib, ir_depth, reliability, placement),
                                   stdout=log, stderr=subprocess.STDOUT,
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
                       and all(node.count_publishers(topic) for topic in CAMERA_TOPICS)
                       and node.count_publishers('/vehicle/layout/status'),
                       60, 'ready')
            expected = {'max_cache_bytes': mib * 1024 ** 2, 'stereo_ir_queue_depth': ir_depth,
                        'stereo_ir_reliability': reliability}
            actual = read_parameters(wait_until, expected)
            if actual != expected:
                raise RuntimeError(f'録画パラメータの適用値が異なります: 実際 {actual} / 要求 {expected}')
            components = read_components(wait_until, placement)
            ready_at = time.monotonic()
            wait_until(lambda: time.monotonic() - ready_at >= warmup, warmup + 2, 'warmup')
            offers = ir_publisher_qos(node, require_reliable)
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
    return dict(mode=mode, cache_mib=mib, stereo_ir_queue_depth=ir_depth, stereo_ir_reliability=reliability,
                recorder_placement=placement, recording_camera_components=components,
                stereo_ir_publisher_reliability=offers, **result, topic_counts=topics,
                min_available_kib=min_available, peak_used_kib=peak_used, peak_swap_growth_kib=peak_swap)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=180, help='各試行の録画秒数（既定 180）')
    parser.add_argument('--warmup', type=int, default=10, help='全ストリーム起動後の待ち秒数（既定 10）')
    parser.add_argument('--cache-mib', type=int, choices=CACHE_MIB, nargs='+', default=CACHE_MIB,
                        help='比較するキャッシュ容量（既定 64 256 512）')
    parser.add_argument('--ir-queue-depth', type=int, choices=IR_QUEUE_DEPTHS, nargs='+', default=[10],
                        help='比較する左右 IR の購読深さ（既定 10）')
    parser.add_argument('--ir-reliability', choices=IR_RELIABILITY, nargs='+', default=['best_effort'],
                        help='比較する左右 IR の購読信頼性（既定 best_effort）')
    parser.add_argument('--recorder-placement', choices=RECORDER_PLACEMENTS, nargs='+', default=['separate'],
                        help='recorder の配置（既定 separate）。default は旧比較用の D455 単独起動')
    parser.add_argument('--dry-run', action='store_true', help='選んだ条件の起動コマンドを表示する')
    args = parser.parse_args()
    if args.seconds < 1 or args.warmup < 0:
        parser.error('--seconds は正、--warmup は 0 以上の整数を指定してください')
    trials = [(mode, mib, depth, reliability, placement) for mib in dict.fromkeys(args.cache_mib)
              for depth in dict.fromkeys(args.ir_queue_depth)
              for reliability in dict.fromkeys(args.ir_reliability)
              for placement in dict.fromkeys(args.recorder_placement) for mode in MODES]
    if args.dry_run:
        for trial in trials:
            print(shlex.join(launch_command(*trial)))
        return
    if os.environ.get('ATD_SERIAL_ACCESS') != '1':
        parser.error('Jetson の ATD コンテナ内で実行してください')

    import rclpy
    import yaml
    from atd_interfaces.msg import OperatorEvent
    from composition_interfaces.srv import ListNodes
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
    param_client = node.create_client(GetParameters, '/atd_recording_node/get_parameters')
    component_client = node.create_client(
        ListNodes, '/atd_recording_camera_container/_container/list_nodes')

    def request(wait_until, client, message, label):
        wait_until(client.service_is_ready, 5, f'{label}-service')
        future = client.call_async(message)
        wait_until(future.done, 5, label)
        return future.result()

    def read_parameters(wait_until, expected):
        reply = request(wait_until, param_client, GetParameters.Request(names=list(expected)), 'parameter-value')
        return {name: value.string_value if isinstance(expected[name], str) else value.integer_value
                for name, value in zip(expected, reply.values)}

    def read_components(wait_until, placement):
        if placement == 'default':
            return None
        reply = request(wait_until, component_client, ListNodes.Request(), 'component-list')
        names = sorted(reply.full_node_names)
        expected = ['/camera/camera', '/atd_vehicle_description_node']
        if placement == 'shared':
            expected.append('/atd_recording_node')
        if names != sorted(expected):
            raise RuntimeError(f'{placement} の component 配置が異なります: 実際 {names} / 要求 {expected}')
        return names

    directory = ROOT / 'logs/recording-ab' / datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S_%f')
    try:
        for trial in trials:
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if node.count_publishers(STATUS_TOPIC) or any(node.count_publishers(t) for t in CAMERA_TOPICS):
                    raise RuntimeError('既存の録画 manager または D455 が稼働中です。終了してから実行してください')
            if trial == trials[0]:
                directory = ROOT / 'logs/recording-ab' / datetime.now(timezone(timedelta(hours=9))).strftime('%Y-%m-%d_%H-%M-%S_%f')
                directory.mkdir(parents=True)
                print(f'実験ログ: {directory}', flush=True)
            result = run_trial(node, rclpy.spin_once, OperatorEvent, publisher, status, read_parameters,
                               read_components, yaml.safe_load, directory, *trial,
                               'reliable' in args.ir_reliability, args.seconds, args.warmup)
            with (directory / 'results.jsonl').open('a') as index:
                print(json.dumps(result, ensure_ascii=False), file=index)
            print(f'{trial_name(*trial)}: 保存確定', flush=True)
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
