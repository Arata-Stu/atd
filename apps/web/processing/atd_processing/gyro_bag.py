"""ROS 側の D455 角速度抽出。Web の Python 環境には ROS を要求しない。"""
from collections import deque
import json
import math
from pathlib import Path
import sys

import yaml

if __package__:
    from .realsense_map_depth import _tf_matrix, stamp_ns
else:
    from realsense_map_depth import _tf_matrix, stamp_ns

NS = 1_000_000_000
RAW = '/camera/camera/gyro/sample'
IMU = '/camera/camera/imu'
REFERENCE = '/camera/calibration/reference'


def gyro_topic(meta):
    topics = {entry['topic_metadata']['name']: entry['topic_metadata']['type']
              for entry in meta['topics_with_message_count'] if entry['message_count'] > 0}
    if topics.get('/tf_static') != 'tf2_msgs/msg/TFMessage':
        raise ValueError('車体座標への変換に必要な /tf_static がありません')
    for name in (RAW, IMU):
        if topics.get(name) == 'sensor_msgs/msg/Imu':
            return name
    raise ValueError('記録に D455 の gyro/sample または imu がありません')


def read(bag, edge, offset, seconds):
    import rosbag2_py
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import BufferCore, TransformException

    meta = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    topic = gyro_topic(meta)
    types = {topic: Imu, '/tf_static': TFMessage, '/diagnostics': DiagnosticArray, REFERENCE: String}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=meta['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    transforms, ids, sdk_ids = {}, set(), set()
    temperatures, rows = [], deque()
    first = last = None
    frame = ''
    delta = round(offset * NS)
    duration = seconds * NS
    while reader.has_next():
        name, raw, *_ = reader.read_next_ext()
        msg = deserialize_message(raw, types[name])
        if name == '/tf_static':
            for tf in msg.transforms:
                key = tf.child_frame_id
                prev = transforms.get(key)
                if prev is not None and (prev.header.frame_id != tf.header.frame_id or prev.transform != tf.transform):
                    raise ValueError(f'記録中に静的 TF が変化しています（{key}）')
                transforms[key] = tf
        elif name == REFERENCE:
            serial = json.loads(msg.data).get('serial')
            if serial:
                sdk_ids.add(str(serial))
        elif name == '/diagnostics':
            for status in msg.status:
                if status.name != 'camera: Temperatures':
                    continue
                if status.hardware_id:
                    ids.add(status.hardware_id)
                for pair in status.values:
                    if pair.key == 'Asic Temperature':
                        try:
                            temp = float(pair.value)
                        except ValueError:
                            continue
                        if math.isfinite(temp) and stamp_ns(msg.header) > 0:
                            temperatures.append([str(stamp_ns(msg.header)), temp])
        else:
            t = stamp_ns(msg.header)
            if t <= 0 or (last is not None and t <= last):
                raise ValueError('ジャイロの記録時刻が不正、重複または逆行しています')
            if msg.header.frame_id in ('', 'base_link') or (frame and frame != msg.header.frame_id):
                raise ValueError('ジャイロの座標系が不正または記録中に変化しています')
            frame = msg.header.frame_id
            first = first or t
            last = t
            if edge == 'start' and not first + delta <= t < first + delta + duration:
                continue
            if msg.angular_velocity_covariance[0] < 0:
                raise ValueError('角速度が無効な IMU 標本を含んでいます')
            w = msg.angular_velocity
            rows.append([str(t), w.x, w.y, w.z])
            if edge == 'end':
                while rows and int(rows[0][0]) <= t - delta - duration:
                    rows.popleft()
    if not rows:
        raise ValueError('指定した区間にジャイロの標本がありません')
    if len(ids) > 1 or len(sdk_ids) > 1:
        raise ValueError('記録に複数個体の D455 が含まれています')
    start = first + delta if edge == 'start' else last + 1 - delta - duration
    end = start + duration
    if end <= first or start <= 0:
        raise ValueError('指定した区間は記録範囲外です')
    tree = BufferCore()
    for tf in transforms.values():
        tree.set_transform_static(tf, 'atd_gyro_calibration')
    try:
        tf = tree.lookup_transform_core('base_link', frame, Time())
    except TransformException as exc:
        raise ValueError(f'{frame} から base_link への静的 TF がありません') from exc
    rotation = _tf_matrix(tf.transform)[:3, :3].tolist()
    return dict(topic=topic, frame=frame, rotation=rotation, serial=next(iter(sdk_ids or ids), None),
                start_ns=str(start), end_ns=str(end), first_gyro_ns=str(first), last_gyro_ns=str(last),
                samples=[row for row in rows if int(row[0]) < end],
                temperatures=[row for row in temperatures if start <= int(row[0]) < end])


if __name__ == '__main__':
    directory, edge, offset, seconds, dest = sys.argv[1:]
    try:
        result = read(Path(directory), edge, float(offset), int(seconds))
        text = json.dumps(result, allow_nan=False)
    except (ValueError, OSError, KeyError, RuntimeError) as error:
        # 外部プロセスの終了コードだけでなく、抽出できなかった理由も UI に返す。
        text = json.dumps(dict(error=str(error)))
    Path(dest).write_text(text, encoding='utf-8')
