"""ROS 起動なしでジャイロ入力の選択と再生時の検査を確認する。"""
import sys
from types import SimpleNamespace

import pytest
import yaml

from atd_localization.bag_source import check_gyro_publications, gyro_topic, stereo_bag_input


RAW = '/camera/camera/gyro/sample'
UNITED = '/camera/camera/imu'


def topic(name, count=7, kind='sensor_msgs/msg/Imu'):
    return dict(topic_metadata=dict(name=name, type=kind), message_count=count)


def bag(path, *topics):
    metadata = dict(storage_identifier='mcap', topics_with_message_count=list(topics))
    (path / 'metadata.yaml').write_text(yaml.safe_dump(dict(rosbag2_bagfile_information=metadata)))
    return path


def test_raw_gyro_preferred_and_full_publication_checked(tmp_path):
    path = bag(tmp_path, topic(UNITED, 3), topic(RAW))
    assert gyro_topic(path) == RAW
    start = dict(imu_intra_readers=1)
    end = dict(imu_intra_readers=0, imu_published=7)
    check_gyro_publications(path, RAW, start, end)
    with pytest.raises(ValueError, match='トピック'):
        check_gyro_publications(path, UNITED, start, end)
    with pytest.raises(ValueError, match='購読先'):
        check_gyro_publications(path, RAW, dict(imu_intra_readers=0), end)
    for counts in ({}, dict(imu_published=6), dict(imu_published=8)):
        with pytest.raises(ValueError, match='発行数'):
            check_gyro_publications(path, RAW, start, counts)


@pytest.mark.parametrize('raw', [topic(RAW, 0), topic(RAW, kind='sensor_msgs/msg/Image')])
def test_valid_united_imu_fallback(tmp_path, raw):
    assert gyro_topic(bag(tmp_path, raw, topic(UNITED))) == UNITED


def test_empty_wrong_type_and_other_names_do_not_match(tmp_path):
    path = bag(tmp_path, topic(UNITED, 0), topic(RAW, kind='std_msgs/msg/String'),
               topic('/other' + RAW), topic('/camera/camera/accel/sample'))
    with pytest.raises(ValueError, match='gyro_z'):
        gyro_topic(path)


def test_gyro_selection_passed_to_existing_typed_publisher_only_when_requested(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, 'launch_ros.descriptions', SimpleNamespace(ComposableNode=SimpleNamespace))
    monkeypatch.setitem(sys.modules, 'launch_ros.parameter_descriptions',
                        SimpleNamespace(ParameterValue=lambda value, value_type: value_type(value)))
    path = bag(tmp_path, topic(RAW))
    workflow = {key: '/' + key for key in ('left_image', 'right_image', 'left_info', 'right_info', 'tf_static')}
    args = (path, 1.0, 'player', workflow)
    assert stereo_bag_input(*args).parameters[0]['imu_topic'] == ''
    assert stereo_bag_input(*args, imu_topic=gyro_topic(path)).parameters[0]['imu_topic'] == RAW
