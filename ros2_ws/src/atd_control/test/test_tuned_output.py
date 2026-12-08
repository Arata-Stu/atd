import json
from types import SimpleNamespace as NS

from atd_control.drive_tuning import DEFAULT_DRIVE_TUNING
from atd_control.tuned_output import TunedOutput


def test_revision_requires_verified_writer_and_fresh_matching_plan():
    endpoint = NS(node_namespace='/', node_name='atd_auto_drive', endpoint_gid=b'writer')
    endpoints, applied, published, warnings = [], [], [], []
    output = TunedOutput.__new__(TunedOutput)
    output.node = NS(get_publishers_info_by_topic=lambda topic: endpoints, get_logger=lambda: NS(warning=warnings.append))
    output.apply, output.message_type, output.publisher = applied.append, NS, NS(publish=published.append)
    output.stamp_ns, output.route, output.pending = 0, None, None

    settings = dict(DEFAULT_DRIVE_TUNING.values(), stamp_ns=100, map_id='odaiba', map_sha256='a'*64,
                    hdmap_sha256='b'*64)
    def send(gid=b'writer', **changes):
        output.receive(NS(data=json.dumps(settings | changes)), {'publisher_gid': {'data': gid}})

    def status(ns, line='raceline', valid=True):
        return NS(header=NS(stamp=NS(sec=0, nanosec=ns)), map_id='odaiba', map_sha256='a'*64,
                  hdmap_sha256='b'*64, line=line, valid=valid)

    send()
    output.publish(status(101))
    assert not applied and not published
    endpoints.append(endpoint)
    output.resolve()
    assert len(applied) == 1
    send(stamp_ns=99)
    send()  # 同一 revision の再配信で PID を初期化しない。
    send(b'bag-player', stamp_ns=110)
    endpoints.append(NS(node_namespace='/', node_name='rosbag2_player', endpoint_gid=b'bag-player'))
    send(stamp_ns=110)
    assert len(applied) == 1
    endpoints.pop()
    send(max_speed_mps=10.01, stamp_ns=120)
    assert warnings and output.stamp_ns == 100
    for msg in (status(99), status(100), status(101, 'centerline')):
        output.publish(msg)
    wrong_map = status(101)
    wrong_map.hdmap_sha256 = 'c'*64
    output.publish(wrong_map)
    assert not published
    # 同時刻での追跡喪失も有効な版からの即時停止として届く。
    output.publish(status(101))
    output.publish(status(101, valid=False))
    assert [(m.tuning_stamp_ns, m.status.valid) for m in published] == [(100, True), (100, False)]
    send(line='centerline', max_speed_mps=10., stamp_ns=202)
    output.publish(status(204))
    output.publish(status(202, 'centerline'))
    output.publish(status(203, 'centerline'))
    assert [m.tuning_stamp_ns for m in published] == [100, 100, 202]
    assert applied[-1].line == 'centerline' and applied[-1].max_speed_mps == 10.
