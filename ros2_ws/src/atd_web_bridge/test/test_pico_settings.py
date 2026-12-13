from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from atd_web_bridge.core import Cache
from atd_web_bridge.pico_settings import change_settings, values_for


@pytest.fixture
def setup():
    profile = dict(schema='atd.receiver.v2', steering=[150, 990, 1840], throttle=[155, 1000, 1845],
                   steering_deadband=10, throttle_deadband=8, servo_min_us=1050, servo_neutral_us=1516,
                   servo_max_us=1999, esc_min_us=1100, esc_max_us=1800)
    node = Mock(cache=Cache(), wait=lambda future: future)
    client = node.pico_settings_client
    client.srv_type.Request = SimpleNamespace
    node.count_services.return_value = 1
    node.observation_gid.return_value = 'gid'
    client.call_async.return_value = SimpleNamespace(success=True, message='ok', values=values_for(profile),
                                                     revision=5, dirty=False, generation=2)
    sample = dict(vbec_mv=0, power_ready=False, active_path=3, channels=[0]*16, serial='pico',
                  instance_id='boot', age_s=.01, stale=False, rc_valid=False)
    board = dict(serial='pico', instance_id='boot', connected=True, streaming=True, telemetry=sample,
                 publisher_gid='gid', calibration=dict(revision=4, profile=profile))
    node.cache.put('pico_status', board)
    body = dict(instance_id='bridge', board_instance_id='boot', serial='pico', revision=4, action='apply',
                profile=profile)
    return node, board, body


@pytest.mark.parametrize('action', ['apply', 'save', 'reset', 'restore'])
def test_round_trip_with_receiver_off(setup, action):
    node, board, body = setup
    body['action'] = action
    if action != 'apply':
        body.pop('profile')
    reply = change_settings(node, body)
    assert reply['calibration'] == dict(profile=board['calibration']['profile'], revision=5, generation=2, dirty=False)
    sent = node.pico_settings_client.call_async.call_args.args[0]
    assert sent.values == ([150, 990, 1840, 155, 1000, 1845, 10, 8, 1050, 1516, 1999, 1100, 1800]
                           if action == 'apply' else [0]*13)


@pytest.mark.parametrize('target, changes', [
    ('body', dict(revision=3)), ('body', dict(serial='other')), ('body', dict(board_instance_id='old')),
    ('body', dict(action='drive')), ('body', dict(command=1)), ('board', dict(publisher_gid='bad')),
    ('telemetry', dict(power_ready=True)), ('telemetry', dict(age_s=1)), ('telemetry', dict(vbec_mv=1000)),
    ('telemetry', dict(active_path=2)), ('profile', dict(steering=[123, 130, 2047])),
    ('profile', dict(esc_min_us=1500)), ('profile', dict(throttle_deadband=False)),
    ('profile', dict(servo_neutral_us=1999)), ('profile', dict(esc_max_us=1900.1)),
])
def test_reject_before_send(setup, target, changes):
    node, board, body = setup
    dict(body=body, board=board, telemetry=board['telemetry'], profile=body['profile'])[target].update(changes)
    node.cache.put('pico_status', board)
    with pytest.raises(ValueError):
        change_settings(node, body)
    node.pico_settings_client.call_async.assert_not_called()


def test_do_not_resend_on_readback_mismatch(setup):
    node, _, body = setup
    node.pico_settings_client.call_async.return_value.values[9] = 1500
    with pytest.raises(ValueError, match='読戻し'):
        change_settings(node, body)
    node.pico_settings_client.call_async.assert_called_once()
