from copy import deepcopy
from pathlib import Path

import pytest

from atd_processing.normalized_ff import normalize_feedforward


@pytest.fixture
def inputs(monkeypatch):
    packages = Path(__file__).resolve().parents[4] / 'ros2_ws/src'
    for name in ('atd_control', 'atd_vehicle_interface'):
        monkeypatch.syspath_prepend(str(packages / name))
    source = dict(schema='atd.throttle_feedforward.v1', usable=True, input_unit='m/s', output_unit='sbus_raw_ch2',
                  interpolation='linear', extrapolation='none', direction='decreasing', run_id='speed-run',
                  proposal_sha256='a' * 64, speed_min_mps=.4, speed_max_mps=1.2,
                  points=[dict(speed_mps=.4, throttle_raw=930), dict(speed_mps=1.2, throttle_raw=800)])
    return source, [dict(ch2_raw=800, esc_us=1380), dict(ch2_raw=1000, esc_us=1500)]


def test_conversion_uses_recorded_pulses_preserves_source_and_creates_distinct_version(inputs):
    original = deepcopy(inputs)
    result = normalize_feedforward(*inputs, forward_us=1100)
    assert [p['throttle'] for p in result['points']] == pytest.approx([.105, .30])
    assert inputs == original
    assert result['normalization']['source_proposal_sha256'] == inputs[0]['proposal_sha256']
    assert result['proposal_sha256'] != inputs[0]['proposal_sha256']
    assert normalize_feedforward(*inputs, forward_us=1100) == result
    assert normalize_feedforward(*inputs, forward_us=1000)['proposal_sha256'] != result['proposal_sha256']
    with pytest.raises(ValueError):
        normalize_feedforward(result, inputs[1])


def test_conversion_rejects_uncovered_range_wrong_direction_and_endpoint(inputs):
    doc, curve = inputs
    for extra in [dict(neutral_us=1501), dict(forward_us=1400), dict(forward_us=999), dict(forward_us=True)]:
        with pytest.raises(ValueError):
            normalize_feedforward(doc, curve, **extra)
    for points in [
        [dict(ch2_raw=810, esc_us=1380), curve[1]],
        [dict(ch2_raw=700, esc_us=1500), dict(ch2_raw=1000, esc_us=1350)],
        [curve[0], dict(ch2_raw=930, esc_us=1500)],
    ]:
        with pytest.raises(ValueError):
            normalize_feedforward(doc, points)
