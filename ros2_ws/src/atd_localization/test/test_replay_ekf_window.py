import csv
import math

import pytest

from atd_localization.replay_ekf_window import ReplayEkf

SECOND = 1_000_000_000


def test_window_uses_only_the_initial_map_fix_for_prediction(tmp_path):
    first = 10 * SECOND
    samples = [(first + i * SECOND // 10, 'ekf', (i / 10, 0., math.radians(179 - 2 * i)))
               for i in range(61)]
    ekf = ReplayEkf(samples, first, 1., 3.)
    interval = {}
    ekf.observe(first, (0., 0., math.radians(179)), interval)
    ekf.observe(first + SECOND, (10., 3., math.radians(159)), interval)
    for i in range(11, 41):
        stamp = samples[i][0]
        ekf.observe(stamp, (10., 3. + (i - 10) / 10., math.radians(159)), interval)

    raw, predicted = ekf.display(first + 3 * SECOND)
    assert raw[1][:2] == pytest.approx((3., 0.))
    assert predicted[1][:2] == pytest.approx((12., 3.))
    result = ekf.save(tmp_path)
    assert result['measured_duration_s'] == 3.
    assert result['final_position_error_m'] == pytest.approx(math.hypot(3., 3.))
    assert result['final_yaw_error_deg'] == pytest.approx(-60.)
    with (tmp_path / result['samples_file']).open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 31 and float(rows[0]['position_error_m']) == pytest.approx(0.)


@pytest.mark.parametrize('break_kind', ['reference', 'frame', 'gap'])
def test_window_refuses_to_compare_across_interruption(tmp_path, break_kind):
    samples = [(i * SECOND // 10, 'other' if break_kind == 'frame' and i >= 10 else 'ekf', (i / 10, 0., 0.))
               for i in range(31) if break_kind != 'gap' or not 10 <= i <= 15]
    ekf = ReplayEkf(samples, 0, 0., 3.)
    interval = {}
    for i in range(31):
        if break_kind == 'reference' and i == 10:
            interval = {}
        ekf.observe(i * SECOND // 10, (i / 10., 0., 0.), interval)
    result = ekf.save(tmp_path)
    assert result['issue']
    assert 'final_position_error_m' not in result
    assert result['samples'] == 10


def test_pose_is_displayed_between_reference_observations():
    samples = [(i * SECOND // 10, 'ekf', (i / 10, 0., 0.)) for i in range(11)]
    ekf = ReplayEkf(samples, 0, 0., 1.)
    assert ekf.display(SECOND // 2) == (None, None)
    ekf.observe(0, (3., 5., math.pi / 2), {})
    _, window = ekf.display(SECOND // 2)
    assert window[1] == pytest.approx((3., 5.5, math.pi / 2))
    assert ekf.display(2 * SECOND) == (None, None)


def test_until_end_keeps_the_anchor_and_draws_ekf_after_last_stereo(tmp_path):
    step = SECOND // 10
    samples = [(i * step, 'ekf', (i / 10., 0., 0.)) for i in range(51)]
    ekf = ReplayEkf(samples, 0, 1.05, 0.)
    interval = {}
    ekf.observe(SECOND, (0., 20., 0.), interval)
    start = 10 * step + step // 2
    ekf.observe(start, (3., 4., math.pi / 2), interval)
    for i in range(11, 41):
        ekf.observe(i * step, (50., 0., 0.), interval)
    assert ekf.display(5 * SECOND)[1][1] == pytest.approx((3., 7.95, math.pi / 2))
    path = list(ekf.dropout_path_to_end())
    assert path[0] == pytest.approx((3., 4.))
    assert path[-1] == pytest.approx((3., 7.95))
    result = ekf.save(tmp_path, last_stereo_stamp=4 * SECOND)
    assert result['measured_duration_s'] == pytest.approx(2.95)
    assert result['final_yaw_error_deg'] == pytest.approx(90.)


@pytest.mark.parametrize('reset', [False, True])
def test_until_end_keeps_drawing_after_a_reference_loss_without_crossing_ekf_reset(tmp_path, reset):
    step = SECOND // 10
    samples = [(i * step, 'reset' if reset and i >= 30 else 'ekf', (i / 10., 0., 0.)) for i in range(51)]
    ekf = ReplayEkf(samples, 0, 1., 0.)
    first, recovered = {}, {}
    ekf.observe(SECOND, (5., 2., 0.), first)
    ekf.observe(2 * SECOND, (50., 0., 0.), recovered)
    path = list(ekf.dropout_path_to_end())
    assert path[-1] == pytest.approx((6.9 if reset else 9., 2.))
    result = ekf.save(tmp_path, last_stereo_stamp=5 * SECOND)
    assert result['issue'] == '比較区間で地図追跡が途切れました。'
    assert 'final_position_error_m' not in result
