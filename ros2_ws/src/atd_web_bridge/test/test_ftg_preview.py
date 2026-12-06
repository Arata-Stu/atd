import json

from pytest import approx

from atd_web_bridge.ftg_preview import live_preview, observation


def test_preview_preserves_base_frame_cells_and_expires_stale_geometry():
    point = [.75, .3]
    payload = dict(stamp_ns=51_000_000_000, frame='base_link', state='tracking_gap',
                   input_speed_mps=.4, target_speed_mps=.5, steering_rad=.2, clearance_m=1.,
                   trajectory=[point], center_target=point, occupied='8101' + '00' * 100)
    sample = dict(observation(json.dumps(payload), 'writer'), age_s=.1, stale=False)
    preview = live_preview(sample, 'writer', 51.2)
    assert preview['frame'] == 'base_link'
    assert preview['occupied'] == [0, 7, 8]
    assert preview['trajectory'] == [[.75, .3]]
    assert preview['center_target'] == [.75, .3]
    assert preview['remaining_s'] == approx(.6)
    assert live_preview(sample, 'other', 51.2) is None
    assert live_preview(sample, 'writer', 52.) is None
    assert live_preview(sample, 'writer', 50.9) is None
    assert live_preview(dict(sample, age_s=1.), 'writer', 51.2) is None
    assert observation(json.dumps(dict(payload, trajectory=[[float('nan'), .3]])), 'writer') is None
    assert observation(json.dumps(dict(payload, occupied='GG' * 102)), 'writer') is None
