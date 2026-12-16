from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace
import pytest

from atd_api.live_line import operation, preview


def course():
    return json.loads((Path(__file__).resolve().parents[4] / 'samples/odaiba/hdmap/map.json').read_text())


def test_candidate_is_bound_to_the_reviewed_session_map_and_line():
    doc = course()
    original = deepcopy(doc)
    store = SimpleNamespace(live_reference=lambda _: dict(document=doc, hdmap_sha256='b', map_sha256='a'))
    context = dict(instance_id='bridge', session='driver', expected='', previous_line='centerline',
                   map_id=doc['id'], map_sha256='a', hdmap_sha256='b')
    request = dict(context, kind='centerline', action='preview', speed_only=True,
                   settings=dict(max_speed=3.), sections=[dict(start=1, end=3, speed=.8)])
    result = operation(store, request, None)
    line = result['candidate']
    assert doc == original and line['points'] == doc['lines']['centerline']['points']
    assert max(line['speeds']) == 3 and min(line['speeds']) == .8
    apply = dict(context, token=result['token'], action='apply')
    for key in context:
        with pytest.raises(ValueError):
            operation(store, dict(apply, **{key:'changed'}), lambda _: pytest.fail())
    sent = operation(store, dict(apply, overlay='unreviewed'), lambda payload: payload)
    assert sent['overlay']['lines']['centerline'] == line


def test_custom_generation_rejects_points_outside_course():
    doc = course()
    with pytest.raises(ValueError):
        preview(doc, dict(kind='custom', settings={}, custom=[[500,500],[510,500],[510,510]]))
