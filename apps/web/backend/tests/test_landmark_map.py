import hashlib
import json
import math
import textwrap

import pytest

from atd_processing.landmark_map import extract_landmarks


def _map():
    return {
        'poses': [
            dict(keyframe_id=1, translation=dict(x=1, y=2, z=3),
                 quaternion=dict(x=0, y=0, z=.5, w=math.sqrt(.75))),
            dict(keyframe_id=0, translation=dict(x=0, y=0, z=0), quaternion=dict(x=0, y=0, z=0, w=1)),
        ],
        'landmarks': [dict(id=3, pose=dict(x=2, y=4, z=6)), dict(id=1, pose=dict(x=1, y=2, z=3))],
    }


def _inputs(root, *, data=None, last='-3 -1 2 0.5 0 0 -0.8660254037844386', extra=''):
    mdb, tum, exe = root / 'data.mdb', root / 'optimized.tum', root / 'map_extractor'
    mdb.write_bytes(b'saved')
    # 同じ位置で向きが変わる。末尾の四元数は符号反転していても同じ姿勢。
    tum.write_text('1 0 0 0 0 0 0 1\n2 ' + ' '.join(last.split()[:3]) + ' 0 0 0 1\n3 ' + last + '\n')
    value = json.dumps(_map() if data is None else data)
    exe.write_text(textwrap.dedent(f'''\
        #!/usr/bin/env python3
        from pathlib import Path
        import sys
        path = Path(sys.argv[1].removeprefix('--map_path=')) / 'data.mdb'
        assert path.parent.parent == Path.cwd()
        assert not path.samefile({str(mdb)!r}) and path.read_bytes() == b'saved'
        Path('map.json').write_text({value!r})
    ''') + extra)
    exe.chmod(0o700)
    return mdb, tum, exe


@pytest.mark.parametrize(('basis', 'position', 'quaternion'), [
    ('legacy', [-3, -1, 2], '0.5 0 0 -0.8660254037844386'),
    ('opencv', [3, -1, -2], '0.5 0 0 0.8660254037844386'),
    ('ros', [1, 2, 3], '0 0 0.5 0.8660254037844386'),
])
def test_saved_landmarks_axes_order_and_provenance(tmp_path, basis, position, quaternion):
    last = ' '.join(map(str, position)) + ' ' + quaternion
    mdb, tum, exe = _inputs(tmp_path, last=last)
    existing = tmp_path / 'map.json'
    existing.write_text('preserve')
    cloud = extract_landmarks(mdb, tum, exe, map_id='test', work_dir=tmp_path)
    assert existing.read_text() == 'preserve' and mdb.read_bytes() == b'saved'
    assert not list(tmp_path.glob('.landmarks-*'))
    assert cloud == dict(
        frame='map', points=[position, [x * 2 for x in position]], trajectory=[[0, 0, 0], position, position],
        source_count=2, display_stride=1,
        provenance=dict(map_id='test', method='map_extractor', localized_in_existing_map=False,
                        source_mdb_sha256=hashlib.sha256(b'saved').hexdigest(),
                        trajectory_sha256=hashlib.sha256(tum.read_bytes()).hexdigest(), basis=basis, keyframes=2))


@pytest.mark.parametrize('invalid', [
    'empty', 'no_keyframes', 'duplicate_id', 'nan', 'large', 'string', 'bad_quaternion',
    'bad_rotation', 'position', 'ambiguous', 'missing',
])
def test_invalid_extractor_data(tmp_path, invalid):
    data = _map()
    if invalid == 'empty':
        data['landmarks'] = []
    elif invalid == 'no_keyframes':
        data['poses'] = []
    elif invalid == 'duplicate_id':
        data['landmarks'][0]['id'] = 1
    elif invalid in ('nan', 'large', 'string'):
        data['landmarks'][0]['pose']['z'] = dict(nan=math.nan, large=1e8, string='1')[invalid]
    elif invalid == 'bad_quaternion':
        data['poses'][1]['quaternion']['w'] = 0
    elif invalid == 'bad_rotation':
        data['poses'][0]['quaternion']['z'] *= -1
    elif invalid == 'position':
        data['poses'][0]['translation']['x'] += .002
    elif invalid == 'ambiguous':
        data['poses'] = data['poses'][1:]
    elif invalid == 'missing':
        del data['landmarks'][1]['pose']['y']
    with pytest.raises(ValueError):
        extract_landmarks(*_inputs(tmp_path, data=data), map_id='test', work_dir=tmp_path)
    assert not list(tmp_path.glob('.landmarks-*'))


@pytest.mark.parametrize('bad', ['', '3 1 2', '2 1 2 3 0 0 0 1', '3 1 nan 3 0 0 0 1', '3 1 2 3 0 0 0 0'])
def test_invalid_tum(tmp_path, bad):
    mdb, tum, exe = _inputs(tmp_path)
    tum.write_text('2 0 0 0 0 0 0 1\n' + bad + '\n' if bad else '')
    with pytest.raises(ValueError):
        extract_landmarks(mdb, tum, exe, map_id='test', work_dir=tmp_path)


@pytest.mark.parametrize('extra', [
    "path.write_bytes(b'changed')",
    "Path('../data.mdb').write_bytes(b'changed')",
    "Path('../optimized.tum').write_text('changed')",
    "Path('map.json').unlink()",
    "Path('map.json').write_text('broken')",
    'sys.exit(9)',
])
def test_changed_inputs_or_extractor_error(tmp_path, extra):
    with pytest.raises(ValueError):
        extract_landmarks(*_inputs(tmp_path, extra=extra), map_id='test', work_dir=tmp_path)
    assert not list(tmp_path.glob('.landmarks-*'))


@pytest.mark.parametrize('at_run', [False, True])
def test_cancellation_propagates_and_cleans_up(tmp_path, at_run):
    files = _inputs(tmp_path, extra="import time\nPath('../started').touch()\ntime.sleep(3)")
    if not at_run:
        files[0].write_bytes(b'a' * (2 * 1024 * 1024))

    def check():
        if (tmp_path / 'started').exists() or (not at_run and any(
                file.stat().st_size for file in tmp_path.glob('.landmarks-*/cuvslam_map/data.mdb'))):
            raise RuntimeError('cancel')

    with pytest.raises(RuntimeError, match='cancel'):
        extract_landmarks(*files, map_id='test', work_dir=tmp_path, check=check)
    assert (tmp_path / 'started').exists() == at_run
    assert not list(tmp_path.glob('.landmarks-*'))
