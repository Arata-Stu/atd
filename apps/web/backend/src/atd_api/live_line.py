"""Generate a temporary reference on the Notebook. Only a reviewed candidate can be sent."""
from collections import OrderedDict
from threading import Lock
from uuid import uuid4

from atd_processing import geometry
from atd_processing.planning import footprint
from atd_processing.planning.lines import profile
from atd_processing.planning.speed_sections import sections
from .capture import ready_document

_candidates = OrderedDict()
_lock = Lock()


def preview(document, body, active=None):
    kind = body.get('kind')
    if kind not in ('centerline', 'raceline', 'custom') or not ready_document(document):
        raise ValueError('点群と対象ラインを確認してください')
    config = geometry.settings(body.get('settings'))
    if kind == 'raceline' and document.get('raceline_calibration'):
        config.update(document['raceline_calibration']['limits'])
    closed = document['closed']
    if type(body.get('speed_only', False)) is not bool:
        raise ValueError('速度編集の指定が不正です')
    if body.get('speed_only'):
        saved = active or document['lines'].get(kind)
        if not saved:
            raise ValueError('先に形状を生成してください')
        line = geometry.points(saved['points'], 3 if closed else 2)
        result = saved
        edits = saved.get('edits', {})
    else:
        draft = dict(document)
        if kind == 'custom':
            draft['custom'] = geometry.points(body.get('custom'))
        if kind == 'centerline':
            for side in ('left', 'right'):
                draft[side] = geometry.points(body.get(side), 3)
            geometry.corridor(draft)
        result = geometry.generate(draft, kind, config)
        line = result['points']
        edits = {k: draft[k] for k in ('custom', 'left', 'right') if draft.get(k) != document.get(k)}
    if len(line) > 2000:
        raise ValueError('ライブ反映は2000点までです。点の間隔を広げてください')
    limits = body.get('sections', [])
    if not isinstance(limits, list) or any(not isinstance(v, dict) or set(v) != {'start','end','speed'}
                                          or any(type(n) not in (float,int) for n in v.values()) for v in limits):
        raise ValueError('区間の開始・終了・上限を指定してください')
    limits = sections(limits, line, closed)
    rows = profile(line, closed, config, limits)
    for limit in limits:
        start, end = limit['start'], limit['end']
        if not any((start <= row[0] <= end if start < end else row[0] >= start or row[0] <= end)
                   for row in rows):
            raise ValueError('区間内に生成点がありません。区間を広げてください')
    params = dict(config)
    params['vehicle_width'] = params.pop('width')
    corridor = footprint.corridor_for(document['left'], document['right'], closed, params)
    footprint.validate_line(line, closed, params, corridor=corridor, yaws=[r[3] for r in rows])
    metadata = {k: result[k] for k in ('method','closed','length','region_info','reference_info',
                                         'optimizer_info','collision_model','widths','limitations') if k in result}
    if kind == 'raceline' and document.get('raceline_calibration'):
        metadata['raceline_calibration'] = document['raceline_calibration']
    return dict(**metadata, points=line, profile=rows, speeds=[r[5] for r in rows],
                settings=config, sections=limits, edits=edits)


def operation(store, body, send):
    action = body.get('action')
    if action == 'read':
        return send(dict(action='read', instance_id=body.get('instance_id')))
    keys = ('instance_id', 'session', 'previous_line', 'expected', 'map_id', 'map_sha256', 'hdmap_sha256')
    if any(not isinstance(body.get(key), str) for key in keys):
        raise ValueError('走行中の地図と適用元の版を取得してください')
    context = {key: body[key] for key in keys}
    if action == 'rollback':
        return send(dict(context, action=action))
    ref = store.live_reference(context['map_id'])
    if any(ref[k] != context[k] for k in ('map_sha256', 'hdmap_sha256')):
        raise ValueError('起動時の地図と保存地図が異なります')
    if action == 'preview':
        doc = ref['document']
        kind = body.get('kind')
        active = None
        if context['expected'] and body.get('speed_only'):
            current = send(dict(action='read', instance_id=context['instance_id']))
            if current['revision'] != context['expected'] or current['session'] != context['session']:
                raise ValueError('反映元の版が変わりました')
            if current['kind'] == kind:
                active = current['overlay']['lines'][kind]
        line = preview(doc, body, active)
        overlay = dict(frame='map', closed=doc['closed'], lines={kind: line})
        token = uuid4().hex
        with _lock:
            _candidates[token] = (context, kind, overlay)
            if len(_candidates) > 16:
                _candidates.popitem(last=False)
        return dict(token=token, candidate=line)
    if action == 'apply' and isinstance(body.get('token'), str):
        with _lock:
            entry = _candidates.get(body['token'])
        if entry and entry[0] == context:
            return send(dict(context, action='apply', kind=entry[1], line=entry[1], overlay=entry[2]))
    raise ValueError('候補を再生成して確認してください')
