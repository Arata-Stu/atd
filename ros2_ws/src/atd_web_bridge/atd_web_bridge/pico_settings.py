"""Rev6 CDC1 校正。設定以外の USB コマンドを受け取らない。"""

_FIELDS = ('steering_deadband', 'throttle_deadband', 'servo_min_us', 'servo_neutral_us',
           'servo_max_us', 'esc_min_us', 'esc_max_us')


def values_for(profile):
    if (not isinstance(profile, dict) or profile.get('schema') != 'atd.receiver.v2'
            or set(profile) != {'schema', 'steering', 'throttle', *_FIELDS}):
        raise ValueError('受信機設定の形式が違います')
    values = []
    for axis in ('steering', 'throttle'):
        raw = profile[axis]
        band = profile[axis + '_deadband']
        if (not isinstance(raw, list) or len(raw) != 3
                or not all(type(v) is int and 0 <= v <= 2047 for v in raw)
                or type(band) is not int or not 0 <= band <= 255
                or not raw[0] + band < raw[1] < raw[2] - band):
            raise ValueError('S.BUS の端点・中立・デッドバンドを確認してください')
        values.extend(raw)
    values.extend(profile[key] for key in _FIELDS)
    low, center, high, forward, brake = values[8:]
    if (not all(type(v) is int for v in values[8:]) or not 1000 <= low < 1500 < high <= 2000
            or not low < center < high or not 1000 <= forward < 1500 < brake <= 2000):
        raise ValueError('サーボまたは ESC の PWM 範囲が不正です')
    return values


def change_settings(node, body):
    action = body.get('action')
    expected = {'instance_id', 'board_instance_id', 'serial', 'revision', 'action'}
    if action == 'apply':
        expected.add('profile')
    if action not in ('apply', 'save', 'restore', 'reset') or set(body) != expected:
        raise ValueError('Pico 校正の操作を確認してください')
    client = node.pico_settings_client
    if not client.wait_for_service(timeout_sec=.5) or node.count_services(client.srv_name) != 1:
        raise ValueError('Pico 設定サービスを一つ起動してください')
    gid = node.observation_gid('pico_status_topic', '/atd_vehicle_interface')
    board = node.cache.propo_status()['board'] or {}
    calibration = board.get('calibration')
    if (not gid or board.get('publisher_gid') != gid or not board.get('streaming')
            or not isinstance(calibration, dict) or not body['board_instance_id']
            or board.get('instance_id') != body['board_instance_id']
            or not isinstance(body['serial'], str) or not body['serial'] or board.get('serial') != body['serial']
            or type(body['revision']) is not int or not 0 <= body['revision'] <= 0xffffffff
            or calibration.get('revision') != body['revision']):
        raise ValueError('Pico の接続・校正値・対応 firmware を再確認してください')
    sample = board['telemetry']
    if (sample.get('power_ready') is not False or type(sample.get('vbec_mv')) is not int
            or not 0 <= sample['vbec_mv'] < 1000 or type(sample.get('active_path')) is not int
            or sample['active_path'] not in (0, 3)):
        raise ValueError('走行用電源を切り、BEC が 1 V 未満になるまで待ってください')
    values = values_for(body['profile']) if action == 'apply' else [0] * 13
    request = client.srv_type.Request(action=action, board_instance_id=body['board_instance_id'],
                                      serial=body['serial'], revision=body['revision'], values=values)
    reply = node.wait(client.call_async(request))
    if not reply.success:
        raise ValueError(reply.message or 'Pico の校正操作を確認できません')
    actual = list(reply.values)
    if (len(actual) != 13 or (action == 'apply' and actual != values)
            or (action == 'save' and (reply.dirty or actual != values_for(calibration['profile'])))):
        raise ValueError('Pico の読戻しが要求と一致しません。基板設定を再取得してください')
    profile = dict(schema='atd.receiver.v2', steering=actual[:3], throttle=actual[3:6],
                   **dict(zip(_FIELDS, actual[6:], strict=True)))
    values_for(profile)
    return dict(applied=True, message=reply.message,
                calibration=dict(revision=reply.revision, generation=reply.generation,
                                 dirty=reply.dirty, profile=profile))
