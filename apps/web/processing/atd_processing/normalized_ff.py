"""収録時の CH2 → ESC 対応を使った前進 FF の明示的な変換。"""
from copy import deepcopy
import hashlib
import json


def normalize_feedforward(document, forward_throttle, *, neutral_us=1500, forward_us=1000):
    """元ファイルを変えず、変換根拠と新しい ID を持つ表を作る。端点外へは外挿しない。"""
    from atd_control.speed import FeedforwardTable
    from atd_vehicle_interface.auto_calibration import forward_calibration, forward_command

    source = FeedforwardTable.from_document(document)
    if source.normalized:
        raise ValueError('変換元には CH2 raw の v1 FF 表を選択してください')
    if type(neutral_us) is not int or neutral_us != 1500:
        raise ValueError('Rev6 の ESC 中立は 1500 µs です')
    curve = forward_calibration(forward_throttle)
    result = deepcopy(document)
    result.update(schema='atd.throttle_feedforward.v2', output_unit='normalized_throttle')
    result['normalization'] = dict(source_proposal_sha256=result.pop('proposal_sha256'),
                                   neutral_us=neutral_us, forward_us=forward_us,
                                   forward_throttle=deepcopy(forward_throttle))
    for point in result['points']:
        point['throttle'] = forward_command(curve, point['throttle_raw'], forward_us)
    data = json.dumps(result, ensure_ascii=False, sort_keys=True, allow_nan=False, separators=(',', ':'))
    result['proposal_sha256'] = hashlib.sha256(data.encode()).hexdigest()
    FeedforwardTable.from_document(result)
    return result
