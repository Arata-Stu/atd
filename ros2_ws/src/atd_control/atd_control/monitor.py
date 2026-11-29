"""Gazebo の操舵観測を既存の ROS メッセージへ変換する。"""
from dataclasses import asdict
import math

from atd_interfaces.msg import ControlStatus
from atd_planning.core import MAX_AGE_S

from .core import CONTROLLER


IDENTITY_FIELDS = ('map_id', 'map_sha256', 'hdmap_sha256', 'session_id', 'epoch', 'line')


def pursuit_status(source, data, config, wheelbase, *, pose=None, validity_limit=MAX_AGE_S):
    """操舵を計算した観測の地図・時刻・姿勢と、その計算が選んだ目標を組にする。"""
    msg = ControlStatus(controller=CONTROLLER, valid=data['valid'], reason=data['reason'], **asdict(config))
    if source is None:
        msg.header.frame_id = 'map'
    else:
        msg.header = source.header
        for key in IDENTITY_FIELDS:
            setattr(msg, key, getattr(source, key))
        if math.isfinite(source.validity_s) and source.validity_s > 0:
            msg.validity_s = min(validity_limit, source.validity_s)
    if msg.valid:
        msg.pose = source.pose if pose is None else pose
        msg.target.x, msg.target.y = data['target']
        for key in ('requested_lookahead_m', 'actual_lookahead_m', 'curvature_per_m', 'preview_limited'):
            setattr(msg, key, data[key])
        if data['steering_rad'] is not None:
            msg.has_steering = True
            msg.steering_rad, msg.wheelbase_m = data['steering_rad'], wheelbase
    return msg
