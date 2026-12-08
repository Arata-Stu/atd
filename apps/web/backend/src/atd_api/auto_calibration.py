"""Validate measured actuator points and export the Jetson calibration file."""
from decimal import Decimal

from fastapi import APIRouter, Request
from pydantic import BaseModel, ConfigDict, Field

from .planning_replay import _core
from .speed_tables import HASH, load_table

router = APIRouter()


class CalibrationInput(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True, allow_inf_nan=False)


class SteeringPoint(CalibrationInput):
    angle_deg: float
    servo_us: int


class ThrottlePoint(CalibrationInput):
    ch2_raw: int
    esc_us: int


class CalibrationExport(CalibrationInput):
    steering: list[SteeringPoint] = Field(min_length=3, max_length=50)
    forward_throttle: list[ThrottlePoint] = Field(min_length=2, max_length=50)
    brake_level: float
    brake_hold_s: float
    proposal_sha256: str | None = Field(default=None, pattern=HASH)
    max_speed_mps: float | None = Field(default=None, gt=0)


@router.post('/calibration/auto-drive')
def export_auto_drive(request: Request, body: CalibrationExport):
    speed = _core('atd_control', 'speed')
    calibration = _core('atd_vehicle_interface', 'auto_calibration')
    doc = dict(schema='atd.auto_drive.v1', **body.model_dump(exclude={'proposal_sha256', 'max_speed_mps'}))
    doc['steering'].sort(key=lambda point: point['angle_deg'])
    doc['forward_throttle'].sort(key=lambda point: point['ch2_raw'])
    if body.proposal_sha256 is None:
        calibration.validate_measurements(doc)
    else:
        table = speed.FeedforwardTable.from_document(load_table(request.app.state.store, body.proposal_sha256))
        reviewed = calibration.AutoCalibration.from_document(doc, table)
        limit = body.max_speed_mps if body.max_speed_mps is not None else speed.MAP_DRIVE_DEFAULT_SPEED_MPS
        if limit > speed.MAP_DRIVE_MAX_SPEED_MPS:
            raise ValueError(f'速度上限は {speed.MAP_DRIVE_MAX_SPEED_MPS:g} m/s 以下を指定してください')
        bounds = table.forward_raw_bounds(limit)
        if bounds is None or limit > table.speeds[-1]:
            raise ValueError(f'速度上限 {limit:g} m/s は FF 表の速度域 {table.speeds[0]:g}〜{table.speeds[-1]:g} m/s に入りません')
        raw, _ = reviewed.throttle
        if bounds[0] < raw[0] or bounds[-1] > raw[-1]:
            raise ValueError(f'速度上限までに必要な CH2 raw {bounds[0]:g}〜{bounds[-1]:g} を実測点がカバーしていません')

    # This format contains only a fixed schema name and validated finite numbers.
    lines = ['schema: atd.auto_drive.v1', 'steering:']
    lines.extend(f"  - {{angle_deg: {Decimal(str(p['angle_deg'])):f}, servo_us: {p['servo_us']}}}"
                 for p in doc['steering'])
    lines.append('forward_throttle:')
    lines.extend(f"  - {{ch2_raw: {p['ch2_raw']}, esc_us: {p['esc_us']}}}" for p in doc['forward_throttle'])
    lines.extend(f'{key}: {doc[key]}' for key in ('brake_level', 'brake_hold_s'))
    return {'yaml': '\n'.join(lines) + '\n'}
