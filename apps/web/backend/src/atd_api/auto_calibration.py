"""Validate measured actuator points and export the Jetson calibration file."""
from decimal import Decimal

from fastapi import APIRouter, Request
from pydantic import BaseModel, ConfigDict, Field

from .live_input import call
from .planning_replay import _core
from .speed_tables import HASH, _save_table, load_table

router = APIRouter()


class CalibrationInput(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True, allow_inf_nan=False)


class SteeringPoint(CalibrationInput):
    angle_deg: float
    servo_us: int


class ThrottlePoint(CalibrationInput):
    ch2_raw: int
    esc_us: int


class NormalizeTable(CalibrationInput):
    proposal_sha256: str = Field(pattern=HASH)
    forward_throttle: list[ThrottlePoint] = Field(min_length=2, max_length=50)
    forward_us: int = Field(ge=1000, lt=1500)


@router.post('/speed/tables/normalize')
def normalize_table(request: Request, body: NormalizeTable):
    from atd_processing.normalized_ff import normalize_feedforward

    store = request.app.state.store
    source = load_table(store, body.proposal_sha256)
    _core('atd_vehicle_interface', 'auto_calibration')
    curve = sorted((p.model_dump() for p in body.forward_throttle), key=lambda p: p['ch2_raw'])
    if min(p['esc_us'] for p in curve) < body.forward_us:
        raise ValueError('収録時の前進端より小さい ESC PWM が含まれています')
    return _save_table(store, normalize_feedforward(source, curve, forward_us=body.forward_us))


class ThrottleMinimum(CalibrationInput):
    reference_forward_us: int
    start_min: float
    sustain_min: float


class CalibrationExport(CalibrationInput):
    throttle: ThrottleMinimum | None = None
    steering: list[SteeringPoint] = Field(min_length=3, max_length=50)
    forward_throttle: list[ThrottlePoint] = Field(default_factory=list, min_length=2, max_length=50)
    brake_level: float
    brake_hold_s: float
    proposal_sha256: str | None = Field(default=None, pattern=HASH)
    max_speed_mps: float | None = Field(default=None, gt=0)


@router.post('/calibration/auto-drive')
def export_auto_drive(request: Request, body: CalibrationExport):
    speed = _core('atd_control', 'speed')
    calibration = _core('atd_vehicle_interface', 'auto_calibration')
    doc = dict(schema='atd.auto_drive.v1', **body.model_dump(exclude={'proposal_sha256', 'max_speed_mps'}, exclude_none=True))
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
        if table.normalized:
            doc.pop('forward_throttle')
        else:
            raw, _ = reviewed.throttle
            if bounds[0] < raw[0] or bounds[-1] > raw[-1]:
                raise ValueError(f'速度上限までに必要な CH2 raw {bounds[0]:g}〜{bounds[-1]:g} を実測点がカバーしていません')

    # This format contains only a fixed schema name and validated finite numbers.
    lines = ['schema: atd.auto_drive.v1', 'steering:']
    lines.extend(f"  - {{angle_deg: {Decimal(str(p['angle_deg'])):f}, servo_us: {p['servo_us']}}}"
                 for p in doc['steering'])
    if 'forward_throttle' in doc:
        lines.append('forward_throttle:')
        lines.extend(f"  - {{ch2_raw: {p['ch2_raw']}, esc_us: {p['esc_us']}}}" for p in doc['forward_throttle'])
    if 'throttle' in doc:
        lines.append('throttle:')
        lines.extend(f'  {key}: {value}' for key, value in doc['throttle'].items())
    lines.extend(f'{key}: {doc[key]}' for key in ('brake_level', 'brake_hold_s'))
    return {'yaml': '\n'.join(lines) + '\n'}


class YamlInput(CalibrationInput):
    yaml_text: str = Field(min_length=1, max_length=32768)


def _read_yaml(text):
    _core('atd_control', 'speed')
    calibration = _core('atd_vehicle_interface', 'auto_calibration')
    try:
        doc = calibration.read_calibration_yaml(text)
        if (not isinstance(doc, dict) or doc.pop('schema', None) != 'atd.auto_drive.v1'
                or set(doc) - {'steering', 'forward_throttle', 'throttle', 'brake_level', 'brake_hold_s'}):
            raise ValueError('atd.auto_drive.v1 の校正ファイルを指定してください')
        measurements = CalibrationExport.model_validate(doc)
    except (RecursionError, ValueError, OverflowError) as error:
        raise ValueError('車両校正 YAML の形式または数値が不正です') from error
    calibration.validate_measurements(dict(schema='atd.auto_drive.v1', **doc), normalized='forward_throttle' not in doc)
    return measurements.model_dump(exclude_unset=True)


@router.post('/calibration/read-auto-drive')
def read_auto_drive(body: YamlInput):
    return _read_yaml(body.yaml_text)


class DriveFiles(YamlInput):
    instance_id: str = Field(min_length=1, max_length=256)
    revision: str = Field(pattern=HASH)
    proposal_sha256: str = Field(pattern=HASH)
    max_speed_mps: float = Field(gt=0)


@router.get('/vehicle/drive-files')
def drive_files(request: Request):
    return call(request, '/vehicle/drive-files')


@router.post('/vehicle/drive-files')
def save_drive_files(request: Request, body: DriveFiles):
    doc = CalibrationExport(**_read_yaml(body.yaml_text), proposal_sha256=body.proposal_sha256,
                            max_speed_mps=body.max_speed_mps)
    checked = export_auto_drive(request, doc)['yaml']
    if checked != body.yaml_text:
        raise ValueError('校正のプレビューが変わりました。もう一度 YAML を作成してください')
    table = load_table(request.app.state.store, body.proposal_sha256)
    result = call(request, '/vehicle/drive-files', 'POST',
                  dict(instance_id=body.instance_id, revision=body.revision, yaml=checked, table=table))
    if (result.get('saved') is not True or result.get('proposal_sha256') != body.proposal_sha256
            or result.get('identity', {}).get('instance_id') != body.instance_id):
        raise ValueError('Jetson の配置結果が確認できません。保存状態を再取得してください')
    return result
