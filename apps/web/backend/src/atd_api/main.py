"""Notebook の loopback API とビルド済み Web UI。"""
from __future__ import annotations

from contextlib import nullcontext
import math
import os
from pathlib import Path
import shutil
import time
from typing import Literal

from fastapi import FastAPI, HTTPException, Query, Request
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict, Field

from atd_processing.geometry import settings as generation_settings
from .jobs import Jobs
from .offline import DEFAULT_INPUTS, build_payload, vgl_exports, vgl_payload
from .store import Store, atomic_json, confined, read_json
from . import transfers
from . import capture as capture_service
from . import landmarks
from . import calibration
from . import planning_replay
from . import occupancy


class Strict(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True)


class CreateMap(Strict):
    id: str
    title: str = ''
    sample: Literal['odaiba'] | None = None


class Generate(Strict):
    revision: int = Field(ge=1)
    kind: str
    settings: dict = Field(default_factory=dict)


class Connection(Strict):
    host: str
    user: str
    port: int = 22
    record_root: str
    map_root: str
    bridge_port: int = 8790


class TransferRequest(Strict):
    expected_connection: Connection | None = None


class DeleteJobHistory(Strict):
    ids: list[str] = Field(min_length=1)


class Relative(TransferRequest):
    relative: str = ''


class PullBatch(TransferRequest):
    relatives: list[str] = Field(min_length=1)


class Push(TransferRequest):
    id: str


class VGL(Strict):
    model_dir: str


class Capture(Strict):
    revision: int = Field(ge=1)
    bag: str | None = None
    model_dir: str | None = None


class MapRevision(Strict):
    revision: int = Field(ge=1)


class Reconstruction(MapRevision):
    integration_distance_m: float = Field(default=occupancy.DEFAULT_INTEGRATION_DISTANCE_M,
                                          gt=0, allow_inf_nan=False)


class DenseReconstruction(Reconstruction):
    depth_source: occupancy.DepthSource = occupancy.DEFAULT_DEPTH_SOURCE
    depth_selection: occupancy.DepthSelection = occupancy.DEFAULT_DEPTH_SELECTION


class CalibrationRun(Strict):
    bag: str
    pose_frame: str | None = Field(default=None, min_length=1)
    map_id: str | None = None
    pose_id: str | None = None
    wheelbase_m: float | None = Field(default=None, gt=0, allow_inf_nan=False)
    reference_run: str | None = None


class AdoptCalibration(Strict):
    revision: int = Field(ge=1)
    run_id: str
    proposal_sha256: str = Field(pattern=r'^[0-9a-f]{64}$')
    fields: list[str] = Field(min_length=1, max_length=4)


class GyroMapping(Strict):
    stationary_start: bool = False
    calibration_id: str | None = Field(default=None, min_length=1, max_length=96)


class Build(Strict):
    gyro_z: GyroMapping | None = None
    extract_landmarks: bool = False
    id: str
    bag: str
    left_image: str = DEFAULT_INPUTS['left_image']
    right_image: str = DEFAULT_INPUTS['right_image']
    left_info: str = DEFAULT_INPUTS['left_info']
    right_info: str = DEFAULT_INPUTS['right_info']
    base_frame: str = DEFAULT_INPUTS['base_frame']
    left_frame: str = DEFAULT_INPUTS['left_frame']
    right_frame: str = DEFAULT_INPUTS['right_frame']


def create_app(record_root=None, result_root=None, static_dir=None):
    app = FastAPI(title='ATD Studio', version='0.1.0')
    # record_root は既存 mount の基底で、bag の保存単位はその rosbags/ 配下。
    store = Store(Path(record_root or os.environ.get('ATD_WEB_RECORD_ROOT', '/data/record')) / 'rosbags',
                  result_root or os.environ.get('ATD_WEB_RESULT_ROOT', '/data/results'))
    app.state.store = store
    app.state.jobs = jobs = Jobs(store)

    @app.exception_handler(ValueError)
    async def invalid(_request, error):
        return JSONResponse(status_code=400, content={'detail': str(error)})

    @app.exception_handler(OSError)
    async def io_error(_request, error):
        return JSONResponse(status_code=503, content={'detail': 'ファイル・外部処理を確認してください: ' + str(error)})

    @app.middleware('http')
    async def local_request(request: Request, call_next):
        host = request.headers.get('host', '').split(':')[0]
        if host not in ('127.0.0.1', 'localhost', 'testserver'):
            return JSONResponse(status_code=403, content={'detail': 'loopback 専用です'})
        origin = request.headers.get('origin')
        if origin and origin not in ('http://' + request.headers.get('host', ''), 'https://' + request.headers.get('host', '')):
            return JSONResponse(status_code=403, content={'detail': '異なる Origin の要求を拒否しました'})
        if request.method in ('POST', 'PUT', 'DELETE', 'PATCH'):
            if request.headers.get('content-type', '').split(';')[0] != 'application/json' and request.headers.get('content-length', '0') != '0':
                return JSONResponse(status_code=415, content={'detail': 'application/json を指定してください'})
            try:
                if int(request.headers.get('content-length', '0')) > 32 * 1024 * 1024:
                    return JSONResponse(status_code=413, content={'detail': '要求が大きすぎます'})
            except ValueError:
                return JSONResponse(status_code=400, content={'detail': 'Content-Length が不正です'})
        response = await call_next(request)
        response.headers['X-Content-Type-Options'] = 'nosniff'
        response.headers['Cache-Control'] = 'no-store'
        response.headers['Referrer-Policy'] = 'same-origin'
        return response

    @app.get('/api/health')
    def health():
        return dict(status='ok', service='atd-web', timestamp=time.time())

    @app.get('/api/config')
    def config():
        return dict(record_root=str(store.record_root), result_root=str(store.result_root), map_root=str(store.maps_root),
                    capabilities=dict(ros=bool(shutil.which('ros2')), ssh=bool(shutil.which('ssh')), scp=bool(shutil.which('scp'))),
                    mapping_defaults=DEFAULT_INPUTS)

    @app.post('/api/simulation/compare')
    def compare_simulation(body: dict):
        # Web venv からもシミュレーターの依存先を同じ checkout の planner に解決する。
        planning_replay._core('atd_planning')
        simulation = planning_replay._core('atd_control', 'simulation')
        return JSONResponse(content=simulation.compare(body))

    @app.get('/api/connection')
    def get_connection():
        return store.connection()

    @app.put('/api/connection')
    def set_connection(body: Connection):
        return store.save_connection(body.model_dump())

    @app.get('/api/records')
    def records():
        return dict(items=store.records())

    @app.get('/api/vgl/exports')
    def vgl_export_options():
        return vgl_exports(store)

    @app.get('/api/calibration/options')
    def calibration_options(bag: str | None = None):
        return calibration.options(store, bag)

    @app.post('/api/calibration/runs')
    def start_calibration(body: CalibrationRun):
        lock = store.lock('analysis:calibration:' + body.reference_run) if body.reference_run else nullcontext()
        with lock:
            payload = calibration.payload(store, body.model_dump(exclude_unset=True))
            return jobs.start('calibration', payload, calibration.resources(payload), '車両校正: ' + payload['bag'])

    @app.get('/api/calibration/runs/{run_id}/candidates')
    def calibration_candidates(run_id: str):
        return calibration.candidates(store, run_id)

    @app.get('/api/calibration/runs/{run_id}/actuator-candidates')
    def calibration_actuator_candidates(run_id: str):
        return calibration.actuator_candidates(store, run_id)

    @app.get('/api/calibration/runs/{run_id}/feedforward.json')
    def calibration_feedforward(run_id: str, proposal_sha256: str):
        return JSONResponse(content=calibration.feedforward_document(store, run_id, proposal_sha256),
                            headers={'Content-Disposition': f'attachment; filename="throttle-ff-{run_id}.json"'})

    @app.get('/api/calibration/runs/{run_id}/{filename}')
    def calibration_artifact(run_id: str, filename: str):
        path = calibration.artifact(store, run_id, filename)
        if filename == 'response.png':
            return FileResponse(path, media_type='image/png')
        media_type = 'application/json' if filename == 'summary.json' else 'text/csv'
        return FileResponse(path, media_type=media_type, filename=filename)

    @app.get('/api/maps')
    def maps():
        from .map_library import gazebo_maps
        with store.lock('maps'):
            return dict(items=store.list_maps(), gazebo_maps=gazebo_maps(store))

    @app.post('/api/maps')
    def create_map(body: CreateMap):
        with jobs.registry():
            jobs.require_available(['map:' + body.id])
            if body.sample == 'odaiba':
                from .sample_map import import_odaiba
                return import_odaiba(store, body.id, body.title)
            return store.create_map(body.id, body.title)

    @app.post('/api/maps/build')
    def build(body: Build):
        payload = build_payload(store, body.model_dump())
        if body.extract_landmarks:
            payload['extract_landmarks'] = True
        resources = ['map:' + body.id, 'ros-domain:93', 'offline-mapping']
        if body.gyro_z is not None:
            resources.append('record:' + body.bag)
        title = '6DoF＋Gyro Z 地図作成' if body.gyro_z else '公式 cuVSLAM 地図作成'
        return jobs.start('map_build', payload, resources, title + ': ' + body.id)

    @app.get('/api/maps/{key}')
    def load_map(key: str):
        return store.load_map(key)

    @app.get('/api/maps/{key}/live-reference')
    def live_reference(key: str):
        return store.live_reference(key)

    @app.put('/api/maps/{key}')
    def save_map(key: str, body: dict):
        with jobs.registry():
            jobs.require_available(['map:' + key])
            return store.save_map(key, body)

    @app.post('/api/maps/{key}/raceline-calibration')
    def adopt_calibration(key: str, body: AdoptCalibration):
        proposal = calibration.reviewed_candidates(store, body.run_id, body.proposal_sha256)
        adoption = calibration.selected_limits(proposal, body.fields)
        with jobs.registry():
            jobs.require_available(['map:' + key])
            return store.apply_raceline_calibration(key, body.revision, adoption)

    @app.delete('/api/maps/{key}/raceline-calibration')
    def remove_calibration(key: str, revision: int):
        with jobs.registry():
            jobs.require_available(['map:' + key])
            return store.apply_raceline_calibration(key, revision, None)

    @app.post('/api/maps/{key}/generate')
    def generate(key: str, body: Generate):
        document = store.load_map(key)
        if body.kind not in ('centerline', 'raceline', 'custom'):
            raise ValueError('未知のライン種別です')
        if document['revision'] != body.revision:
            raise ValueError('地図を保存してから生成してください')
        if not capture_service.ready_document(document):
            raise ValueError('保存地図から点群を取得してからラインを生成してください')
        generation_settings(body.settings)
        return jobs.start('generate', dict(id=key, **body.model_dump()), ['map:' + key], body.kind + ' 生成: ' + key)

    @app.post('/api/maps/{key}/export')
    def export(key: str):
        from .exports import export_map
        with jobs.registry():
            jobs.require_available(['map:' + key])
            return export_map(store, key)

    @app.post('/api/maps/{key}/vgl')
    def vgl(key: str, body: VGL):
        payload = vgl_payload(store, key, body.model_dump())
        return jobs.start('vgl', payload, ['map:' + key, 'ros-domain:93', 'offline-mapping'], '公式 VGL 地図準備: ' + key)

    @app.get('/api/maps/{key}/capture')
    def capture_options(key: str, bag: str | None = None, model_dir: str | None = None):
        result = capture_service.preflight(store, key, bag, model_dir)
        result['landmarks'] = landmarks.status(store.folder(key), store.load_map(key))
        return result

    @app.post('/api/maps/{key}/landmarks')
    def map_landmarks(key: str, body: MapRevision):
        payload = landmarks.payload(store, key, body.revision)
        return jobs.start('landmarks', payload, ['map:' + key, 'offline-mapping'], '保存地図の特徴点を抽出: ' + key)

    @app.post('/api/maps/{key}/capture')
    def capture_map(key: str, body: Capture):
        payload = capture_service.payload(store, key, body.model_dump(exclude_none=True))
        return jobs.start('capture', payload, ['map:' + key, 'ros-domain:94', 'offline-mapping', 'record:' + payload['bag']],
                          '保存地図から点群取得: ' + key)

    @app.get('/api/maps/{key}/cloud')
    def cloud(key: str):
        folder = store.folder(key)
        document = store.load_map(key)
        source = document.get('source', {})
        if not capture_service.ready_document(document):
            return dict(points=[], frame='map', source_count=0, truncated=False, status='pending',
                        trajectory=[], message='保存地図は作成済みです。特徴点を抽出して編集を始めてください')
        relative = source.get('capture_relative')
        cloud_relative = relative + '/cloud.json' if relative else 'hdmap/cloud.json'
        path = confined(folder, cloud_relative, exists=False)
        if not path.is_file():
            return dict(points=[], frame='map', source_count=0, truncated=False, status='unavailable', message='表示用点群は未取得です')
        data = read_json(path)
        all_points = data['points']
        stride = max(1, math.ceil(len(all_points) / 250000))
        source_count = data.get('source_count', len(all_points))
        return dict(points=all_points[::stride], frame='map', source_count=source_count,
                    truncated=source_count > len(all_points[::stride]), status='ready',
                    trajectory=data.get('trajectory', []), provenance=data.get('provenance', {}))

    @app.get('/api/maps/{key}/occupancy')
    def occupancy_status(key: str):
        return occupancy.status(store, key)

    @app.post('/api/maps/{key}/occupancy')
    def occupancy_generate(key: str, body: Reconstruction):
        payload = occupancy.payload(store, key, body.revision, body.integration_distance_m)
        return jobs.start('occupancy', payload, ['map:' + key, f'ros-domain:{occupancy.DOMAIN}', 'offline-mapping'],
                          'Occupancy Grid 作成: ' + key)

    @app.get('/api/maps/{key}/occupancy/image')
    def occupancy_image(key: str):
        saved = occupancy.assets(store.folder(key))
        if saved is None:
            raise HTTPException(status_code=404, detail='Occupancy Grid は未作成です')
        return FileResponse(saved[1], media_type='image/png')

    @app.get('/api/maps/{key}/dense-pointcloud')
    def dense_pointcloud_status(key: str, depth_source: occupancy.DepthSource = occupancy.DEFAULT_DEPTH_SOURCE,
                                depth_selection: occupancy.DepthSelection = occupancy.DEFAULT_DEPTH_SELECTION,
                                integration_distance_m: float = Query(
            occupancy.DEFAULT_INTEGRATION_DISTANCE_M, gt=0, allow_inf_nan=False)):
        return occupancy.dense_status(store, key, integration_distance_m, depth_source, depth_selection)

    @app.post('/api/maps/{key}/dense-pointcloud')
    def dense_pointcloud_generate(key: str, body: DenseReconstruction):
        payload = occupancy.dense_payload(store, key, body.revision, body.integration_distance_m,
                                          body.depth_source, body.depth_selection)
        return jobs.start('dense_pointcloud', payload, ['map:' + key, f'ros-domain:{occupancy.DOMAIN}', 'offline-mapping'],
                          'NDT 用 3D 点群を作成: ' + key)

    @app.get('/api/maps/{key}/dense-pointcloud/file')
    def dense_pointcloud_file(key: str, depth_source: occupancy.DepthSource = occupancy.DEFAULT_DEPTH_SOURCE,
                              depth_selection: occupancy.DepthSelection = occupancy.DEFAULT_DEPTH_SELECTION,
                              integration_distance_m: float = Query(
            occupancy.DEFAULT_INTEGRATION_DISTANCE_M, gt=0, allow_inf_nan=False)):
        saved = occupancy.dense_assets(store.folder(key), integration_distance_m, depth_source, depth_selection)
        if saved is None:
            raise HTTPException(status_code=404, detail='3D 点群地図は未作成です')
        return FileResponse(saved[1], media_type='application/octet-stream', filename=occupancy.PCD)

    @app.post('/api/maps/{key}/cloud')
    def import_cloud(key: str, body: dict):
        # map frame の明示インポートのみ。odom や単位の推測で変換しない。
        if body.get('frame') != 'map' or not isinstance(body.get('points'), list) or len(body['points']) > 1000000:
            raise ValueError('100万点以内の map 座標点群を指定してください')
        for point in body['points']:
            if not isinstance(point, list) or len(point) != 3 or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in point):
                raise ValueError('点群は有限の [x,y,z] メートル座標で指定してください')
        with jobs.registry(), store.lock('map-' + key):
            jobs.require_available(['map:' + key])
            document = store.load_map(key)
            if document.get('source', {}).get('kind') == 'nvidia_offline':
                raise ValueError('NVIDIA 保存地図の点群は「保存地図から点群取得」で準備してください')
            if body.get('revision') != document['revision']:
                raise ValueError('地図 revision が変わりました')
            atomic_json(store.folder(key) / 'hdmap/cloud.json', dict(frame='map', points=body['points'], provenance='explicit_import'))
            document['source']['pointcloud_status'] = 'ready'
            document.update(revision=document['revision'] + 1, updated=time.time())
            atomic_json(store.folder(key) / 'hdmap/map.json', document)
        return document

    def transfer_connection(expected: Connection | None):
        saved = store.connection()
        if expected is not None and expected.model_dump() != saved:
            raise HTTPException(status_code=409, detail='Jetson の接続設定が変更されました。データ転送画面を再読み込みしてください。')
        return transfers.connection(saved)

    @app.post('/api/transfer/browse')
    def browse(body: Relative):
        p = transfer_connection(body.expected_connection)
        return transfers.request(p, 'browse', p['record_root'], body.relative)

    @app.post('/api/transfer/pull')
    def pull(body: Relative):
        p = transfer_connection(body.expected_connection)
        relative = Path(transfers.relative(body.relative)).as_posix()
        if relative == '.':
            raise ValueError('bag ディレクトリを選択してください')
        if confined(store.record_root, relative, False).exists():
            raise ValueError('受信先が既に存在します')
        return jobs.start('pull', dict(connection=p, relative=relative), ['transfer', 'record:' + relative], 'rsync bag 受信: ' + relative)

    @app.post('/api/transfer/pull-batch')
    def pull_batch(body: PullBatch):
        p = transfer_connection(body.expected_connection)
        relatives = []
        for value in body.relatives:
            path = Path(transfers.relative(value))
            if path == Path('.'):
                raise ValueError('bag ディレクトリを選択してください')
            name = path.as_posix()
            if name not in relatives:
                relatives.append(name)
        return jobs.start('pull', dict(connection=p, relatives=relatives),
                          ['transfer', *('record:' + name for name in relatives)],
                          f'rsync bag 一括受信 · {len(relatives)} 件')

    @app.post('/api/transfer/push')
    def push(body: Push):
        p = transfer_connection(body.expected_connection)
        store.load_map(body.id)
        return jobs.start('push', dict(connection=p, id=body.id), ['transfer', 'map:' + body.id], 'SCP 地図送信: ' + body.id)

    @app.get('/api/jobs')
    def job_list():
        return dict(items=jobs.list())

    @app.get('/api/jobs/history')
    def job_history():
        return jobs.history()

    @app.post('/api/jobs/history/delete')
    def delete_job_history(body: DeleteJobHistory):
        return jobs.delete_history(body.ids)

    @app.get('/api/jobs/{key}')
    def job_get(key: str):
        with jobs.registry():
            return jobs.get(key)

    @app.get('/api/jobs/{key}/log')
    def job_log(key: str, offset: int = 0, tail: bool = False, before: int | None = None):
        with jobs.registry():
            return jobs.log(key, offset, tail=tail, before=before)

    @app.get('/api/jobs/{key}/error-report')
    def job_error_report(key: str):
        return jobs.error_report(key)

    @app.post('/api/jobs/{key}/cancel')
    def job_cancel(key: str):
        with jobs.registry():
            return jobs.cancel(key)

    from .localization_validation import router as validation_router
    from .localization_results import router as validation_results_router
    app.include_router(validation_router, prefix='/api')
    app.include_router(validation_results_router, prefix='/api')
    app.include_router(planning_replay.router, prefix='/api')
    from .simulation_benchmark import router as benchmark_router
    app.include_router(benchmark_router, prefix='/api')
    from .gazebo_results import router as gazebo_results_router
    app.include_router(gazebo_results_router, prefix='/api')
    from .speed_replay import router as speed_replay_router
    app.include_router(speed_replay_router, prefix='/api')
    from .speed_tables import router as speed_tables_router
    app.include_router(speed_tables_router, prefix='/api')
    from .auto_calibration import router as auto_calibration_router
    app.include_router(auto_calibration_router, prefix='/api')
    from .manual_drive_replay import router as manual_drive_replay_router
    app.include_router(manual_drive_replay_router, prefix='/api')
    from .camera_calibration import router as camera_router
    app.include_router(camera_router, prefix='/api')
    from .gyro_calibration import router as gyro_router
    app.include_router(gyro_router, prefix='/api')
    from .stereo_bag_diagnostics import router as stereo_diagnostics_router
    app.include_router(stereo_diagnostics_router, prefix='/api')
    from .jetson_bag_diagnostics import router as jetson_diagnostics_router
    app.include_router(jetson_diagnostics_router, prefix='/api')
    from .replay_results import router as replay_results_router
    app.include_router(replay_results_router, prefix='/api')
    from .analysis_results import router as analysis_results_router
    app.include_router(analysis_results_router, prefix='/api')
    from .map_library import router as map_library_router
    from .line_history import router as line_history_router
    app.include_router(line_history_router, prefix='/api')
    app.include_router(map_library_router, prefix='/api')
    from .setup_progress import router as setup_progress_router
    app.include_router(setup_progress_router, prefix='/api')
    from .monitoring import router as monitoring_router
    app.include_router(monitoring_router, prefix='/api')
    from .live_input import router
    app.include_router(router, prefix='/api')
    from .parameter_presets import router as preset_router
    app.include_router(preset_router, prefix='/api')
    static = Path(static_dir or os.environ.get('ATD_WEB_STATIC_DIR', Path(__file__).resolve().parents[3] / 'frontend/dist'))
    if (static / 'index.html').is_file():
        if (static / 'assets').is_dir():
            app.mount('/assets', StaticFiles(directory=static / 'assets'), name='assets')

        @app.get('/favicon.svg')
        def favicon():
            if not (static / 'favicon.svg').is_file():
                raise HTTPException(status_code=404, detail='favicon がありません')
            return FileResponse(static / 'favicon.svg', media_type='image/svg+xml')

        @app.get('/')
        def home():
            return FileResponse(static / 'index.html')
    else:
        @app.get('/')
        def build_required():
            return JSONResponse(status_code=503, content={'detail': 'Web UI のビルドが必要です。./scripts/webui.sh prepare を実行してください'})
    return app


# import だけで /data を作らない。factory=True で uvicorn から起動する。
