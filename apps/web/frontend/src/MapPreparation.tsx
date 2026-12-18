import type { ReactNode } from 'react';
import type { Bag, CaptureOptions, DenseDepthSource, DensePointCloudStatus, DepthSelection, Job, MapDocument, OccupancyStatus } from './types';
import { depthOptions } from './map_workflow';
import { STATUS } from './job_status';
import { Field, Icon, Modal } from './ui';

type StepState = 'complete' | 'ready' | 'blocked' | 'unknown' | 'failed' | 'running';
interface StepProps {
  index: string; name: string; state: StepState; status: string;
  job?: Job; action?: string; onAction?: () => void; disabled?: boolean; detail?: string; downloadHref?: string;
  controls?: ReactNode;
}
function PreparationStep({ index, name, state, status, job, action, onAction, disabled, detail, downloadHref, controls }: StepProps) {
  if (job) {
    state = job.status === 'orphaned' ? 'failed' : 'running';
    status = STATUS[job.status] ?? job.status;
  }
  return <li data-state={state}>
    <div className="preparation-step-heading">
      <span className="preparation-step-index">{index}</span>
      <span className="preparation-step-name">{name}</span>
      <span className="preparation-step-status">{state === 'complete' && <Icon name="check" size={14}/>} {status}</span>
    </div>
    {detail && <p className="preparation-step-detail">{detail}</p>}
    {controls}
    {action && <button type="button" className="button preparation-step-action" disabled={disabled || !!job}
      onClick={onAction}>{action}<Icon name="arrow" size={14}/></button>}
    {downloadHref && <a className="button preparation-step-action" href={downloadHref} download>
      PCD をダウンロード<Icon name="download" size={14}/></a>}
  </li>;
}

interface PreparationProps {
  doc: MapDocument | null; options: CaptureOptions | null; loading: boolean; error: string;
  pointcloudReady: boolean; dirty: boolean; busy: boolean; stageJob?: Job; offlineJob?: Job;
  occupancy: OccupancyStatus | null; onOccupancy: () => void;
  densePointCloud: DensePointCloudStatus | null; onDensePointCloud: () => void;
  denseDepthSource: DenseDepthSource; onDenseDepthSource: (source: DenseDepthSource) => void;
  depthSelection: DepthSelection; onDepthSelection: (selection: DepthSelection) => void;
  integrationDistance: number | null; integrationDistanceText: string; availableDistances: number[];
  onIntegrationDistance: (value: string) => void;
  onBuild: () => void; onVgl: () => void; onCapture: () => void; onLandmarks: () => void; onEdit: () => void; onRefresh: () => void;
}
export function PreparationPanel({ doc, options, loading, error, pointcloudReady, dirty, busy, stageJob, offlineJob,
  occupancy, onOccupancy, densePointCloud, onDensePointCloud, integrationDistance, integrationDistanceText,
  denseDepthSource, onDenseDepthSource, depthSelection, onDepthSelection, availableDistances, onIntegrationDistance,
  onBuild, onVgl, onCapture, onLandmarks, onEdit, onRefresh }: PreparationProps) {
  const workLocked = busy || !!offlineJob;
  const vglReady = options?.vgl_ready === true;
  const checked = !!options && !loading && !error;
  const vglState = !doc ? 'blocked' : error ? 'failed' : !checked ? 'unknown' : vglReady ? 'complete' : 'ready';
  const vglStatus = !doc ? '地図の作成後' : error ? '確認エラー' : !checked ? '確認中' : vglReady ? '準備済み' : '未準備';
  const direct = checked && !!options.landmarks?.ready;
  const gyro = doc?.source?.mapping_options?.gyro;
  const extracted = doc?.source?.pointcloud_method === 'map_extractor';
  const issue = doc?.source?.landmark_issue;
  const directIssue = options?.landmarks?.issue || (typeof issue === 'string' ? issue : undefined);
  const hasEdits = !!doc && (doc.left.length > 0 || doc.right.length > 0 || doc.custom.length > 0);
  const hdmapState = !pointcloudReady ? 'blocked' : hasEdits && !dirty ? 'complete' : 'ready';
  const pcd = densePointCloud?.cloud;
  const association = pcd?.depth_association;
  const downloadQuery = pcd && integrationDistance !== null ? new URLSearchParams({
    integration_distance_m: String(integrationDistance), ...depthOptions(denseDepthSource, depthSelection),
  }) : null;

  return <section className="property-section preparation-panel" aria-label="地図を編集する準備">
    <div className="section-top"><h3>地図を編集する準備</h3>{doc && <button className="icon-button"
      aria-label="地図の準備状態を更新" disabled={loading || busy} onClick={onRefresh}><Icon name="refresh" size={15}/></button>}</div>
    <ol className="preparation-steps">
      <PreparationStep index="01" name="cuVSLAM地図" state={doc ? 'complete' : 'ready'}
        status={doc ? '作成済み' : '未作成'} job={stageJob?.action === 'map_build' ? stageJob : undefined}
        detail={gyro ? `6DoF ＋ Gyro Z · ${gyro.calibration_id ? '保存校正' : '冒頭1秒'} · ${gyro.bias_rad_s.toFixed(7)} rad/s · ${gyro.gyro_intervals.toLocaleString()} / ${(gyro.image_pairs - 1).toLocaleString()} 区間に適用` : undefined}
        action={doc ? '別の地図を作成' : 'rosbag から地図を作成'} onAction={onBuild} disabled={workLocked}/>
      <PreparationStep index="02" name="編集用点群"
        state={pointcloudReady ? 'complete' : !doc ? 'blocked' : !checked ? 'unknown' : direct || vglReady ? 'ready' : 'blocked'}
        status={pointcloudReady ? extracted ? '直接抽出済み' : '取得済み' : !doc ? '地図の作成後' : !checked ? '確認中' : '未取得'}
        job={stageJob?.action === 'landmarks' || stageJob?.action === 'capture' ? stageJob : undefined}
        action={pointcloudReady || !direct ? undefined : '特徴点を直接抽出'} onAction={onLandmarks} disabled={workLocked}
        detail={!doc || pointcloudReady ? undefined : directIssue || (direct ? '保存地図を使います。bag の再生は不要です。' : undefined)}
        controls={doc && !pointcloudReady && checked && vglReady &&
          <button type="button" className="button quiet full" disabled={workLocked} onClick={onCapture}>VGL で再生して取得</button>}/>
      <PreparationStep index="03" name="HDMap編集" state={hdmapState}
        status={!pointcloudReady ? '点群の取得後' : dirty ? '未保存' : hasEdits ? '編集点を保存済み' : '編集可能'}
        action={hasEdits ? '編集を続ける' : '編集を始める'} onAction={onEdit} disabled={busy || !pointcloudReady}/>
      <PreparationStep index="04" name="VGL地図" state={vglState} status={vglStatus}
        job={stageJob?.action === 'vgl' ? stageJob : undefined}
        action={vglState === 'failed' ? '準備状態を再確認' : vglState === 'complete' ? undefined : 'VGL地図を作成'}
        onAction={error ? onRefresh : onVgl} disabled={workLocked || (!error && (!doc || !checked))}
        detail={error || (vglReady ? '別走行での確認には自己位置検証を使います。' : '自己位置検証や再生取得に使います。直接抽出には不要です。')}/>
      <PreparationStep index="05" name="Occupancy Grid（任意）"
        state={occupancy?.overlay ? 'complete' : occupancy?.ready ? 'ready' : doc && !occupancy ? 'unknown' : 'blocked'}
        status={occupancy?.overlay ? '作成済み' : !doc ? '地図の作成後' : !occupancy ? '確認中' : occupancy.ready ? '未作成' : '準備が必要'}
        job={stageJob?.action === 'occupancy' ? stageJob : undefined}
        action={occupancy?.overlay ? undefined : 'Occupancy Grid を作成'} onAction={onOccupancy}
        disabled={workLocked || !occupancy?.ready || integrationDistance === null}
        detail={occupancy?.overlay ? occupancy.overlay.integration_distance_m === undefined
          ? '保存済み Grid · 統合距離の記録なし'
          : `保存済み Grid · 統合距離 ${occupancy.overlay.integration_distance_m} m`
          : occupancy?.issue || '保存画像から深度を推定し、編集用の背景を作ります。'}
        controls={doc && <Field label="Nvblox 統合距離 [m]"
          hint={integrationDistance === null ? '正の距離を入力してください。' : 'Grid・3D 点群の新規作成に適用'}>
          <input type="number" step="any" list="nvblox-saved-ranges" value={integrationDistanceText}
            disabled={workLocked} aria-invalid={integrationDistance === null}
            onChange={event => onIntegrationDistance(event.target.value)}/>
          <datalist id="nvblox-saved-ranges">
            {availableDistances.map(distance => <option key={distance} value={distance}/>)}
          </datalist>
        </Field>}/>
      <PreparationStep index="06" name="NDT 用 3D 点群（任意）"
        state={pcd ? 'complete' : densePointCloud?.ready ? 'ready' : doc && !densePointCloud ? 'unknown' : 'blocked'}
        status={pcd ? '作成済み' : !doc ? '地図の作成後' : !densePointCloud ? '確認中' : densePointCloud.ready ? '未作成' : '準備が必要'}
        job={stageJob?.action === 'dense_pointcloud' ? stageJob : undefined}
        action={pcd ? undefined : '3D 点群を作成'} onAction={onDensePointCloud}
        disabled={workLocked || !densePointCloud?.ready || integrationDistance === null}
        downloadHref={doc && downloadQuery ? `/api/maps/${encodeURIComponent(doc.id)}/dense-pointcloud/file?${downloadQuery}` : undefined}
        controls={doc && <>
          <Field label="NDT 地図の深度ソース">
            <select value={denseDepthSource} disabled={workLocked}
              onChange={event => onDenseDepthSource(event.target.value === 'realsense' ? 'realsense' : 'foundationstereo')}>
              <option value="foundationstereo">FoundationStereo（保存した左右画像）</option>
              <option value="realsense">RealSense D455（記録済み Depth）</option>
            </select>
          </Field>
          {denseDepthSource === 'realsense' && <Field label="NDT に使う Depth 画像"
            hint={depthSelection === 'cuvslam' ? 'キーフレームと時刻差 10 ms 以内の画像を使います。'
              : depthSelection === 'all' ? '最適化済み姿勢が得られる全画像を処理します。時間と空き容量が必要です。'
              : '直前に採用した画像からの移動距離か旋回角が基準に達した画像を使います。'}>
            <select value={depthSelection} disabled={workLocked}
              onChange={event => onDepthSelection(event.target.value as DepthSelection)}>
              <option value="cuvslam">A · cuVSLAM キーフレーム</option>
              <option value="motion_10cm_5deg">B · 10 cm または 5°</option>
              <option value="motion_5cm_2deg">C · 5 cm または 2°</option>
              <option value="all">D · 有効な全画像</option>
            </select>
          </Field>}
        </>}
        detail={pcd ? `${pcd.point_count.toLocaleString()} 点 · ボクセル ${pcd.voxel_size_m} m · 統合距離 ${pcd.integration_distance_m === undefined ? '記録なし' : `${pcd.integration_distance_m} m`}`
          + (association ? ` · ${depthSelection === 'cuvslam' ? 'キーフレーム対応' : 'Depth 採用'} ${association.matched_keyframes.toLocaleString()}/${association.keyframes.toLocaleString()} 枚` : '')
          + (association?.interpolated ? ' · 姿勢補間 ' + association.interpolated + ' 枚' : '')
          : densePointCloud?.issue || (densePointCloud?.reuse_occupancy_mesh
            ? 'Occupancy Grid 作成時のメッシュを XYZ の PCD に変換します。'
            : denseDepthSource === 'realsense'
              ? '元 bag の D455 Depth と保存地図のカメラ姿勢を使います。'
              : '保存画像の深度と地図の姿勢から XYZ の PCD を作成します。')}/>
    </ol>
    {offlineJob && offlineJob.id !== stageJob?.id && <p className="small-note">{offlineJob.title}（{STATUS[offlineJob.status] ?? offlineJob.status}）</p>}
  </section>;
}

interface CaptureModalProps {
  doc: MapDocument; options: CaptureOptions | null; loading: boolean; error: string; bags: Bag[];
  bag: string; modelDir: string; busy: boolean; onBag: (value: string) => void; onModelDir: (value: string) => void;
  onClose: () => void; onRefresh: () => void; onStart: () => void; onVgl: () => void; onTransfer: () => void;
}
export function CaptureModal({ doc, options, loading, error, bags, bag, modelDir, busy, onBag, onModelDir, onClose, onRefresh, onStart, onVgl, onTransfer }: CaptureModalProps) {
  return <Modal title="保存地図から点群を取得" subtitle={`${doc.title} を読み込み、元bagの画像で自己位置を合わせて点群を保存します。`} onClose={onClose}>
    <div className="capture-selection"><div><span>使用するbag</span><strong>{options?.bag || options?.source_bag || doc.source?.bag || '未選択'}</strong></div><div><span>このPCのVGLモデル</span><strong>{options?.model_dir || 'VGL地図の準備後に自動選択'}</strong></div></div>
    <details><summary>bag・モデルを明示的に選び直す</summary><Field label="bag（記録ディレクトリ内）"><select value={bag} disabled={busy} onChange={e => onBag(e.target.value)}><option value="">元bagを自動選択</option>{bags.map(item => <option key={item.id} value={item.id}>{item.id}</option>)}</select></Field><Field label="このPCで作成したモデルの相対パス" hint="空欄ならVGL地図の準備で使用したモデルを使います。"><input value={modelDir} disabled={busy} placeholder={options?.model_dir || 'models/vgl/…'} onChange={e => onModelDir(e.target.value)}/></Field></details>
    <div className="capture-check-heading"><h3>開始前の確認</h3><button className="button quiet small" disabled={loading || busy} onClick={onRefresh}><Icon name="refresh" size={13}/>{loading ? '確認中' : '再確認'}</button></div>
    {loading ? <p className="small-note">地図・元bag・モデルの対応を確認しています…</p> : error ? <p className="inline-note">{error}</p> : options?.ready ? <div className="capture-ready"><Icon name="check" size={17}/>点群取得を開始できます</div> : <ul className="capture-issues">{options?.issues.map((issue, index) => <li key={index}>{issue}</li>)}</ul>}
    {options && !options.vgl_ready && <button className="button full" disabled={busy} onClick={onVgl}>先にVGL地図を準備する<Icon name="arrow" size={15}/></button>}
    {options && !bags.some(item => item.id === (options.bag || options.source_bag)) && <button className="button quiet full" disabled={busy} onClick={onTransfer}>転送画面で元bagを受信する<Icon name="arrow" size={15}/></button>}
    <p className="small-note">VGLの初期姿勢推定と保存地図での自己位置合わせを確認してから点群を保存します。取得中も車両は起動しません。</p>
    <div className="modal-actions"><button className="button primary" disabled={busy || loading || !options?.ready || !!error} onClick={onStart}><Icon name="play" size={16}/>点群の取得を開始</button></div>
  </Modal>;
}
