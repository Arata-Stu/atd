import { useEffect, useState } from 'react';
import { api, bytes } from './api';
import { DeleteAnalysisButton } from './DeleteAnalysisButton';
import { CalibrationCandidates } from './CalibrationCandidates';
import { AutoCalibrationEditor } from './AutoCalibrationEditor';
import { archivedPoses, bagFromHash, calibrationHash, displayedRun, referenceCandidates, topExclusions, wheelbaseMetres } from './calibration';
import type { CalibrationOptions, CalibrationRun } from './calibration';
import { ACTIVE, STATUS } from './job_status';
import type { Bag, Job } from './types';
import { Field, Icon } from './ui';

const stages = [
  { id: 'preflight', title: '入力確認' },
  { id: 'pose', title: 'VO 軌跡' },
  { id: 'analysis', title: '車両応答解析' },
];

function JobProgress({ job, onLog }: { job: Job; onLog: (id: string) => void }) {
  const index = stages.findIndex(item => item.id === job.stage);
  const noSamples = job.result?.outcome === 'no_eligible_samples';
  const complete = ['succeeded', 'completed'].includes(job.status);
  return <section className="content-card calibration-job" aria-label="解析ジョブ">
    <div className="card-heading"><div><h3>{job.title || '車両校正ジョブ'}</h3></div>
      <button className="button small" onClick={() => onLog(job.id)}><Icon name="list" size={15}/>実行ログ</button>
    </div>
    <div className="calibration-card-body">
      <ol className="calibration-stages">{stages.map((stage, i) => <li key={stage.id}
        className={complete || index > i ? 'done' : index === i ? 'current' : ''}
        aria-current={index === i && ACTIVE.has(job.status) ? 'step' : undefined}>{stage.title}</li>)}</ol>
      <p role="status"><strong>{job.cancel_requested && ACTIVE.has(job.status) ? '停止要求中' : noSamples ? '診断結果あり・有効試料 0 件' : STATUS[job.status] || job.status}</strong>
        {job.message && !complete && <span className="calibration-job-message">{job.message}</span>}
        {complete && typeof job.result?.pose_reused === 'boolean' && <span className="calibration-job-message">{job.result.pose_reused ? '既存の VO 軌跡を使用' : 'VO 軌跡を新規生成'} · {String(job.result.pose_id ?? job.result.map_id ?? '')}</span>}
        {complete && typeof job.result?.pose_frame === 'string' && <span className="calibration-job-message">解析に使用した子フレーム · {job.result.pose_frame}</span>}
      </p>
    </div>
  </section>;
}

const exclusionLabels: Record<string, string> = {
  pico_not_synchronized: 'VO と Pico の時刻が合わない',
  ambiguous_pico_clock_epoch: 'Pico の時刻区間を特定できない',
  not_propo_manual: 'プロポ手動モード以外',
  manual_input_invalid: '手動入力が無効',
  rc_invalid: 'プロポ信号が無効',
  pico_disconnected: 'Pico が未接続',
  sbus_lost_or_failsafe: 'S.BUS のフレーム欠落またはフェイルセーフ',
  sbus_stale: 'S.BUS 入力の更新遅延',
  tracking_invalid: 'VO の追跡が無効',
  motion_window_crosses_control_segment: '運動の推定区間が入力の切り替わりをまたぐ',
};

type PicoGyroTurn = {
  start_s: number; end_s: number; duration_s: number; side: 'left' | 'right';
  steering_raw_range: [number, number]; throttle_raw_range: [number, number];
  gyro_yaw_rate_median_rps: number; gyro_heading_change_rad: number;
  vo_motion_samples: number; vo_eligible_samples: number; vo_abs_yaw_difference_median_rps: number | null;
};

function PicoGyroTurns({runId}: {runId: string}) {
  const [open, setOpen] = useState(false);
  const [turns, setTurns] = useState<PicoGyroTurn[] | null>();
  const [error, setError] = useState('');
  useEffect(() => {
    if (!open || turns !== undefined || error) return;
    const request = new AbortController();
    api<{analysis?: {pico_gyro_turns?: PicoGyroTurn[]}}>(
      'calibration/runs/' + encodeURIComponent(runId) + '/summary.json', undefined, 'GET', request.signal)
      .then(report => { if (!request.signal.aborted) setTurns(report.analysis?.pico_gyro_turns ?? null); })
      .catch(e => { if (!request.signal.aborted) setError(e.message); });
    return () => request.abort();
  }, [open, runId, turns, error]);

  return <details className="interval-evidence" onToggle={event => setOpen(event.currentTarget.open)}>
    <summary>Pico 入力とジャイロで確認した旋回{turns ? ` · ${turns.length} 区間` : ''}</summary>
    {open && (error ? <p role="alert">旋回の診断結果を読み込めません。{error}</p>
      : turns === undefined ? <p role="status">読み込み中…</p>
      : turns === null ? <p>この解析結果には旋回診断がありません。同じ bag を再解析すると確認できます。</p>
      : turns.length === 0 ? <p>操舵・スロットルを保ち、同じ方向への回転が持続した区間はありません。</p>
      : <>
        <p>旋回方向と角度はジャイロから求めています。校正値の算出には VO 車速が必要です。</p>
        <div className="candidate-table-wrap"><table aria-label="Pico とジャイロによる旋回区間">
          <thead><tr><th>旋回</th><th>開始〜終了 (ROS 秒)</th><th>継続 (s)</th><th>CH1 raw</th><th>CH2 raw</th>
            <th>ジャイロ Z 中央値 (rad/s)</th><th>旋回角 (°)</th><th>VO 応答採用点 / 運動点</th><th>VO とのヨーレート絶対差の中央値 (rad/s)</th></tr></thead>
          <tbody>{turns.map(turn => <tr key={turn.start_s}>
            <td>{turn.side === 'left' ? '左' : '右'}</td><td>{turn.start_s.toFixed(3)} 〜 {turn.end_s.toFixed(3)}</td>
            <td>{turn.duration_s.toFixed(2)}</td><td>{turn.steering_raw_range.join('–')}</td><td>{turn.throttle_raw_range.join('–')}</td>
            <td>{turn.gyro_yaw_rate_median_rps.toFixed(2)}</td><td>{(Math.abs(turn.gyro_heading_change_rad) * 180 / Math.PI).toFixed(1)}</td>
            <td>{turn.vo_eligible_samples} / {turn.vo_motion_samples}</td><td>{turn.vo_abs_yaw_difference_median_rps?.toFixed(2) ?? '—'}</td>
          </tr>)}</tbody>
        </table></div>
      </>)}
  </details>;
}

function Result({ run, onOpenMap }: { run: CalibrationRun; onOpenMap: (id: string) => void }) {
  const root = '/api/calibration/runs/' + encodeURIComponent(run.id) + '/';
  const [imageError, setImageError] = useState(false);
  const reasons = topExclusions(run);
  return <div className="calibration-result">
    <dl><div><dt>走行 bag</dt><dd>{run.bag}</dd></div><div><dt>応答に使える試料 / 時系列全体</dt>
      <dd>{run.eligible_samples.toLocaleString()} / {run.timeseries_samples.toLocaleString()} 件</dd></div></dl>
    {run.eligible_samples === 0 && <div className="inline-note"><Icon name="info" size={16}/><div>入力と車体運動を対応付けられた試料がありません。
      {reasons.length ? <ul aria-label="主な除外理由">{reasons.map(([reason, count]) => <li key={reason} title={reason}>{exclusionLabels[reason] ?? reason} · {count.toLocaleString()} 件</li>)}</ul>
        : 'summary.json の analysis.coverage.exclusion_reasons で除外理由を確認できます。'}</div></div>}
    <PicoGyroTurns runId={run.id}/>
    <CalibrationCandidates runId={run.id} onOpenMap={onOpenMap}/>
    {imageError ? <p role="alert">応答図を読み込めませんでした。</p> :
      <a className="calibration-plot" href={root + 'response.png'} target="_blank" rel="noreferrer" aria-label="車両応答図を原寸で開く">
        <img src={root + 'response.png'} onError={() => setImageError(true)} alt="プロポ入力、推定速度・加速度、ヨーレートの時系列とスロットル・操舵の応答図"/>
      </a>}
    <div className="button-row wrapping">{['response.png', 'timeseries.csv', 'summary.json'].map(name =>
      <a key={name} className="button" href={root + name} download={name}><Icon name="download" size={14}/>{name}</a>)}</div>
  </div>;
}

export function CalibrationWorkspace({ jobs, onTransfer, onLog, onOpenMap }: {
  jobs: Job[]; onTransfer: () => void; onLog: (id: string) => void; onOpenMap: (id: string) => void;
}) {
  const [bags, setBags] = useState<Bag[] | null>(null);
  const [bag, setBag] = useState(() => bagFromHash(window.location.hash)), [poseId, setPoseId] = useState('');
  const [wheelbaseInput, setWheelbaseInput] = useState<string>(), [reference, setReference] = useState('');
  const [options, setOptions] = useState<CalibrationOptions | null>(null);
  const [selectedRun, setSelectedRun] = useState(''), [submitted, setSubmitted] = useState<Job | null>(null);
  const [revision, setRevision] = useState(0), [submitting, setSubmitting] = useState(false);
  const [recordsError, setRecordsError] = useState(''), [optionsError, setOptionsError] = useState(''), [startError, setStartError] = useState('');
  const [kartTable, setKartTable] = useState<'idle' | 'saving' | 'saved'>('idle');
  const [kartTableError, setKartTableError] = useState('');
  const calibrationJobs = jobs.filter(item => item.action === 'calibration');
  const recordResource = 'record:' + bag;
  const lastJob = bag ? calibrationJobs.find(item => item.resources?.includes(recordResource)) : calibrationJobs[0];
  const job = submitted?.resources?.includes(recordResource)
    ? calibrationJobs.find(item => item.id === submitted.id) ?? submitted : lastJob;
  const completedRunId = typeof job?.result?.run_id === 'string' ? job.result.run_id : '';

  useEffect(() => {
    let current = true;
    setRecordsError('');
    api<{ items: Bag[] }>('records').then(result => { if (current) setBags(result.items); })
      .catch(e => { if (current) setRecordsError(e.message); });
    return () => { current = false; };
  }, [revision]);
  useEffect(() => {
    let current = true;
    setOptionsError('');
    api<CalibrationOptions>('calibration/options' + (bag ? '?bag=' + encodeURIComponent(bag) : ''))
      .then(result => { if (current) setOptions(result); })
      .catch(e => { if (current) { setOptions(null); setOptionsError(e.message); } });
    return () => { current = false; };
  }, [bag, revision, completedRunId]);

  function chooseBag(value: string) {
    window.history.replaceState(null, '', calibrationHash(value));
    setSelectedRun(''); setOptions(null); setBag(value); setPoseId(''); setReference(''); setStartError('');
  }
  const poses = archivedPoses(options?.poses ?? []), runs = options?.runs ?? [];
  const source = poses.length === 1 ? poses[0] : poses.find(item => item.pose_id === poseId);
  const references = options ? referenceCandidates(options) : [];
  const comparison = references.find(item => item.id === reference);
  const run = displayedRun(options, bag, selectedRun, completedRunId);
  const defaultWheelbase = options?.default_wheelbase_m;
  const wheelbase = wheelbaseInput ?? (defaultWheelbase === undefined ? '' : String(defaultWheelbase * 1000));
  const measured = wheelbaseMetres(wheelbase);
  const usesBag = (item: Job) => ACTIVE.has(item.status) && item.resources?.includes(recordResource);
  const bagBusy = calibrationJobs.some(usesBag) || (job && usesBag(job));
  const canStart = !!options && !!bags?.some(item => item.id === bag) && (!poses.length || !!source) &&
    measured !== null && (!reference || !!comparison) && !bagBusy && !recordsError;

  async function start() {
    if (!canStart || submitting) return;
    setStartError(''); setSubmitting(true);
    try {
      const result = await api<Job>('calibration/runs', {
        bag, pose_id: source?.pose_id, wheelbase_m: measured ?? null, reference_run: comparison?.id,
      });
      setSubmitted(result); setSelectedRun('');
    } catch (e) { setStartError((e as Error).message); }
    finally { setSubmitting(false); }
  }

  async function adoptKartTable() {
    setKartTable('saving');
    setKartTableError('');
    try {
      await api('speed/tables/kart-throttle-test', {});
      setKartTable('saved');
    } catch (error) {
      setKartTableError((error as Error).message);
      setKartTable('idle');
    }
  }

  return <div className="content-page calibration-page">
    <div className="page-intro"><div><h2>手動走行の車両校正</h2><p>平面拘束付き VO で後輪軸中央の運動を推定し、プロポ入力と IMU に重ねて応答を調べます。</p></div>
      <button className="button" onClick={() => { setOptions(null); setRevision(value => value + 1); }}><Icon name="refresh" size={16}/>一覧を更新</button>
    </div>
    <div className="calibration-columns">
      <section className="content-card"><div className="card-heading"><h3>走行を解析</h3>
        <button className="button small" onClick={onTransfer}><Icon name="download" size={15}/>Jetson から bag を受信</button></div>
        <form className="calibration-card-body" onSubmit={e => { e.preventDefault(); void start(); }}>
          {recordsError && <p className="inline-note" role="alert">{recordsError}</p>}
          {optionsError && <p className="inline-note" role="alert">{optionsError}</p>}
          <Field label="Notebook の rosbag"><select required value={bag} onChange={e => chooseBag(e.target.value)}>
            <option value="">{bags === null ? (recordsError ? '一覧を取得できません' : '一覧を取得中…') : bags.length ? '走行を選択してください' : '受信済みの bag がありません'}</option>
            {bags?.map(item => <option key={item.id} value={item.id}>{item.id} · {bytes(item.bytes)}</option>)}
          </select></Field>
          {bag && options?.warnings?.map(warning => <p className="inline-note" role="status" key={warning}><Icon name="info" size={16}/>{warning}</p>)}
          {bag && options && (poses.length > 1 ?
            <Field label="再利用する平面拘束付き VO"><select required value={poseId} onChange={e => setPoseId(e.target.value)}>
              <option value="">軌跡を選択してください</option>{poses.map(item => <option key={item.pose_id} value={item.pose_id}>{item.pose_id}</option>)}
            </select></Field> :
            <p className="calibration-pose-note">{source ? `保存済みの平面拘束付き VO を再利用します（${source.pose_id}）。`
              : 'この bag のステレオ画像から平面拘束付き VO を生成します。'}</p>)}
          {source?.pose_frame && <p className="calibration-pose-note">軌跡の子フレームは <code>{source.pose_frame}</code> です。</p>}
          <details className="calibration-optional"><summary>ホイールベース・比較走行（任意）</summary>
            <Field label="ホイールベース (mm)" hint="標準車両の値で等価操舵角を推定します。別車両の実測値に変更でき、空欄で舵角推定を省略できます。"><input type="number" step="any" min="0" value={wheelbase}
              placeholder="前後の車軸間距離" onChange={e => setWheelbaseInput(e.target.value)}/></Field>
            {measured === null && <p className="inline-note">0 より大きい実測値を指定してください。</p>}
            <Field label="比較元の解析結果" hint="別の走行 bag で作成した応答表を、今回の走行で評価します。"><select value={reference} disabled={!bag || !options} onChange={e => setReference(e.target.value)}>
              <option value="">比較しない</option>{references.map(item => <option key={item.id} value={item.id}>{item.bag} · {item.id}</option>)}
            </select></Field>
          </details>
          {startError && <p className="inline-note" role="alert">{startError}</p>}
          <button className="button primary" disabled={!canStart || submitting}><Icon name="play" size={15}/>{submitting ? '受け付け中…' : bagBusy ? 'この走行を解析中' : '解析を開始'}</button>
        </form>
      </section>
      {job && <JobProgress job={job} onLog={onLog}/>}
    </div>
    <section className="content-card calibration-history"><div className="card-heading"><h3>旧 kart の暫定速度 FF 表</h3></div>
      <div className="calibration-card-body">
        <p className="calibration-pose-note">2026-10-23 の throttle_test（1.41–4.74 m/s）。同じモーターと PWM スケールを前提に、Rev6 既定の CH2 raw に換算した表です。</p>
        <button type="button" className="button" disabled={kartTable !== 'idle'} onClick={() => void adoptKartTable()}>
          {kartTable === 'saved' ? 'Notebook に保存済み' : kartTable === 'saving' ? '保存中…' : '旧 kart の表を速度比較に追加'}
        </button>
        {kartTableError && <p className="inline-note" role="alert">{kartTableError}</p>}
      </div>
    </section>
    <section className="content-card calibration-history"><div className="card-heading"><h3>解析結果</h3></div>
      <div className="calibration-card-body">{runs.length > 0 && <Field label="保存済みの解析"><select value={run?.id ?? ''} onChange={e => setSelectedRun(e.target.value)}>
          {!run && <option value="">履歴から選択してください</option>}
          {runs.map(item => <option key={item.id} value={item.id}>{item.id} · {item.bag}</option>)}</select></Field>}
        {run && <DeleteAnalysisButton key={run.id} path={'analysis-results/calibration/' + encodeURIComponent(run.id)}
          detail={`車両校正「${run.bag}」（${run.id}）の応答図・時系列・集計を削除しますか？`}
          onDeleted={() => { setSelectedRun(''); if (reference === run.id) setReference('');
            setOptions(data => data && ({...data, runs: data.runs.filter(item => item.id !== run.id)})); setRevision(n => n + 1); }}/>}
        {run ? <Result key={run.id} run={run} onOpenMap={onOpenMap}/> : <p className="small-note">{optionsError ? '結果一覧を取得できません。「一覧を更新」から再試行してください。' : !options ? '結果一覧を取得中…' : bag ? '選択した bag の解析結果はまだありません。' : '保存済みの解析結果はありません。'}</p>}</div>
    </section>
    <AutoCalibrationEditor measuredWheelbase={wheelbase} analysisRun={run?.id}/>
  </div>;
}
