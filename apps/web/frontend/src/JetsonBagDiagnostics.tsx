import { useEffect, useMemo, useState } from 'react';
import { api } from './api';
import { ACTIVE, STATUS } from './job_status';
import type { Job } from './types';

const endpoint = 'jetson-bag-diagnostics';
const metrics = [
  {key:'ram_percent', label:'RAM 使用率', unit:'%', color:'#146a54'},
  {key:'ram_cached_gib', label:'RAM キャッシュ', unit:'GiB', color:'#326fbb'},
  {key:'swap_used_gib', label:'Swap 使用量', unit:'GiB', color:'#8050a8'},
  {key:'cpu_percent', label:'CPU 使用率', unit:'%', color:'#99601b'},
  {key:'gpu_percent', label:'GPU 使用率', unit:'%', color:'#267477'},
] as const;

type Metric = typeof metrics[number]['key'];
type Point = [time: number, value: number, segment: number];
type Report = {duration_s: number; topic: string} & (
  {status: 'absent' | 'unsupported'} |
  {status: 'ready'; samples: number; invalid: number; series: Record<Metric, Point[]>}
);

const width = 800;
const height = 72;

function clock(seconds: number) {
  const time = Math.floor(seconds + 1e-6);
  const parts = [Math.floor(time / 3600), Math.floor(time / 60) % 60, time % 60];
  return parts.slice(time >= 3600 ? 0 : 1).map(part => String(part).padStart(2, '0')).join(':');
}

function nearest(points: Point[], time: number) {
  let low = 0, high = points.length;
  while (low < high) {
    const mid = (low + high) >>> 1;
    if (points[mid][0] < time) low = mid + 1;
    else high = mid;
  }
  const after = points[low], before = points[low - 1];
  if (after && Math.abs(after[0] - time) < 1e-6) return after;
  if (!before || !after || before[2] !== after[2]) return undefined;
  return time - before[0] <= after[0] - time ? before : after;
}

function BagLoadPlots({report}: {report: Extract<Report, {status:'ready'}>}) {
  const [time, setTime] = useState<number | null>(null);
  const duration = report.duration_s;
  const x = (seconds: number) => 2 + seconds / (duration || 1) * (width - 4);
  const plots = useMemo(() => metrics.map(metric => {
    const points = report.series[metric.key];
    const peak = points.reduce<Point | undefined>((max, point) => !max || point[1] > max[1] ? point : max, undefined);
    const top = metric.unit === '%' ? 100 : Math.max(0.5, Math.ceil((peak?.[1] ?? 0) * 2) / 2);
    const path = points.map(([seconds, value, segment], index) => {
      const y = height - 3 - value / top * (height - 6);
      const coord = `${x(seconds).toFixed(2)} ${y.toFixed(2)}`;
      return segment === points[index - 1]?.[2] ? `L${coord}` : `M${coord}h.5`;
    }).join(' ');
    return {metric, points, peak, top, path};
  }), [report, duration]);

  return <>
    <p className="small-note">bag開始から {clock(duration)} · 有効 {report.samples.toLocaleString()} 件
      {report.invalid > 0 && ` · 読み取れないサンプル ${report.invalid.toLocaleString()} 件`}</p>
    <div className="jetson-bag-cursor">
      <label htmlFor="jetson-bag-time">比較する時刻</label>
      <input id="jetson-bag-time" type="range" min={0} max={duration} step={Math.min(0.1, duration || 0.1)}
        value={time ?? 0} disabled={!duration} onChange={event => setTime(Number(event.target.value))}/>
      <output htmlFor="jetson-bag-time">{time === null ? '—' : clock(time)}</output>
    </div>
    <div className="jetson-bag-plots">
      {plots.map(({metric, points, peak, top, path}) => {
        const point = time === null ? undefined : nearest(points, time);
        const format = (value: number) => `${value.toFixed(metric.unit === '%' ? 1 : 2)} ${metric.unit}`;
        return <figure key={metric.key}>
          <figcaption><strong>{metric.label}</strong>
            <span>{!peak ? '記録なし' : `最大 ${format(peak[1])} · ${clock(peak[0])}`}
              {time !== null && peak && (point ? ` ｜ ${format(point[1])} @ ${clock(point[0])}` : ' ｜ 観測なし')}</span>
          </figcaption>
          <div className="jetson-bag-chart">
            <div className="jetson-bag-scale"><span>{top} {metric.unit}</span><span>0</span></div>
            <svg viewBox={`0 0 ${width} ${height}`} preserveAspectRatio="none" role="img" aria-label={`${metric.label}の時系列`}
              onPointerDown={event => {
                if (!duration) return;
                const rect = event.currentTarget.getBoundingClientRect();
                const position = ((event.clientX - rect.left) / rect.width * width - 2) / (width - 4);
                setTime(Math.max(0, Math.min(duration, position * duration)));
              }}>
              <path className="jetson-bag-gridline" d="M2 36H798 M201 0V72 M400 0V72 M599 0V72"/>
              {path && <path className="jetson-bag-line" stroke={metric.color} d={path}/>}
              {time !== null && <line className="jetson-bag-marker" x1={x(time)} x2={x(time)} y1={0} y2={height}/>}
            </svg>
          </div>
        </figure>;
      })}
      <div className="jetson-bag-axis" aria-label="bag開始からの経過時刻">
        {Array.from({length: duration > 0 ? 5 : 1}, (_, index) => <span key={index}>{clock(duration * index / 4)}</span>)}
      </div>
    </div>
  </>;
}

export function JetsonBagDiagnostics({bag, jobs, onLog}: {bag: string; jobs: Job[]; onLog: (id: string) => void}) {
  const [submitted, setSubmitted] = useState<Job | null>(null);
  const [report, setReport] = useState<Report | null>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');
  const latest = jobs.find(job => job.action === 'jetson_bag_diagnostics' && job.resources?.includes('record:' + bag));
  const job = (submitted && jobs.find(job => job.id === submitted.id)) ?? submitted ?? latest;
  const active = Boolean(job && ACTIVE.has(job.status));
  const finished = job?.status === 'succeeded' ? job.id : null;
  useEffect(() => {
    const abort = new AbortController();
    api<{report: Report | null}>(endpoint + '?' + new URLSearchParams({bag}), undefined, undefined, abort.signal)
      .then(result => { if (!abort.signal.aborted) setReport(result.report); })
      .catch(e => { if (!abort.signal.aborted) setError(e.message); });
    return () => abort.abort();
  }, [bag, finished]);

  async function run() {
    setBusy(true);
    setError('');
    try { setSubmitted(await api<Job>(endpoint, {bag})); }
    catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }

  return <section className="jetson-bag-diagnostics" aria-label="Jetson 負荷解析">
    <div className="drive-bag-choice">
      <h4>Jetson 負荷解析</h4>
      <button className="button small" disabled={busy || active} onClick={() => void run()}>
        {busy || active ? '解析中…' : report ? '再解析' : 'bag 全体を解析'}</button>
    </div>
    {error && <p role="alert">{error}</p>}
    {job && <p role="status">{STATUS[job.status] ?? job.status} {job.message}
      {' '}<button className="button small" onClick={() => onLog(job.id)}>ログ</button></p>}
    {report?.status === 'absent' && <p>{report.topic} が収録されていません。</p>}
    {report?.status === 'unsupported' && <p>{report.topic} の型または保存形式に対応していません。</p>}
    {report?.status === 'ready' && (report.samples > 0 ? <BagLoadPlots report={report}/> : <p>表示できるjtopサンプルがありません。</p>)}
  </section>;
}
