import { useEffect, useRef, useState } from 'react';
import { api } from './api';
import { Icon } from './ui';
import { streamNames } from './RealSenseMonitor';
import { appendFrame, chartSamples, exceedance, finite, format, metricKey, metricKinds, pipelineOutputs, reception } from './monitoring';
import type { Edge, Frame, Metric, MonitorSession, MonitorTarget, Summary } from './monitoring';
import './monitoring.css';

const sources = { jetson: 'Jetson（SSH）', gazebo: 'Gazebo（Notebook）', notebook: 'Notebook（ローカル）' };

function time(ms: number) {
  return finite(ms) && ms > 0 ? new Date(ms).toLocaleString('ja-JP', {hour12: false}) : '時刻不明';
}

export function CommunicationMonitor({heading, initialTarget}: {heading: React.ReactNode; initialTarget: MonitorTarget}) {
  const [target, setTarget] = useState(initialTarget);
  const [archive, setArchive] = useState(false);
  return <div className="content-page live-page comm-page">
    <div className="page-intro live-toolbar">{heading}
      <div className="button-row wrapping">
        <label>観測先 <select value={target} onChange={e => setTarget(e.target.value as MonitorTarget)}>
          {Object.entries(sources).map(([key, label]) => <option key={key} value={key}>{label}</option>)}
        </select></label>
        <div className="live-view-buttons" role="group" aria-label="通信・性能のデータ">
          <button aria-pressed={!archive} onClick={() => setArchive(false)}>ライブ</button>
          <button aria-pressed={archive} onClick={() => setArchive(true)}>保存記録</button>
        </div>
      </div>
    </div>
    {archive ? <Archive key={target} target={target}/> : <MonitorFeed key={target} target={target}/>}
  </div>;
}

function Archive({target}: {target: MonitorTarget}) {
  const [sessions, setSessions] = useState<MonitorSession[]>([]);
  const [selected, setSelected] = useState('');
  const [reload, setReload] = useState(0);
  const [message, setMessage] = useState('');
  useEffect(() => {
    const controller = new AbortController();
    setMessage('保存記録を検索中…');
    api<{sessions: MonitorSession[]}>('live/monitoring/sessions?target=' + target, undefined, 'GET', controller.signal)
      .then(({sessions}) => {
        if (controller.signal.aborted) return;
        setMessage(sessions.length ? '' : 'この観測先には保存記録がありません。');
        setSessions(sessions);
        setSelected(id => sessions.some(s => s.id === id) ? id : sessions[0]?.id ?? '');
      }).catch(e => { if (!controller.signal.aborted) setMessage(e.message); });
    return () => controller.abort();
  }, [target, reload]);
  const session = sessions.find(s => s.id === selected);
  return <>
    <div className="comm-archive">
      <select aria-label="保存した計測セッション" value={selected} onChange={e => setSelected(e.target.value)} disabled={!session}>
        {!session && <option value="">計測セッション</option>}
        {sessions.map(s => <option key={s.id} value={s.id}>
          {time(s.started_ms)} · {s.profile} · {s.mode} · {s.frames} 件 · {s.id}
        </option>)}
      </select>
      <button className="button" onClick={() => setReload(n => n + 1)}><Icon name="refresh" size={14}/>一覧更新</button>
    </div>
    {message && <div role="status" className="inline-note">{message}</div>}
    {session && <MonitorFeed key={session.id} target={target} session={session}/>}
  </>;
}

interface Report { frame: Frame | null; message?: string; connected?: boolean; total?: number; index?: number }

function MonitorFeed({target, session}: {target: MonitorTarget; session?: MonitorSession}) {
  const [index, setIndex] = useState(0);
  const [total, setTotal] = useState(session?.frames ?? 0);
  const [playing, setPlaying] = useState(false);
  const [report, setReport] = useState<Report>();
  const [history, setHistory] = useState<Frame[]>([]);
  const [refresh, setRefresh] = useState(0);
  const id = session?.id;
  useEffect(() => {
    let cancelled = false;
    let timer: ReturnType<typeof setTimeout>;
    let expiry: ReturnType<typeof setTimeout>;
    let controller: AbortController;
    const params = new URLSearchParams({target});
    if (id) { params.set('session', id); params.set('index', String(index)); }
    const url = 'live/monitoring/' + (id ? 'history?' : 'status?') + params;
    async function load() {
      controller = new AbortController();
      expiry = setTimeout(() => controller.abort(), id ? 10000 : 3500);
      try {
        const response = await api<Report>(url, undefined, 'GET', controller.signal);
        if (cancelled) return;
        const frame = id || response.connected ? response.frame : null;
        if (frame && ![frame.metrics, frame.edges, frame.warnings, frame.diagnostics, frame.camera ?? []].every(Array.isArray)) {
          throw new Error('計測記録の形式を確認できません。');
        }
        if (id && frame && (frame.session !== id || response.index !== index)) {
          throw new Error('記録と選択位置が一致しません。一覧を更新してください。');
        }
        if (id && finite(response.total)) setTotal(response.total);
        setReport({...response, frame});
        if (frame) setHistory(previous => appendFrame(previous, {...frame, edges: []}));
        else { setPlaying(false); setHistory([]); }
      } catch (e) {
        if (cancelled) return;
        setPlaying(false);
        setHistory([]);
        setReport({frame: null, message: controller.signal.aborted ? '応答がタイムアウトしました。' : (e as Error).message});
      } finally {
        clearTimeout(expiry);
        if (!id && !cancelled) timer = setTimeout(load, 1000);
      }
    }
    // スライダーの移動中は最後の位置だけを SSH 経由で取得する。
    if (id) timer = setTimeout(load, 100);
    else void load();
    return () => { cancelled = true; controller?.abort(); clearTimeout(timer); clearTimeout(expiry); };
  }, [target, id, index, refresh]);

  const frame = report?.frame;
  const last = Math.max(0, total - 1);
  const seeking = session && frame && report.index !== index;
  useEffect(() => {
    if (!playing || !frame || seeking) return;
    if (index >= last) { setPlaying(false); return; }
    const timer = setTimeout(() => setIndex(index + 1), 900);
    return () => clearTimeout(timer);
  }, [playing, frame, index, last, seeking]);

  return <>
    {session && <div className="comm-scrub">
      <button className="button" disabled={total < 2} onClick={() => {
        if (!playing && index === last) setIndex(0);
        setPlaying(!playing);
      }}>{playing ? '一時停止' : <><Icon name="play" size={14}/>順次表示</>}</button>
      <button className="button" disabled={!index} onClick={() => { setPlaying(false); setIndex(index - 1); }}>前へ</button>
      <input type="range" aria-label="計測記録の位置" min={0} max={last} value={index}
        onChange={e => { setPlaying(false); setIndex(Number(e.target.value)); }}/>
      <button className="button" disabled={index >= last} onClick={() => { setPlaying(false); setIndex(index + 1); }}>次へ</button>
      <span>{total ? index + 1 : 0} / {total} 件{seeking && '（読込中）'}</span>
    </div>}
    {!frame && <section className="content-card comm-empty" role="status">
      <Icon name={session ? 'folder' : 'live'} size={30}/>
      <h3>{!report ? '計測記録を取得中…' : session ? '記録を読み込めません' : 'ライブ計測を待っています'}</h3>
      {report && <p>{report.message || '新しい統計が届いていません。'}</p>}
      {report && !session && target === 'jetson' && <p>Jetson で bringup の「通信・性能監視」を Light 以上にして起動してください。</p>}
      {report && <button className="button" onClick={() => setRefresh(n => n + 1)}>再取得</button>}
    </section>}
    {frame && <div aria-busy={!!seeking}><ReportView key={frame.session} frame={frame} history={history}
      archive={!!session} message={report?.message}/></div>}
  </>;
}

function ReportView({frame, history, archive, message}: {
  frame: Frame; history: Frame[]; archive: boolean; message?: string;
}) {
  const {metrics, edges, warnings, diagnostics, load, camera} = frame;
  const [selection, select] = useState('');
  const [query, setQuery] = useState('');
  const [graph, setGraph] = useState(false);
  const charts = useRef<HTMLDivElement>(null);
  const search = query.trim().toLowerCase();
  const matches = (...names: string[]) => names.join(' ').toLowerCase().includes(search);
  const filtered = metrics.filter(m => matches(m.node, m.topic, m.name, metricKinds[m.kind]));
  const routes = edges.filter(e => matches(e.publisher, e.subscriber, e.topic, e.transport));
  const outputs = pipelineOutputs(filtered);
  const selected = filtered.find(m => metricKey(m) === selection) ?? outputs.find(m => m.kind === 'output') ??
    outputs[0] ?? filtered[0];
  const drops = metrics.reduce((n, m) => n + (m.dropped ?? 0), 0);
  const nodes = new Set(metrics.map(m => m.node).filter(Boolean)).size;
  const topics = new Set(metrics.map(m => m.topic).filter(Boolean)).size;
  return <div className="comm-report">
    <div className="comm-summary">
      <div>
        <span className={'connection-indicator' + (archive ? '' : ' online')}><i/>{archive ? '保存記録' : 'ライブ'}</span>
        <strong>{frame.mode?.toUpperCase() || 'モード不明'} · {frame.profile}</strong>
        <span title={frame.session}>{time(frame.time_ms)} · #{frame.index + 1}</span>
      </div>
      <dl>
        {!!camera?.length && <div><dt>D455 入力</dt><dd>{camera.length}</dd></div>}
        <div><dt>計測ノード</dt><dd>{nodes}</dd></div>
        <div><dt>計測トピック</dt><dd>{topics}</dd></div>
        <div><dt>計測点</dt><dd>{metrics.length}</dd></div>
        <div><dt>計測破棄</dt><dd className={drops ? 'comm-warn' : ''}>{metrics.length ? drops : '—'}</dd></div>
      </dl>
    </div>
    {load && <div className="comm-load">
      <strong>Jetson 負荷</strong>
      <span>CPU {format(load.cpu_percent, 1)}%</span>
      <span>GPU {format(load.gpu_percent, 1)}%</span>
      <span>RAM {format(load.ram_used_gib)} / {format(load.ram_total_gib)} GiB</span>
      <span>最高温度 {format(load.temperature_c, 1)} °C</span>
      <span>電力 {format(load.power_w, 1)} W</span>
    </div>}
    {[message, ...warnings].filter(Boolean).map((text, i) =>
      <div key={i} role="status" className="inline-note"><Icon name="info" size={16}/>{text}</div>)}
    {drops > 0 && <div className="inline-note">計測バッファで {drops} 件を破棄しました。ROS メッセージの欠損数とは区別してください。</div>}
    {!!camera?.length && <section className="content-card">
      <div className="card-heading"><h3>RealSense D455 · SDK 入口</h3>
        <span>SDK 受信 / 設定 [Hz] · ROS の受信統計は別集計です。</span></div>
      <div className="comm-camera">{camera.map(c => <div key={c.stream}>
        <strong>{streamNames[c.stream] ?? c.stream}</strong>
        <div>{format(c.received_hz, 1)} / {c.expected_hz} Hz</div>
        <small>受信 {c.callback_frames.toLocaleString()} 件</small>
        <small className={c.missing_counter_slots > 0 ? 'comm-warn' : ''}>
          欠番 {c.device_counter_frames ? c.missing_counter_slots.toLocaleString() : '—'}</small>
        <small className={c.device_timestamp_gaps > 0 ? 'comm-warn' : ''}>
          間隔異常 {c.device_timestamp_frames ? c.device_timestamp_gaps.toLocaleString() : '—'}</small>
      </div>)}</div>
      <p className="card-footnote">受信件数、機器番号の欠番と機器時刻の間隔異常はストリーム開始からの累積です。— は未計測です。</p>
    </section>}
    <div className="comm-tools">
      <div role="group" aria-label="計測内容" className="live-view-buttons">
        <button aria-pressed={!graph} onClick={() => setGraph(false)}>計測点・遅延</button>
        <button aria-pressed={graph} onClick={() => setGraph(true)}>通信経路 · {edges.length}</button>
      </div>
      <input type="search" value={query} onChange={e => setQuery(e.target.value)}
        aria-label="ノード・トピック・計測点を絞り込み" placeholder="ノード・トピック・計測点を絞り込み"/>
    </div>
    {graph ? <Routes routes={routes} searching={!!search}/> : selected ? <>
      <div className="comm-charts" ref={charts}>
        <OutputAges metrics={outputs} selected={metricKey(selected)} select={select}/>
        <section className="content-card">
          <div className="card-heading">
            <h3>{selected.name}</h3>
            <span>{selected.node} · PID {selected.pid}</span>
          </div>
          <Trend history={history} metric={selected}/>
          <SummaryTable metric={selected}/>
        </section>
      </div>
      <MetricList metrics={filtered} selected={metricKey(selected)} select={key => {
        select(key);
        charts.current?.scrollIntoView({block: 'nearest'});
      }}/>
    </> : !search && camera?.length ? null : <p className="inline-note">{search ? '該当する計測点はありません。' : '計測対象のノードから統計が届いていません。'}</p>}
    {diagnostics.length > 0 && <section className="content-card comm-diagnostics">
      <h3>診断</h3>
      {diagnostics.map((line, i) => <p key={i}>{line}</p>)}
    </section>}
  </div>;
}

interface MetricSelection { metrics: Metric[]; selected: string; select: (key: string) => void }

function MetricList({metrics, selected, select}: MetricSelection) {
  return <section className="content-card">
    <div className="card-heading"><h3>計測点一覧 · {metrics.length}</h3><span>計測点を選択すると上のグラフを切り替えます。</span></div>
    <div className="comm-scroll">
      <table><thead><tr><th>計測点 / ノード</th><th>区分 / トピック</th><th>受信経路</th>
        <th>件数</th><th>Hz</th><th>MB/s</th><th>経過 P99<br/>ms</th><th>配信遅延 P99<br/>ms</th>
        <th>処理 P99<br/>ms</th><th>周期 σ<br/>ms</th><th>計測破棄</th>
      </tr></thead>
      <tbody>{metrics.map(m => <tr key={metricKey(m)} className={selected === metricKey(m) ? 'comm-active' : undefined}>
        <td><button aria-pressed={selected === metricKey(m)} onClick={() => select(metricKey(m))}>{m.name}</button>
          <small>{m.node}</small></td>
        <td>{metricKinds[m.kind]}<small>{m.topic || '—'}</small></td>
        <td title={m.kind === 'receive' ? 'rclcpp IPC ' + (m.ipc ?? '—') + ' 件 / DDS ' + (m.dds ?? '—') + ' 件' : undefined}>
          {reception(m)}</td>
        <td>{m.count}</td><td>{format(m.hz, 1)}</td><td>{format(finite(m.payload_bps) ? m.payload_bps / 1e6 : null)}</td>
        <td>{format(m.age_ms?.p99)}</td><td>{format(m.delivery_ms?.p99, 3)}</td>
        <td>{format(m.duration_ms?.p99, 3)}</td><td>{format(m.period_ms?.stddev, 3)}</td>
        <td className={m.dropped > 0 ? 'comm-warn' : ''}>{m.dropped ?? '—'}</td>
      </tr>)}</tbody></table>
    </div>
    <p className="card-footnote">経過は元の時刻から計測点まで、配信遅延は DDS の送信元時刻から受信コールバック開始までの時間です。実行待ちも含みます。MB/s は各計測点の処理データ量、— は未計測です。</p>
  </section>;
}

function OutputAges({metrics, selected, select}: MetricSelection) {
  const max = Math.max(0.001, ...metrics.map(m => m.age_ms?.p99 ?? 0));
  return <section className="content-card comm-pipeline">
    <div className="card-heading"><h3>元の時刻から出力まで</h3><span>P99 · ms</span></div>
    <div className="comm-bars">
      {metrics.length ? metrics.map(m =>
        <button key={metricKey(m)} onClick={() => select(metricKey(m))} aria-pressed={selected === metricKey(m)} title={m.node}>
          <span>{m.name}</span>
          <i><b style={{width: ((m.age_ms?.p99 ?? 0) / max * 100) + '%'}}/></i>
          <strong>{format(m.age_ms?.p99)}</strong>
        </button>) : <p>出力時に元の時刻を照合できる計測点がありません。</p>}
    </div>
    <p className="card-footnote">起点は出力ごとに異なります。各行の時間は合算できません。車両指令はホストでの送信までを示します。</p>
  </section>;
}

function SummaryTable({metric}: {metric: Metric}) {
  const rows: [string, Summary | null][] = [['経過', metric.age_ms], ['処理', metric.duration_ms], ['周期', metric.period_ms]];
  if (metric.delivery_ms) rows.push(['配信遅延', metric.delivery_ms]);
  const limited = rows.filter((row): row is [string, Summary] => finite(row[1]?.limit_ms));
  const windows = limited.some(([, stats]) => stats.budget);
  return <>
    <div className="comm-scroll">
      <table className="comm-stats"><thead><tr><th>ms</th><th>件数</th><th>最新</th><th>平均</th><th>最小</th><th>P50</th>
        <th>P95</th><th>P99</th><th>最大</th><th>σ</th></tr></thead>
        <tbody>{rows.map(([name, stats]) => <tr key={name}><th>{name}</th><td>{stats?.count ?? '—'}</td>
          {(['last', 'mean', 'min', 'p50', 'p95', 'p99', 'max', 'stddev'] as const).map(k =>
            <td key={k}>{format(stats?.[k], 3)}</td>)}</tr>)}</tbody>
      </table>
      {!!limited.length && <table className="comm-stats">
        <caption>閾値超過 / 有効件数（超過率） · 受信した集計のみ</caption>
        <thead><tr><th>項目</th><th>閾値</th><th>今回</th>
          {windows && <><th>直近 10 秒</th><th>直近 60 秒</th><th>開始以降</th></>}</tr></thead>
        <tbody>{limited.map(([name, stats]) => <tr key={name}>
          <th>{name}</th><td>{stats.limit_ms} ms</td>
          <td className={stats.exceeded ? 'comm-warn' : ''}>{exceedance(stats)}</td>
          {windows && <><td>{exceedance(stats.budget?.last10)}</td><td>{exceedance(stats.budget?.last60)}</td>
            <td>{exceedance(stats.budget?.session)}</td></>}
        </tr>)}</tbody>
      </table>}
    </div>
    <p className="card-footnote">集計区間 {format(metric.window_ms, 0)} ms · 各区間の有効件数が少ないと P99 は最大値に近づきます。</p>
  </>;
}

function Trend({history, metric}: {history: Frame[]; metric: Metric}) {
  const series = (['age_ms', 'duration_ms', 'delivery_ms'] as const).map(field => chartSamples(history, metricKey(metric), field));
  const max = Math.max(.001, ...series.flatMap(points => points.map(p => p.value ?? 0)));
  const x = (seconds: number) => 52 + (seconds + 60) * 8;
  const y = (value: number) => 100 - value / max * 86;
  return <div className="comm-trend">
    <div><span>経過 P99</span><span>処理 P99</span><span>配信遅延 P99</span> · 直近 60 秒の取得分 [ms]</div>
    <svg viewBox="0 0 550 124" role="img" aria-label="経過時間、処理時間と配信遅延の P99 の推移">
      {[0, .5, 1].map(p => <g key={p}>
        <line x1={x(-60)} x2={x(0)} y1={y(max * p)} y2={y(max * p)}/>
        <text x={46} y={y(max * p) + 4} textAnchor="end">{format(max * p, max < 1 ? 3 : 1)}</text></g>)}
      {[-60, -45, -30, -15, 0].map(t => <text key={t} x={x(t)} y={116} textAnchor="middle">{t} s</text>)}
      {series.map((points, i) => <path key={i} stroke={['#158564', '#286baa', '#ad5d1c'][i]} d={points.map((point, index) => {
        if (point.value === null) return '';
        const previous = points[index - 1];
        const continuous = point.continuous && previous?.value !== null;
        return (continuous ? 'L' : 'M') + x(point.seconds) + ' ' + y(point.value) + 'h.2';
      }).join(' ')}/>)}
      {!series.some(points => points.some(p => p.value !== null)) &&
        <text x={290} y={46} textAnchor="middle">有効なサンプルがありません</text>}
    </svg>
  </div>;
}

function Routes({routes, searching}: {routes: Edge[]; searching: boolean}) {
  if (!routes.length) return <p className="inline-note">{searching ? '一致する通信経路はありません。' : '通信経路の情報はありません。'}</p>;
  return <section className="content-card">
    <div className="card-heading">
      <h3>送信元 → トピック → 受信先</h3><span>{routes.length} 経路</span>
    </div>
    <div className="card-footnote">
      ROS グラフは接続候補を示します。実際の rclcpp IPC 受信は「計測点・遅延」で確認できます。
      DDS の平均遅延は書き込みから受信通知までです。損失は参加者間、再送は送信者ごとの値で、経路間で重複します。
    </div>
    <div className="comm-routes">
      {routes.map((e, index) => <article key={index}>
        <div className="comm-graph">
          <span>{e.publisher || '送信元不明'}</span>
          <div><b>{e.topic || 'トピック不明'}</b>
            <span className="comm-transport" data-transport={e.transport}>{e.transport || 'Unknown'}</span>
            <small>{e.evidence === 'Measured' ? '実測' : e.evidence === 'Predicted' ? '推定' :
              e.evidence === 'ROS graph' ? 'ROS グラフ' : '根拠不明'}</small>
          </div>
          <span>{e.subscriber || '受信先不明'}</span>
        </div>
        <div className="comm-rates">
          <span>平均 {format(e.latency_ms, 3)} ms</span>
          <span>{e.hz_lower_bound && finite(e.hz) && '≥ '}{format(e.hz, 1)} Hz</span>
          <span className={e.lost_packets ? 'comm-warn' : ''}>損失 {e.lost_packets ?? '—'}</span>
          <span className={e.resent_datas ? 'comm-warn' : ''}>再送 {e.resent_datas ?? '—'}</span>
        </div>
        {e.reason && <p>{e.reason}</p>}
      </article>)}
    </div>
  </section>;
}
