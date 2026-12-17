import {useEffect, useState} from 'react';
import {api} from './api';
import {CameraBar, type CameraProps, type CameraSwitch} from './CameraBar';
import {biasOption, observe, usableWindows, type Capture, type GyroWindow, type LiveStatus,
  type Measurement, type Stats, type Summary} from './gyro_session';
import {ACTIVE} from './job_status';
import type {Job} from './types';
import './gyro.css';

const root = 'camera-calibration/gyro/';
type Fit = {stats: Stats; summary?: Summary};
type Candidate = {measurement: Measurement; indices: number[]; summary: Summary; stats: Stats};
const fmt = (value?: number | null, digits=6) => value!=null && Number.isFinite(value) ? value.toFixed(digits) : '—';
const date = (ns: string) => new Date(Number(BigInt(ns)/1000000n)).toLocaleString('ja-JP', {hour12:false});
const temperature = (v: number | null) => v==null ? '記録なし' : fmt(v,1)+' °C';
const axes = ['X 前', 'Y 左', 'Z 上'];

function GyroStats({stats, previous}:{stats: Stats; previous?: Summary}) {
  return <>
    <table className="gyro-stats"><thead><tr><th>車体軸</th><th>平均 [rad/s]</th><th>標準偏差 [rad/s]</th>{previous && <th>平均との差 [rad/s]</th>}</tr></thead>
      <tbody>{axes.map((axis,i)=><tr key={axis}><th>{axis}</th><td>{stats.count?fmt(stats.mean[i]):'—'}</td>
        <td>{stats.count>1?fmt(stats.sd[i]):'—'}</td>{previous && <td>{fmt(stats.mean[i]-previous.stats.mean[i])}</td>}</tr>)}</tbody>
    </table>
    <div className="gyro-metrics">
      <span>標本数 <b>{stats.count.toLocaleString()}</b></span>
      <span>最大間隔 <b>{fmt(stats.max_gap_ms,2)} ms</b></span>
      <span>ピーク <b>{fmt(stats.peak_rad_s,4)} rad/s</b></span>
      <span>ASIC 温度 <b>{temperature(stats.asic_c)}</b></span>
    </div>
    {stats.issues.length>0 && <p className="cam-notice">{stats.issues.join(' ／ ')}</p>}
  </>;
}

function GyroTrends({windows, indices}:{windows: GyroWindow[]; indices: number[]}) {
  const eligible = windows.filter(w=>!w.issues.length);
  if (eligible.length<2) return null;
  return <div className="cam-trends">{axes.map((axis,i)=>{
    const values = eligible.map(w=>w.mean[i]), low = Math.min(...values), high = Math.max(...values);
    return <div key={axis}><strong>{axis}　区間平均 [rad/s]</strong>
      <svg viewBox="0 0 280 56" role="img" aria-label={axis+'の角速度の推移'}>
        {windows.map((w,n)=>{
          if (w.issues.length) return null;
          const x=6+n*268/(windows.length-1), y=high===low?28:49-42*(w.mean[i]-low)/(high-low);
          return <circle key={w.index} cx={x} cy={y} r="3" stroke="#117d66" fill={indices.includes(w.index)?'#117d66':'white'}>
            <title>{fmt(w.offset_s,1)} 秒　{fmt(w.mean[i])} rad/s</title></circle>;
        })}
      </svg>
      <small>{fmt(low)} 〜 {fmt(high)}</small>
    </div>;
  })}</div>;
}

function GyroWindows({windows, indices, disabled, choose}:{
  windows: GyroWindow[]; indices: number[]; disabled: boolean; choose: (indices: number[]) => void;
}) {
  const eligible = usableWindows(windows);
  return <section>
    <div className="cam-title"><h3>1 秒ごとの区間　{indices.length} / {windows.length} 採用</h3>
      <div className="cam-actions">
        <button className="button small" disabled={disabled || indices.length===eligible.length} onClick={()=>choose(eligible)}>条件内をすべて採用</button>
        <button className="button small" disabled={disabled || !indices.length} onClick={()=>choose([])}>すべて解除</button>
      </div>
    </div>
    <GyroTrends windows={windows} indices={indices}/>
    <div className="gyro-windows">
      <table><thead><tr><th>採用</th><th>開始 [秒]</th><th>標本数</th><th>Z 平均 [rad/s]</th><th>Z 標準偏差 [rad/s]</th>
        <th>最大間隔 [ms]</th><th>ASIC [°C]</th><th>判定</th></tr></thead>
        <tbody>{windows.map(w=><tr key={w.index}>
          <th><input type="checkbox" aria-label={w.offset_s+' 秒からの区間を採用'} checked={indices.includes(w.index)}
            disabled={disabled || !!w.issues.length} onChange={e=>choose(e.target.checked?[...indices,w.index].sort((a,b)=>a-b):indices.filter(i=>i!==w.index))}/></th>
          <td>{fmt(w.offset_s,2)}</td><td>{w.count}</td><td>{w.count?fmt(w.mean[2]):'—'}</td><td>{w.count>1?fmt(w.sd[2]):'—'}</td>
          <td>{fmt(w.max_gap_ms,2)}</td><td>{fmt(w.asic_c,1)}</td>
          <td className={w.issues.length?'gyro-rejected':''}>{w.issues.join(' ／ ')||'条件内'}</td>
        </tr>)}</tbody>
      </table>
    </div>
    <small>開始は計測区間の先頭からの秒数です。{eligible.length>=2 && 'グラフは各区間の平均を時刻順に示します。● は採用、○ は未採用です。欠測や動きが検出された区間はグラフから除外します。'}</small>
  </section>;
}

export function GyroWorkspace({live,setLive,setMode,jobs,onJob,onDirty}: CameraProps & CameraSwitch) {
  const [seconds,setSeconds] = useState('5'), [offset,setOffset] = useState('0'), [edge,setEdge] = useState('start');
  const [bags,setBags] = useState<string[]>([]), [bag,setBag] = useState(''), [jobId,setJobId] = useState('');
  const [running,setRunning] = useState(false), [busy,setBusy] = useState(false), [message,say] = useState('');
  const [latest,setLatest] = useState<LiveStatus>(), [elapsed,setElapsed] = useState(0);
  const [measurement,setMeasurement] = useState<Measurement>(), [indices,setIndices] = useState<number[]>([]);
  const [fit,setFit] = useState<Fit>(), [stationary,setStationary] = useState(false);
  const [history,setHistory] = useState<Summary[]>([]), [loadId,setLoadId] = useState('');
  const job = jobs.find(j=>j.id===jobId);
  const locked = busy || !!jobId || running;
  const dirty = !!measurement && indices.length>0 && !fit?.summary;
  const valid = Number.isInteger(+seconds) && +seconds>=1 && +seconds<=(live?8:60)
    && (live || (!!bag && offset!=='' && +offset>=0 && +offset<=86400));
  const [xyz, setXyz] = useState(false);
  const option = fit && stationary ? biasOption(fit.stats, xyz) : '';
  const allowSave = !!option && !locked && !fit?.summary;
  const limits = measurement?.limits;
  const previous = history.find(h=>h.serial && h.serial===measurement?.serial && h.id!==fit?.summary?.id);
  const changed = measurement && (measurement.windows.length!==+seconds ||
    (!live && (measurement.source!==bag || measurement.edge!==edge || measurement.offset_s!==+offset)));

  function refreshBags() {
    return api<{items:{id:string}[]}>('records').then(v=>setBags(v.items.map(b=>b.id).sort().reverse())).catch(e=>say(e.message));
  }
  useEffect(()=>{
    void api<Summary[]>(root+'results').then(setHistory).catch(e=>say(e.message));
    void refreshBags();
  },[]);
  useEffect(()=>{onDirty(dirty); return ()=>onDirty(false)},[dirty,onDirty]);

  function clear() {
    if (dirty && !confirm('未保存のジャイロ計測結果を破棄しますか？')) return false;
    setMeasurement(undefined); setIndices([]); setFit(undefined); setStationary(false);
    setLatest(undefined); setElapsed(0); say('');
    return true;
  }
  function choose(next: number[]) {
    setIndices(next); setFit(undefined); setStationary(false); say('');
  }
  function measured(data: Measurement) {
    setMeasurement(data); choose(usableWindows(data.windows));
  }
  async function start() {
    if (!valid || !clear()) return;
    if (live) {setRunning(true); return}
    setBusy(true);
    try {
      const task = await api<Job>(root+'bag',{bag,edge,offset_s:+offset,seconds:+seconds});
      setJobId(task.id); onJob();
    } catch(e) {say((e as Error).message)} finally {setBusy(false)}
  }

  useEffect(()=>{
    if (!job || ACTIVE.has(job.status)) return;
    const id = job.result?.measurement_id;
    if (typeof id!=='string') {say(job.message || 'ジャイロの抽出に失敗しました。'); setJobId(''); return}
    const ac = new AbortController();
    api<Measurement>(root+'measurements/'+encodeURIComponent(id),undefined,undefined,ac.signal)
      .then(data=>{if (!ac.signal.aborted) measured(data)})
      .catch(e=>{if (!ac.signal.aborted) say(e.message)})
      .finally(()=>{if (!ac.signal.aborted) setJobId('')});
    return ()=>ac.abort();
  },[job?.id,job?.status]);

  useEffect(()=>{
    if (!running) return;
    const ac = new AbortController();
    let capture: Capture | null = null, timer: ReturnType<typeof setTimeout>;
    const deadline = setTimeout(()=>{
      ac.abort(); setRunning(false);
      say('計測がタイムアウトしました。Jetson のジャイロ配信と静的 TF を確認してください。');
    },(+seconds+15)*1000);
    async function poll() {
      try {
        const data = await api<LiveStatus>(root+'live',undefined,undefined,ac.signal);
        if (ac.signal.aborted) return;
        capture = observe(capture,data);
        setLatest(data); setElapsed(Math.min(+seconds,capture?.elapsed??0));
        if (!capture || capture.elapsed<+seconds) {timer=setTimeout(poll,500); return}
        const selection = {session:capture.session, start_ns:capture.first, seconds:+seconds};
        const result = await api<Measurement>(root+'live',selection,undefined,ac.signal);
        if (!ac.signal.aborted) {measured(result); setRunning(false)}
      } catch(e) {
        if (!ac.signal.aborted) {say((e as Error).message); setRunning(false)}
      }
    }
    void poll();
    return ()=>{clearTimeout(timer); clearTimeout(deadline); ac.abort()};
  },[running,seconds]);

  useEffect(()=>{
    if (!measurement || !indices.length || fit) return;
    const ac = new AbortController();
    const timer = setTimeout(()=>{
      api<Fit>(root+'fit',{measurement_id:measurement.measurement_id,indices,stationary:false,save:false},undefined,ac.signal)
        .then(v=>{if (!ac.signal.aborted) setFit(v)}).catch(e=>{if (!ac.signal.aborted) say(e.message)});
    },150);
    return ()=>{clearTimeout(timer); ac.abort()};
  },[measurement,indices,fit]);

  async function save() {
    if (!allowSave || !measurement) return;
    setBusy(true);
    try {
      const value = await api<Fit>(root+'fit',{measurement_id:measurement.measurement_id,indices,save:true,stationary});
      if (!value.summary) throw Error('保存結果を確認できませんでした。');
      const summary = value.summary;
      setFit(value); setHistory(h=>[summary,...h]); setLoadId(summary.id); say('ジャイロの校正候補を保存しました。');
    } catch(e) {say((e as Error).message)} finally {setBusy(false)}
  }
  async function load() {
    if (!clear()) return;
    setBusy(true);
    try {
      const data = await api<Candidate>(root+'results/'+encodeURIComponent(loadId));
      const restored = data.measurement;
      setLive(restored.source==='Live');
      setSeconds(String(restored.windows.length));
      if (restored.source!=='Live') {
        setBag(bags.includes(restored.source)?restored.source:'');
        setEdge(restored.edge??'start'); setOffset(String(restored.offset_s??0));
      }
      setMeasurement(data.measurement); setIndices(data.indices); setFit(data); setStationary(true);
      say('保存した候補を復元しました。');
    } catch(e) {say((e as Error).message)} finally {setBusy(false)}
  }
  async function copy() {
    try {await navigator.clipboard.writeText(option); say('VO 用の引数をコピーしました。')}
    catch {say('コピーできませんでした。表示中の引数を選択してコピーしてください。')}
  }

  return <div className="cam-work gyro-work">
    <CameraBar mode="gyro" live={live} setMode={setMode} setLive={v=>{setLive(v); setSeconds('5')}} locked={locked} clear={clear}>
      <button className="button" disabled={locked || !measurement} onClick={clear}>クリア</button>
      <button className="button primary" disabled={!allowSave} onClick={save}>{fit?.summary?'保存済み':'候補を保存'}</button>
    </CameraBar>
    <section>
      <h3>{live?'Live で静止計測':'rosbag の静止区間を指定'}</h3>
      {!live && <div className="cam-actions">
        <select aria-label="記録" className="gyro-bags" value={bag} disabled={locked} onChange={e=>setBag(e.target.value)}>
          <option value="">Notebook の bag を選択</option>{bags.map(b=><option key={b} value={b}>{b}</option>)}
        </select>
        <button className="button" disabled={locked} onClick={refreshBags}>更新</button>
      </div>}
      <div className="cam-actions">
        {!live && <>
          <label>基準<select disabled={locked} value={edge} onChange={e=>setEdge(e.target.value)}>
            <option value="start">先頭</option><option value="end">末尾</option>
          </select></label>
          <label>基準から<input type="number" min="0" max="86400" step="0.1" value={offset} disabled={locked}
            onChange={e=>setOffset(e.target.value)}/>秒{edge==='start'?'後から':'前まで'}</label>
        </>}
        <label>計測時間<input type="number" disabled={locked} min="1" max={live?8:60} step="1"
          value={seconds} onChange={e=>setSeconds(e.target.value)}/>秒</label>
        {running ? <button className="button" onClick={()=>{setRunning(false);say('計測を中止しました。')}}>計測を中止</button>
          : <button className="button primary" disabled={locked || !valid} onClick={start}>
            {jobId?'抽出中…':live?'計測開始':'ジャイロを抽出'}</button>}
        {running && <><progress value={elapsed} max={+seconds} aria-label="ジャイロ計測の進捗"/><span>{fmt(elapsed,1)} / {seconds} 秒</span></>}
      </div>
      {running ? <p role="status">{latest?.message || (elapsed>0?'車体を動かさずお待ちください。':'ジャイロの配信を待っています。')}</p>
        : <p>{live?'Jetson で D455 のジャイロ配信を有効にし、車体を停止して 1〜8 秒間計測してください。校正板は不要です。':
          '最初または最後のジャイロ標本を基準に、1〜60 秒間を抽出します。動き始める前や停止後の区間を指定してください。'}</p>}
    </section>
    {changed && <p className="cam-notice">計測条件を変更しました。下の結果には再計測後に反映されます。</p>}
    {message && <p role="status" className="cam-notice">{message}</p>}
    <div className="cam-grid">
      <section>
        <div className="cam-title">
          <h3>{running?'直近 1 秒の角速度':'静止時のバイアス'}</h3>
          {measurement && <span>{fit?.summary?'保存済み':'未保存'}　{indices.length} / {measurement.windows.length} 区間</span>}
        </div>
        {running && latest?.latest && <GyroStats stats={latest.latest}/>}
        {measurement && <small>{measurement.source}　 · 　{date(measurement.start_ns)} 〜 {date(measurement.end_ns)}</small>}
        {fit && <>
          <GyroStats stats={fit.stats} previous={previous}/>
          {previous && <small>平均との差は今回の値から同じ個体の保存候補（{date(previous.start_ns)}、ASIC {temperature(previous.stats.asic_c)}）を引いた値です。</small>}
          {!fit.stats.issues.length && <label className="gyro-confirm"><input type="checkbox" checked={stationary} disabled={locked || !!fit.summary}
            onChange={e=>setStationary(e.target.checked)}/>採用したすべての区間で車体が静止していたことを確認しました</label>}
          {option && <div className="cam-actions"><label>VO 用の引数
            <select aria-label="ジャイロ拘束" value={xyz?'xyz':'z'} onChange={e=>setXyz(e.target.value==='xyz')}>
              <option value="z">Z 軸（3DoF・6DoF）</option>
              <option value="xyz">3 軸（6DoF）</option>
            </select></label>
            <code>{option}</code>
            <button className="button small" onClick={copy}>引数をコピー</button></div>}
        </>}
        {!fit && !running && <p>{!measurement?'静止時の各軸の角速度を平均し、車体座標でのバイアスを求めます。':
          !indices.length?'採用できる区間を選択してください。条件を満たす区間がない場合は、計測範囲を変えてください。':
          message?'選択を変更して再計算できます。':'採用区間を集計しています…'}</p>}
        <small>Z 軸のみの 6DoF 評価では --dof 6 を別途指定してください。保存してもカメラや走行設定には自動適用されません。</small>
      </section>
      <section>
        <h3>計測条件</h3>
        {(measurement || running) && <p>個体番号　{(running?latest?.serial:measurement?.serial) || '不明'}</p>}
        {measurement && <p>{measurement.topic}<br/>{measurement.frame} → base_link</p>}
        <p>ジャイロだけでは一定速度の移動を判別できません。保存前に静止を確認してください。</p>
        <details><summary>採用条件と温度について</summary>
          {limits ? <p>1 秒あたり {limits.min_samples} 標本以上、最大間隔 {limits.gap_ms} ms 以下、各軸の標準偏差 {limits.sd_rad_s} rad/s 以下、角速度の大きさ {limits.peak_rad_s} rad/s 以下。各軸の区間平均の差は最大 {limits.mean_span_rad_s} rad/s です。</p>
            : <p>標本数、最大間隔、各軸のばらつき、角速度のピーク、区間ごとの平均値の差を調べます。</p>}
          <p>温度はカメラの ASIC の診断値です。IMU 素子温度は取得できません。温度補正は行いません。</p>
        </details>
      </section>
    </div>
    {measurement && <GyroWindows windows={measurement.windows} indices={indices} disabled={locked} choose={choose}/>}
    <section>
      <div className="cam-actions">
        <h3>保存した候補</h3>
        <select aria-label="保存した候補" disabled={locked} value={loadId} onChange={e=>setLoadId(e.target.value)}>
          <option value="">履歴から選択</option>{history.map(h=><option key={h.id} value={h.id}>
            {date(h.start_ns)} · {h.serial||'個体不明'} · Z {fmt(h.stats.mean[2])} rad/s · {temperature(h.stats.asic_c)} · {h.source}
          </option>)}
        </select>
        <button className="button" disabled={!loadId || locked} onClick={load}>区間と結果を復元</button>
        {loadId && <a download={loadId+'.json'} href={'/api/'+root+'results/'+encodeURIComponent(loadId)}>JSON を取得</a>}
      </div>
    </section>
  </div>;
}
