import { lazy, memo, Suspense, useMemo, useState } from 'react';
import { breakdown, explain, limits } from './ftg_diagnostics';
import type { FtgEvent, FtgSample, LiveStatus } from './workspace_types';
import { clockText } from './live_timing';
import {analyse} from './ftg_depth';
import {DepthFilterInfo, DepthInfo, DepthViewer, modes} from './FtgDepth';
import {FtgTuning} from './FtgTuning';
import './ftg_preview.css';

const FtgFloor = lazy(()=>import('./FtgFloor').then(module=>({default:module.FtgFloor})));
const labels = {waiting_input:'入力待ち', blocked:'通過可能な進路なし', tracking_gap:'進路を選択'};

const TopView = memo(function TopView({data, event}: {data: FtgSample; event?: FtgEvent}) {
  const {grid, occupied, trajectory, center_target} = data;
  const scale = 100, left = 32, top = 24;
  const width = grid.columns * grid.cell_m * scale, height = grid.rows * grid.cell_m * scale;
  const x = (y: number) => left + width - (y - grid.y_min_m) * scale;
  const y = (x: number) => top + height - (x - grid.x_min_m) * scale;
  const cell = grid.cell_m * scale;
  const cells = occupied.map(index => {
    const px = left + width - (index % grid.columns + 1) * cell;
    const py = top + height - (Math.floor(index / grid.columns) + 1) * cell;
    return `M${px.toFixed(1)},${py.toFixed(1)}h${cell.toFixed(1)}v${cell.toFixed(1)}h-${cell.toFixed(1)}Z`;
  }).join(' ');
  const {body, tuning, gap, comparison} = data;
  const side = (tuning?.[0] ?? 0)/1000, end = (tuning?.[1] ?? 0)/1000;
  const route = (points:number[][]) => [[0, 0], ...points].map(([front, lateral]) => `${x(lateral)},${y(front)}`).join(' ');
  return <svg viewBox={`0 0 ${left + width + 20} ${top + height + 17}`}
    role="img" aria-label="車体基準のFTG選択経路と障害物">
    <rect className="ftg-field" x={left} y={top} width={width} height={height}/>
    {[-1.5, -1, -.5, 0, .5, 1, 1.5].map(lateral => <line key={lateral} x1={x(lateral)} x2={x(lateral)}
      y1={top} y2={top + height} className="ftg-gridline"/>)}
    {[0, .5, 1, 1.5, 2].map(front => <g key={front}>
      <text x={left - 5} y={y(front)} textAnchor="end" dominantBaseline="central">{front}</text>
      <line x1={left} x2={left + width} y1={y(front)} y2={y(front)} className="ftg-gridline"/>
    </g>)}
    <text x={left - 5} y={top - 7} textAnchor="end">m</text>
    <text x={x(0)} y={top - 8} textAnchor="middle">前方 ↑</text>
    {!event && <><path className="ftg-obstacles" d={cells}/>
    {body && tuning && <>
      <rect x={x(body[0]/2+side)} y={y(body[1]+end)} width={(body[0]+2*side)*scale}
        height={(body[1]+body[2]+2*end)*scale} fill="#dd991f22" stroke="#ae6a06" strokeDasharray="3 2"/>
      <rect x={x(body[0]/2)} y={y(body[1])} width={body[0]*scale} height={(body[1]+body[2])*scale}
        fill="#3975a73d" stroke="#225580" rx={2}/>
    </>}
    {gap && <g stroke="#126786" strokeWidth={1.4}>
      <path d={`M${x(gap[1])},${y(gap[0])}H${x(gap[2])}m0,-4v8M${x(gap[1])},${y(gap[0])-4}v8`}/>
      <title>直進断面の観測幅 {Math.round((gap[2]-gap[1])*1000)} mm</title>
    </g>}
    {trajectory.length > 0 && <polyline className="ftg-route" points={route(trajectory)}/>}
    {!!comparison?.trajectory.length && <polyline fill="none" stroke="#8a42c1" strokeDasharray="5 3"
      strokeWidth={2.4} points={route(comparison.trajectory)}/>}
    {center_target && <circle className="ftg-center" cx={x(center_target[1])} cy={y(center_target[0])} r={5}/>}
    </>}
    {(event || data).diagnostics?.rejected.map((row, index) => {
      if (row[0] === 'horizon') return null;
      const [kind, front, side, z] = row;
      const px = x(side), py = y(front);
      if (px < left || px > left + width || py < top || py > top + height) return null;
      return <g key={index} transform={`translate(${px} ${py})`}>
        <title>{limits[kind].label} · 前 {front.toFixed(2)} m · 左 {side.toFixed(2)} m · 高さ {z.toFixed(2)} m</title>
        {kind === 'obstacle' && <circle r={7} fill="#be3b3122" stroke="#be3b31"/>}
        <circle r={4} fill={limits[kind].color} stroke="white" strokeWidth={.8}/>
        <path d="M-1.6 -1.6L1.6 1.6M-1.6 1.6L1.6 -1.6" stroke="white" strokeWidth={1}/>
      </g>;
    })}
    <path className="ftg-axle" d={`M${x(0)},${y(.08)}l-6,12h12z`}/>
    <text x={left} y={top + height + 13}>左</text>
    <text x={left + width} y={top + height + 13} textAnchor="end">右</text>
  </svg>;
});

export function FtgPreview({instance, data, frame, depthFrame, connected, enabled, expired, floorExpired, driveExpired}: {
  instance?:string; depthFrame?: FtgSample | null;
  data?: LiveStatus['ftg']; frame: FtgSample | null; connected: boolean; enabled: boolean;
  expired: boolean; floorExpired: boolean; driveExpired: boolean;
}) {
  const [editor, setEditor] = useState<{instance:string; initial:number[]}>();
  const [view, setView] = useState<'live'|'stop'|'loss'>('live');
  const [mode, setMode] = useState<keyof typeof modes>('scan');
  const live = connected && enabled && data?.available;
  const current = live && !expired ? data.current : null;
  const drive = live && !driveExpired ? data.drive : null;
  const loss = live && current ? data.loss : null;
  const stop = drive?.decision;
  const event = (view === 'stop' ? stop : view === 'loss' ? loss : null) ?? undefined;
  const state = current ? labels[current.state] : !enabled ? '表示停止' : !connected ? 'Jetson 未接続' :
    data?.available ? '新しいFTGデータを待っています' : data ? 'FTGの配信元を特定できません' : 'FTGの配信を待っています';
  const historical = frame && (!current || current.state === 'waiting_input');
  const visual = event ? current ?? frame : historical ? frame : current;
  const hasDepth = current ? current.depth_enabled : depthFrame?.depth_enabled;
  const d = depthFrame?.depth;
  const panel = !event && hasDepth ? (mode==='imu' && !d?.floor_imu ? 'floor' : mode) : 'plan';
  const floorView = panel==='floor' || panel==='imu';
  const floorLive = !!live && !floorExpired;
  const floorSample = floorLive && data?.current?.depth ? data.current : null;
  const reading = floorView ? null : event ?? current;
  const diag = reading?.diagnostics;
  const reasons = breakdown(diag);
  const waiting = reading?.state === 'waiting_input';
  const showCounts = diag && !waiting;
  const active = event ? view : 'live';
  const oldDepth = floorView ? !floorSample || floorSample.depth?.stamp_s !== d?.stamp_s :
    !current?.depth || current.stamp_s !== depthFrame?.stamp_s;
  const analysis = useMemo(()=> d && panel !== 'plan' ? analyse(d) : null, [d, panel === 'plan']);
  const depthTime = d ? clockText(d.stamp_s) : '';
  const editing = editor && editor.instance === instance ? editor : undefined;
  return <section className="content-card ftg-preview" aria-label="地図なしFTGモニター">
    <div className="card-heading"><h3>FTG 局所経路</h3><span role="status">
      {floorView && live ? (oldDepth ? '床面校正 · Depth 更新待ち' : '床面校正 · Depth 観測中') : '現在 · '+state}</span>
      {instance && (!floorView || editing) && <button className="button small" aria-expanded={!!editing} disabled={!editing && !current?.tuning}
        onClick={()=>{if(editing) setEditor(undefined); else if(current?.tuning) {
          setEditor({instance,initial:current.tuning}); setView('live'); setMode('plan');
        }}}>{editing?'調整を閉じる':'FTG 調整'}</button>}</div>
    <div className="ftg-drive-line">
      <div><b>走行側</b> {drive?.message || (!enabled ? '表示停止' : !connected ? '未接続' :
        data?.drive_available ? '状態の更新待ち' : '走行状態の配信なし')}</div>
      {!!drive?.stop_s && <div className="ftg-stop"><b>前回の出力停止要求</b> {clockText(drive.stop_s)}　{drive.stop_reason}
        {stop && <>　{explain(stop.diagnostics)}</>}
        {drive.decision_missing && '　同じ時刻の判定は未取得'}</div>}
    </div>
    <div className={'ftg-body'+(editing?' tuning-open':'')}>
      <div className="ftg-top-view">
        <div className="ftg-tabs" aria-label="判定時点">
          {hasDepth ? (Object.keys(modes) as (keyof typeof modes)[]).filter(key=>key!=='imu' || d?.floor_imu).map(key =>
            <button key={key} aria-pressed={!event && panel === key} onClick={() => {setMode(key); setView('live');}}>{modes[key]}</button>) :
            <button aria-pressed={active === 'live'} onClick={() => setView('live')}>ライブ</button>}
          {stop && <button aria-pressed={active === 'stop'} onClick={() => setView('stop')}>出力停止時</button>}
          {!floorView && loss && <button aria-pressed={active === 'loss'} onClick={() => setView('loss')}>直近の経路消失</button>}
        </div>
        {panel !== 'plan' ? (depthFrame && d && analysis ?
          <DepthViewer key={panel} sample={depthFrame} mode={panel} d={d} analysis={analysis}/> :
          <p>Depth 観測待ち · Depth、CameraInfo、カメラ TF を確認してください</p>) :
          visual && !(event && waiting) ? <TopView data={visual} event={event}/> :
          <p>{diag?.issue || state}</p>}
        <p className="ftg-map-note">{panel !== 'plan' ?
          (d ? (oldDepth ? '最終フレーム · 更新待ち ' : 'Depth 観測 ') + depthTime : 'Depth 未取得') :
          event ? '過去の判定 · ' + clockText(event.stamp_s) + (waiting ? ' · 計画なし' : ' · 除外点のみ') :
          historical ? '最終フレーム · ' + clockText(frame.stamp_s) + ' · 現在の経路は未確認' :
          current && !waiting ? '車体基準 · ' + clockText(current.stamp_s) : ''}</p>
      </div>
      <div className={'ftg-details'+(floorView?' ftg-floor-details':'')}>
        {floorView && d && analysis &&
          <Suspense fallback={<p>床面測定を準備中…</p>}>
            <FtgFloor key={panel+instance} d={d} analysis={analysis} withImu={panel==='imu'} fresh={!oldDepth}
              instance={instance} interrupted={!floorLive} moving={Math.abs(data?.current?.input_speed_mps ?? 0)>.02}/>
          </Suspense>}
        {!floorView && !event && current?.body && current.tuning && <div className="ftg-width">
          <b>直進断面 · 最狭部</b>
          <dl><div><dt>観測幅</dt><dd>{current.gap && !waiting ? Math.round((current.gap[2]-current.gap[1])*1000)+' mm':'未観測'}</dd></div>
          <div><dt>必要幅（車幅＋左右）</dt><dd>{Math.round(current.body[0]*1000)+2*current.tuning[0]} mm</dd></div></dl>
          {panel==='plan' && <span>青枠は車体、橙破線は判定範囲。横線は左右の観測点の間隔です。</span>}
        </div>}
        {editing && <FtgTuning key={editing.instance} instance={editing.instance} initial={editing.initial}
          sample={event ? null : current}/>}
        {diag?.depth_filter && <DepthFilterInfo stats={diag.depth_filter} total={diag.total}/>}
        {panel !== 'plan' && d && analysis && <>
          {oldDepth && <div className="ftg-reason">最終観測 · {depthTime} の表示を保持中</div>}
          <DepthInfo d={d} analysis={analysis} mode={panel}/>
        </>}
        {reading && <div className={'ftg-reason ' + reading.state}>
          <b>{event ? '記録 · ' : ''}{labels[reading.state]}</b>
          <div>{showCounts ? diag.passed + ' / ' + (diag.total ?? 21) + ' 候補が通過可能' : explain(diag)}</div>
        </div>}
        {reasons.length > 0 && <div className="ftg-causes">
          <b>各候補の最初の除外理由</b>
          {reasons.map(r => <div key={r.key} title={r.hint}>
            <i style={{background:r.color}}/>{r.label}
            <span><i style={{background:r.color, width:(100*r.count/(diag?.total ?? 21))+'%'}}/></span><strong>{r.count}</strong>
          </div>)}
          <p>{reasons[0].hint}</p>
        </div>}
        {reading && !waiting && <dl>
          {!event && current && <>
            <div><dt>入力車速</dt><dd>{current.input_speed_mps.toFixed(2)} <small>m/s</small></dd></div>
            <div><dt>計画速度</dt><dd>{current.target_speed_mps.toFixed(2)} <small>m/s</small></dd></div>
            <div><dt>計画操舵角</dt><dd>{(current.steering_rad * 180 / Math.PI).toFixed(1)} <small>°</small></dd></div>
          </>}
          <div><dt>{reading.state === 'blocked' ? '最長通過可能距離' : '通過可能距離'}</dt><dd>{reading.clearance_m.toFixed(3)} <small>m</small></dd></div>
          {diag && <div><dt>必要停止距離</dt><dd>{diag.required_m.toFixed(3)} <small>m</small></dd></div>}
        </dl>}
        {!event && panel === 'plan' && <div className="ftg-legend">
          <span><i className="ftg-legend-obstacle"/>障害物・壁の観測点</span>
          <span><i className="ftg-legend-route"/>選択経路</span>
          <span><i className="ftg-legend-center"/>中央の目標点</span>
        </div>}
        {reasons.length > 0 && <p className="small-note">× は最初の干渉点・視認できなかった確認点。重なった点は同じ位置に表示します。</p>}
        {!floorView && loss && !event && <p className="ftg-loss">直近の経路消失　{clockText(loss.stamp_s)}<br/>{explain(loss.diagnostics)}</p>}
      </div>
    </div>
  </section>;
}
