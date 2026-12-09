import { memo } from 'react';
import type { FtgSample, LiveStatus } from './workspace_types';
import { clockText } from './live_timing';
import './ftg_preview.css';

const labels = {waiting_input:'入力待ち', blocked:'通過可能な進路なし', tracking_gap:'進路を選択'};

const TopView = memo(function TopView({data}: {data: FtgSample}) {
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
  const route = [[0, 0], ...trajectory].map(([front, lateral]) => `${x(lateral)},${y(front)}`).join(' ');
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
    <path className="ftg-obstacles" d={cells}/>
    {trajectory.length > 0 && <polyline className="ftg-route" points={route}/>}
    {center_target && <circle className="ftg-center" cx={x(center_target[1])} cy={y(center_target[0])} r={5}/>}
    <path className="ftg-axle" d={`M${x(0)},${y(.08)}l-6,12h12z`}/>
    <text x={left} y={top + height + 13}>左</text>
    <text x={left + width} y={top + height + 13} textAnchor="end">右</text>
  </svg>;
});

export function FtgPreview({data, frame, connected, enabled, expired}: {
  data?: LiveStatus['ftg']; frame: FtgSample | null; connected: boolean; enabled: boolean; expired: boolean;
}) {
  const current = connected && enabled && !expired && data?.available ? data.current : null;
  const state = current ? labels[current.state] : !enabled ? '表示停止' : !connected ? 'Jetson 未接続' :
    data?.available ? '新しいFTGデータを待っています' : data ? 'FTGの配信元を特定できません' : 'FTGの配信を待っています';
  const historical = frame && (!current || current.state === 'waiting_input');
  return <section className="content-card ftg-preview" aria-label="地図なしFTGモニター">
    <div className="card-heading"><h3>FTG 局所経路</h3><span role="status">{state}{historical && ' · 最終フレーム'}</span></div>
    <div className="ftg-body">
      <div className="ftg-top-view">
        {frame ? <TopView data={frame}/> :
          <p>{current ? 'Depth・カメラTF・車速入力を確認してください。' : state}</p>}
      </div>
      <div className="ftg-details">
        <dl>
          <div><dt>入力車速</dt><dd>{frame ? frame.input_speed_mps.toFixed(2) : '—'} <small>m/s</small></dd></div>
          <div><dt>計画速度</dt><dd>{frame ? frame.target_speed_mps.toFixed(2) : '—'} <small>m/s</small></dd></div>
          <div><dt>計画操舵角</dt><dd>{frame ? (frame.steering_rad * 180 / Math.PI).toFixed(1) : '—'} <small>°</small></dd></div>
          <div><dt>通過可能距離</dt><dd>{frame ? frame.clearance_m.toFixed(2) : '—'} <small>m</small></dd></div>
        </dl>
        <div className="ftg-legend">
          <span><i className="ftg-legend-obstacle"/>障害物・壁の観測点</span>
          <span><i className="ftg-legend-route"/>選択経路</span>
          <span><i className="ftg-legend-center"/>中央の目標点</span>
        </div>
        <p className="small-note">{frame ? `${frame.frame} · ` : ''}車体基準 · 左操舵が正
          {frame && <><br/>計測時刻 {clockText(frame.stamp_s)}</>}</p>
      </div>
    </div>
  </section>;
}
