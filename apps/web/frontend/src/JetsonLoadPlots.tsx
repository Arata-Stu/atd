import { useMemo } from 'react';

interface LoadValues {
  cpu_percent: number | null;
  gpu_percent: number | null;
  ram_used_gib?: number | null;
  ram_total_gib?: number | null;
  temperature_c?: number | null;
  temperature_sensor?: string | null;
  power_w?: number | null;
}
interface LoadPoint extends LoadValues { stamp_s: number }
export interface JetsonLoadHistory extends LoadValues {
  remaining_s: number;
  now_s?: number;
  window_s?: number;
  gap_s?: number;
  history?: LoadPoint[];
}

type Metric = 'cpu_percent' | 'gpu_percent' | 'ram_used_gib' | 'temperature_c' | 'power_w';

const metrics: {key: Metric; label: string; unit: string; digits: number; title: string}[] = [
  {key:'cpu_percent', label:'CPU 使用率', unit:'%', digits:0, title:'稼働コアの平均'},
  {key:'gpu_percent', label:'GPU 使用率', unit:'%', digits:0, title:'複数GPUがある場合は最大負荷'},
  {key:'ram_used_gib', label:'メモリ使用量', unit:'GiB', digits:1, title:'Jetsonの使用RAM'},
  {key:'temperature_c', label:'最高温度', unit:'°C', digits:1, title:'jtopが報告したオンボードセンサーの最高温度'},
  {key:'power_w', label:'消費電力', unit:'W', digits:1, title:'jtopが報告したJetsonの瞬時総電力'},
];

const number = (value?: number | null): value is number => typeof value === 'number' && Number.isFinite(value);
const renderValue = (value: number, digits: number, unit: string) => `${value.toFixed(digits)} ${unit}`;
const width = 144, height = 32;

function makePlot(metric: Metric, rows: LoadPoint[], end: number, duration: number, gap: number) {
  const start = end - duration;
  const visible = rows.filter(row => row.stamp_s >= start && row.stamp_s <= end);
  const values = visible.map(row => row[metric]).filter(number);
  if (!values.length) return {path:'', peak:null};

  const peak = Math.max(...values);
  let bottom = 0, top = 100;
  if (metric === 'ram_used_gib') top = Math.max(1, peak, ...visible.map(row => row.ram_total_gib).filter(number));
  if (metric === 'power_w') top = Math.max(5, Math.ceil(peak / 5) * 5);
  if (metric === 'temperature_c') {
    bottom = Math.floor((Math.min(...values) - 1) / 5) * 5;
    top = Math.max(bottom + 10, Math.ceil(peak / 5) * 5);
  }
  let previous: number | undefined;
  const path = visible.map(row => {
    const value = row[metric];
    const stamp = row.stamp_s;
    if (!number(value)) { previous = undefined; return ''; }
    const x = 1 + (stamp - start) / duration * (width - 3);
    const y = height - 2 - (value - bottom) / (top - bottom) * (height - 4);
    const at = `${x.toFixed(2)} ${y.toFixed(2)}`;
    const command = previous === undefined || stamp - previous > gap ? `M${at}h.5` : `L${at}`;
    previous = stamp;
    return command;
  }).join(' ');
  return {path, peak};
}

export function JetsonLoadPlots({data, elapsed, enabled}: {data?: JetsonLoadHistory | null; elapsed: number; enabled: boolean}) {
  const duration = data?.window_s && data.window_s > 0 ? data.window_s : 60;
  const plots = useMemo(() => metrics.map(({key}) =>
    makePlot(key, data?.history ?? [], data?.now_s ?? 0, duration, data?.gap_s ?? 2.5)), [data, duration]);
  const fresh = data && elapsed < data.remaining_s ? data : null;
  const state = !enabled ? '表示停止' : !fresh ? '更新待ち' : 'jtop';
  return <section className="jetson-load-plots" aria-label="Jetson ハードウェアの時系列">
    <header><h3>Jetson 負荷</h3><span>{state} · 直近 {duration} 秒</span></header>
    <div className="jetson-load-grid">
      {metrics.map(({key, label, unit, digits, title}, index) => {
        const value = fresh?.[key];
        const {path, peak} = plots[index];
        const sensor = key === 'temperature_c' ? fresh?.temperature_sensor : null;
        const total = key === 'ram_used_gib' && number(fresh?.ram_total_gib) ? fresh.ram_total_gib : null;
        return <figure key={key} className="jetson-load-tile" data-metric={key} title={sensor ? `${title} · ${sensor}` : title}>
          <figcaption>{label}</figcaption>
          <div className="jetson-load-value"><strong>{number(value) ? renderValue(value, digits, unit) : '—'}</strong>
            {total !== null && <small title="総RAM">/ {renderValue(total, 1, unit)}</small>}</div>
          <svg viewBox={`0 0 ${width} ${height}`} preserveAspectRatio="none" role="img"
            aria-label={`${label}の直近 ${duration} 秒${peak === null ? '、データなし' : `、最大 ${renderValue(peak, digits, unit)}`}`}>
            <path className="jetson-load-gridline" d="M1 16H143 M36 0V32 M72 0V32 M108 0V32"/>
            {path && <path className="jetson-load-line" d={path}/>}
          </svg>
          <span className="jetson-load-peak">{peak === null ? '最大 —' : `最大 ${renderValue(peak, digits, unit)}`}</span>
        </figure>;
      })}
    </div>
  </section>;
}
