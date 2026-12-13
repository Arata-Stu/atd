import { useEffect, useState } from 'react';
import type { PicoTelemetry } from './propo_profile';
import type { Axis } from './receiver_calibration';
import { advanceTrace, receiverSamples, traceCsv, traceStats } from './receiver_trace';
import type { Sample, Trace } from './receiver_trace';

function download(rows: Sample[]) {
  const url = URL.createObjectURL(new Blob([traceCsv(rows)], {type: 'text/csv'}));
  const a = document.createElement('a');
  a.href = url; a.download = 'receiver-' + rows[0][0] + '.csv'; a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function Signal({rows, column, label}: {rows: Sample[]; column: 3 | 4; label: string}) {
  const {min, median, max, band, range} = traceStats(rows, column);
  const lo = min - 1, hi = max + 1;
  const scale = Math.max(5000000, rows.at(-1)![0] - rows[0][0]);
  const y = (v: number) => 88 - 80 * (v - lo) / (hi - lo);
  const points = rows.map(row => [(row[0] - rows[0][0]) / scale * 400, y(row[column])].join(',')).join(' ');
  return <>
    <strong>{label}　振れ幅 {range} raw</strong>
    <div className="trace-plot">
      <small>{hi}</small><small>{lo}</small>
      <svg viewBox="0 0 400 96" preserveAspectRatio="none" role="img" aria-label={label + ' の raw 時系列'}>
        {[1, 2, 3, 4].map(i => <path key={i} d={'M' + i * 80 + ' 0v96'} stroke="#dce6e0"/>)}
        <path d={'M0 ' + y(median) + 'h400'} stroke="#85978d" strokeDasharray="4 4"/>
        <polyline fill="none" stroke={column === 3 ? '#06765a' : '#265dba'} strokeWidth="1.6"
          vectorEffect="non-scaling-stroke" points={points}/>
      </svg>
      <div className="trace-time">{[0, 1, 2, 3, 4, 5].map(t => <small key={t}>{t}{t === 5 && ' 秒'}</small>)}</div>
    </div>
    <div>最小 {min}　中央値 {median}　最大 {max}</div>
    <small>四捨五入した中央値からの最大偏差　{band} raw</small>
  </>;
}

export function ReceiverTrace({source, telemetry, samples, canCapture, sampleFresh, edit}: {
  source: string; telemetry?: PicoTelemetry | null; samples?: number[][]; canCapture: boolean;
  sampleFresh: (at: number) => boolean; edit: (axis: Axis, index: number, value: number) => void;
}) {
  const [trace, setTrace] = useState<Trace>();
  const fullRate = samples !== undefined;
  const running = !!trace && !trace.done && !trace.error;
  useEffect(() => {
    if (!running) return;
    const batch = receiverSamples(telemetry, samples);
    setTrace(prev => prev && advanceTrace(prev, source, batch, fullRate));
  }, [running, source, telemetry, samples, fullRate]);
  useEffect(() => {
    if (!running) return;
    const timer = setTimeout(() => setTrace(prev => prev && !prev.done && !prev.error
      ? {...prev, error: '新しいサンプルが届きません。再測定してください。'} : prev), 8000);
    return () => clearTimeout(timer);
  }, [running]);
  const rows = trace?.rows ?? [];
  const elapsed = rows.length ? (rows.at(-1)![0] - rows[0][0]) / 1e6 : 0;
  function start() {
    const latest = receiverSamples(telemetry, samples).at(-1);
    if (latest && canCapture && sampleFresh(Date.now()))
      setTrace({source, fullRate, after: latest[0], rows: [], done: false});
  }
  return <section className="receiver-trace" aria-label="CH1・CH2 の5秒測定">
    <div className="receiver-heading">
      <h4>CH1・CH2 の揺れを測定</h4>
      <div className="button-row wrapping">
        {running ? <button type="button" className="button" onClick={() => setTrace(undefined)}>中止</button>
          : <button type="button" className="button" disabled={!canCapture || (fullRate && !samples.length)}
            onClick={start}>{trace ? '5秒間再測定' : '5秒間測定'}</button>}
        {trace?.done && <button type="button" className="button" onClick={() => download(rows)}>CSV を保存</button>}
      </div>
    </div>
    <p>中立を測るときはプロポから手を離し、端点を測るときは同じ位置を保ってください。測定だけでは設定は変わりません。</p>
    <div role="status">{(trace?.fullRate ?? fullRate) ? 'Pico テレメトリ（約100 Hz）' : '状態配信（約10 Hz、短い揺れは未検出の場合あり）'}
      {trace && '　' + (trace.done ? '完了' : trace.error ? '中断' : '測定中') + '　' + elapsed.toFixed(2) + ' 秒 ／ ' + rows.length + ' 点'}</div>
    {trace?.error && <p role="alert">{trace.error}</p>}
    {running && <progress max={5} value={elapsed} aria-label="測定の進捗"/>}
    {trace?.done && trace.source !== source && <p>前回の接続で測定した結果です。設定に使うには再測定してください。</p>}
    {rows.length > 0 && <div className="receiver-grid">{(['steering', 'throttle'] as const).map((axis, index) => {
      const column = index === 0 ? 3 : 4;
      const label = index === 0 ? 'CH1 操舵' : 'CH2 スロットル';
      return <div className="trace-axis" key={axis}>
        <Signal rows={rows} column={column} label={label}/>
        {trace?.done && <div className="trace-apply">{['最小', '中立', '最大'].map((name, i) =>
          <button type="button" className="button" key={name} disabled={!canCapture || source !== trace.source}
            aria-label={label + ' の測定中央値を' + name + 'に設定'}
            onClick={() => { if (source === trace.source && sampleFresh(Date.now())) edit(axis, i, traceStats(rows, column).center); }}>
            中央値を{name}に</button>)}</div>}
      </div>;
    })}</div>}
    {trace?.done && <small>中央値は四捨五入して下書きの選択した欄に入ります。不感帯と基板設定は自動変更しません。</small>}
  </section>;
}
