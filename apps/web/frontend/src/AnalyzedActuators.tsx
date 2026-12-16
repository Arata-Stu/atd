import { useEffect, useState } from 'react';
import { api } from './api';

export type MeasurementPoint = [string, string];
type Candidate = {input: number; output: number; samples: number};
type MinimumTrials = {
  start_us: number | null; sustain_us: number | null;
  points: {kind: 'start' | 'sustain'; esc_us: number; moving: number; stopped: number;
    speed_mps: number; rpm_edges: number | null; peak_gyro_rps: number | null}[];
};
type ApplyMinimum = (kind: 'startUs' | 'sustainUs', us: number) => void;

function MinimumCandidates({trials, apply}: {trials?: MinimumTrials; apply: ApplyMinimum}) {
  const [message, setMessage] = useState('');
  if (!trials) return <p>発進・維持の判定には、保存済みの VO 軌跡で元の bag を再解析してください。</p>;
  if (!trials.points.length) return <p>発進・維持を判定できる直進区間がありません。下の校正欄で手入力できます。</p>;
  return <div className="auto-calibration-candidate">
    <h4>発進と走行維持の記録</h4>
    <p>同じ PWM を 1 秒以上保持した直進区間の終盤を VO で判定します。速度・RPM パルス増分・最大絶対ヨーレートは試行間の中央値です。</p>
    <div className="auto-ff-scroll"><table aria-label="発進と走行維持の記録">
      <thead><tr><th>試験</th><th>µs</th><th>前進</th><th>停止</th><th>VO [m/s]</th><th>RPM パルス</th><th>IMU [rad/s]</th></tr></thead>
      <tbody>{trials.points.map(p => <tr key={p.kind + p.esc_us}>
        <td>{p.kind === 'start' ? '発進' : '維持'}</td><td>{p.esc_us}</td><td>{p.moving} 回</td><td>{p.stopped} 回</td>
        <td>{p.speed_mps.toFixed(3)}</td><td>{p.rpm_edges ?? '—'}</td><td>{p.peak_gyro_rps ?? '—'}</td>
      </tr>)}</tbody>
    </table></div>
    <p>1 µs 差で前進と停止を各 2 回以上確認した場合に候補を表示します。惰性や VO の誤差があるため、実測と計測時の前進端を確認して採用してください。</p>
    <div className="button-row wrapping">
      {([['発進', 'startUs', trials.start_us], ['維持', 'sustainUs', trials.sustain_us]] as const).map(([label, key, us]) =>
        us == null ? <p key={key}>{label}下限は判定保留</p> :
          <button type="button" key={key} className="button small" onClick={() => {
            apply(key, us); setMessage(label + '下限に ' + us + ' µs を入力しました。');
          }}>{label}候補 {us} µs を入力</button>)}
    </div>
    <p role="status">{message}</p>
  </div>;
}

type Proposal = {
  minimum_throttle?: MinimumTrials;
  status: string; bag: string; pico_serial?: string | null; wheelbase_m: number | null;
  steering: {angle_deg: number; servo_us: number; samples: number}[];
  forward_throttle: {ch2_raw: number; esc_us: number; samples: number}[];
};

function CandidateTable({title, inputLabel, outputLabel, candidates, onApply}: {
  title: string; inputLabel: string; outputLabel: string; candidates: Candidate[];
  onApply: (points: MeasurementPoint[]) => string;
}) {
  const [selected, setSelected] = useState<number[]>([]);
  const [message, setMessage] = useState('');
  if (!candidates.length) return null;
  return <div className="auto-calibration-candidate">
    <h4>{title}</h4>
    <div className="candidate-table-wrap"><table aria-label={title + '候補'}>
      <thead><tr><th>採用</th><th>{inputLabel}</th><th>{outputLabel}</th><th>基板報告数</th></tr></thead>
      <tbody>{candidates.map(({input, output, samples}) => <tr key={input}>
        <td><input type="checkbox" aria-label={`${title} ${input} の候補を選択`} checked={selected.includes(input)}
          onChange={e => setSelected(e.target.checked ? [...selected, input] : selected.filter(value => value !== input))}/></td>
        <td>{input}</td><td>{output}</td><td>{samples}</td>
      </tr>)}</tbody>
    </table></div>
    <button type="button" className="button small" disabled={!selected.length} onClick={() => setMessage(onApply(
      candidates.filter(point => selected.includes(point.input)).map(point => [String(point.input), String(point.output)])))}>
      選択した{title}候補を入力
    </button>
    <p role="status">{message}</p>
  </div>;
}

export function AnalyzedActuators({runId, onApply, onMinimum}: {
  onMinimum: ApplyMinimum;
  runId: string; onApply: (kind: 'steering' | 'throttle', points: MeasurementPoint[]) => string;
}) {
  const [data, setData] = useState<Proposal | null>(null);
  const [error, setError] = useState('');
  useEffect(() => {
    const controller = new AbortController();
    api<Proposal>('calibration/runs/' + encodeURIComponent(runId) + '/actuator-candidates', undefined, undefined, controller.signal)
      .then(value => { if (!controller.signal.aborted) setData(value); })
      .catch(e => { if (!controller.signal.aborted) setError((e as Error).message); });
    return () => controller.abort();
  }, [runId]);
  const messages: Record<string, string> = {
    older_report: 'この結果は PWM の照合に対応する前の解析です。元の bag を選び、保存済みの VO 軌跡で再解析してください。',
    missing_pwm: 'この bag から Pico の出力報告を取得できませんでした。/vehicle/joy_drive/status の記録を確認してください。',
    no_matching_samples: 'プロポ入力、車体の動き、Pico の出力が揃った安定区間が足りません。手入力を利用できます。',
    mixed_pico: '複数の Pico の出力が含まれています。同じ車両の測定だけを使ってください。',
  };
  return <fieldset className="auto-calibration-points">
    <legend>選択した解析結果の候補</legend>
    {error ? <p role="alert">{error}</p> : !data ? <p role="status">候補を読み込み中…</p> : <>
      <p>{data.bag}{data.pico_serial && ` · Pico ${data.pico_serial}`}</p>
      {messages[data.status] && <p>{messages[data.status]}</p>}
      {(data.status === 'available' || data.status === 'no_matching_samples') &&
        <MinimumCandidates trials={data.minimum_throttle} apply={onMinimum}/>}
      {data.wheelbase_m === null && data.status !== 'older_report' &&
        <p>操舵候補には実測ホイールベースが必要です。必要なら元の bag をその値で再解析してください。</p>}
      {data.status === 'available' && <>
        <p>採用する点を選んで入力します。同じ舵角・CH2 raw の行は選んだ値に更新されます。</p>
        {data.wheelbase_m !== null && ![-1, 0, 1].every(sign => data.steering.some(p => Math.sign(p.angle_deg) === sign)) &&
          <p>右・直進・左の操舵候補に不足があります。</p>}
        {(!data.forward_throttle.some(p => p.esc_us === 1500) || !data.forward_throttle.some(p => p.esc_us < 1500)) &&
          <p>中立または前進のスロットル候補に不足があります。</p>}
        <div className="auto-calibration-candidate-grid">
          <CandidateTable title="操舵" inputLabel="等価舵角 [°]" outputLabel="サーボ PWM [µs]"
            candidates={data.steering.map(p => ({input: p.angle_deg, output: p.servo_us, samples: p.samples}))}
            onApply={points => onApply('steering', points)}/>
          <CandidateTable title="スロットル" inputLabel="CH2 raw" outputLabel="ESC PWM [µs]"
            candidates={data.forward_throttle.map(p => ({input: p.ch2_raw, output: p.esc_us, samples: p.samples}))}
            onApply={points => onApply('throttle', points)}/>
        </div>
      </>}
    </>}
  </fieldset>;
}
