import { useEffect, useState } from 'react';
import { api } from './api';

export type MeasurementPoint = [string, string];
type Candidate = {input: number; output: number; samples: number};
type Proposal = {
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

export function AnalyzedActuators({runId, onApply}: {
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
