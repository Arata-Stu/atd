import { useEffect, useRef, useState } from 'react';
import type { FormEvent, ReactNode } from 'react';
import { api } from './api';
import { AnalyzedActuators } from './AnalyzedActuators';
import type { MeasurementPoint } from './AnalyzedActuators';
import { TableSelect, TablesNotice, useSpeedTables } from './SpeedComparison';
import { Field, Icon } from './ui';
import './auto_calibration.css';

type Point = MeasurementPoint;
type PicoSample = {ch2_raw: number; esc_us: number; servo_us: number; serial: string; skew_ms: number};
type Draft = {
  steering: Point[]; throttle: Point[]; brakeLevel: string; brakeHold: string;
  table: string; speedLimit: string;
};
const DRAFT_KEY = 'atd.auto-drive.calibration.v1';
const emptyDraft: Draft = {
  steering: [['', ''], ['0', ''], ['', '']], throttle: [['', ''], ['', '1500']],
  brakeLevel: '', brakeHold: '', table: '', speedLimit: '1.5',
};

function readDraft(): Draft {
  try {
    const saved = JSON.parse(localStorage.getItem(DRAFT_KEY) ?? 'null');
    const rows = (value: unknown, min: number): value is Point[] => Array.isArray(value) &&
      value.length >= min && value.length <= 50 && value.every(row => Array.isArray(row) &&
        row.length === 2 && row.every(cell => typeof cell === 'string'));
    if (saved && rows(saved.steering, 3) && rows(saved.throttle, 2) &&
        ['brakeLevel', 'brakeHold', 'table', 'speedLimit'].every(key => typeof saved[key] === 'string')) return saved;
  } catch { /* The form works with browser storage unavailable. */ }
  return emptyDraft;
}

function PointRows({title, description, rows, labels, onChange, minRows, ranges, angleFromRadius, children}: {
  title: string; description: string; rows: Point[]; labels: [string, string]; onChange: (rows: Point[]) => void;
  minRows: number; ranges: [[number, number, number | 'any'], [number, number, number | 'any']];
  angleFromRadius?: number;
  children?: ReactNode;
}) {
  return <fieldset className="auto-calibration-points"><legend>{title}</legend>
    <p>{description}</p>
    {children}
    {rows.map((row, index) => <div className="auto-calibration-row" key={index}>
      {labels.map((label, column) => <Field key={label} label={label}>
        <input type="number" required aria-label={`${label} ${index + 1}`} value={row[column]}
          min={ranges[column][0]} max={ranges[column][1]} step={ranges[column][2]}
          onChange={e => onChange(rows.map((other, i) => i !== index ? other :
            column === 0 ? [e.target.value, other[1]] : [other[0], e.target.value]))}/>
      </Field>)}
      <button type="button" className="button small" disabled={rows.length === minRows}
        aria-label={`${title}の測定点 ${index + 1} を削除`}
        onClick={() => onChange(rows.filter((_, i) => i !== index))}>削除</button>
    </div>)}
    <div className="button-row wrapping">
      <button type="button" className="button small" disabled={rows.length >= 50}
        onClick={() => onChange([...rows, ['', '']])}>{title}の測定点を追加</button>
      {angleFromRadius !== undefined && <button type="button" className="button small" disabled={rows.length >= 50}
        onClick={() => onChange([...rows, [String(angleFromRadius), '']])}>計算した舵角を追加</button>}
    </div>
  </fieldset>;
}

export function AutoCalibrationEditor({measuredWheelbase, analysisRun}: {measuredWheelbase?: string; analysisRun?: string}) {
  const section = useRef<HTMLElement>(null);
  useEffect(() => {
    if (new URLSearchParams(window.location.hash.split('?')[1]).get('view') === 'auto-drive') {
      section.current?.scrollIntoView({block: 'start'});
    }
  }, []);
  const [draft, setDraft] = useState(readDraft);
  const [yaml, setYaml] = useState(''), [error, setError] = useState(''), [busy, setBusy] = useState(false);
  const [radius, setRadius] = useState(''), [wheelbase, setWheelbase] = useState<string | null>(null);
  const [side, setSide] = useState('right');
  const [copied, setCopied] = useState(false);
  const [sample, setSample] = useState<PicoSample | null>(null);
  const [reading, setReading] = useState(false);
  const [inputMessage, setInputMessage] = useState('');
  const tables = useSpeedTables();
  const wheelbaseInput = wheelbase ?? measuredWheelbase ?? '';
  const wheelbaseMm = Number(wheelbaseInput), radiusM = Number(radius);
  const angle = wheelbaseMm > 0 && radiusM > 0 && Number.isFinite(wheelbaseMm) && Number.isFinite(radiusM)
    ? Number(((side === 'right' ? -1 : 1) * Math.atan(wheelbaseMm / 1000 / radiusM) * 180 / Math.PI).toFixed(6))
    : undefined;

  useEffect(() => {
    try { localStorage.setItem(DRAFT_KEY, JSON.stringify(draft)); } catch { /* Storage is optional. */ }
  }, [draft]);

  function change(values: Partial<Draft>) {
    setDraft(current => ({...current, ...values}));
    setYaml(''); setError(''); setCopied(false);
  }

  function importPoints(kind: 'steering' | 'throttle', points: Point[]) {
    const rows = [...draft[kind]];
    for (const point of points) {
      const matching = rows.findIndex(([input]) => input && Number(input) === Number(point[0]));
      const placeholder = rows.findIndex(([input, output]) => !input && output === point[1]);
      const empty = rows.findIndex(([input, output]) => !input && !output);
      const index = [matching, placeholder, empty].find(index => index >= 0) ?? rows.length;
      if (index >= 50) return '入力できる測定点は50行までです。不要な行を削除してください。';
      rows[index] = point;
    }
    change({[kind]: rows});
    return `${points.length} 点を入力しました。`;
  }

  async function readPico(fillNeutral: boolean) {
    if (reading || busy) return;
    setReading(true); setSample(null); setInputMessage('');
    try {
      const {sample: observed, reason} = await api<{sample: PicoSample | null; reason: string}>('vehicle/auto-calibration-input');
      if (!observed) throw new Error(reason || 'Pico の校正入力を取得できませんでした。');
      setSample(observed);
      if (!fillNeutral) return;
      if (observed.esc_us !== 1500) throw new Error('プロポのスロットルを中立に戻し、ESC PWM が 1500 µs になってから取得してください。');
      const throttle = [...draft.throttle];
      const neutral = throttle.findIndex(([, pwm]) => Number(pwm) === 1500);
      const empty = throttle.findIndex(([raw, pwm]) => !raw && !pwm);
      const index = neutral >= 0 ? neutral : empty >= 0 ? empty : throttle.length;
      if (index >= 50) throw new Error('測定点を1行空けてから中立値を取得してください。');
      if (throttle.some(([raw], i) => i !== index && raw !== '' && Number(raw) === observed.ch2_raw))
        throw new Error('同じ CH2 raw の行がすでにあります。既存の測定点を確認してください。');
      throttle[index] = [String(observed.ch2_raw), String(observed.esc_us)];
      change({throttle});
      setInputMessage(`前進スロットルの ${index + 1} 行目に中立値を入力しました。`);
    } catch (e) { setInputMessage((e as Error).message); }
    finally { setReading(false); }
  }

  async function preview(event: FormEvent) {
    event.preventDefault();
    if (busy) return;
    setBusy(true); setError(''); setYaml(''); setCopied(false);
    try {
      const result = await api<{yaml: string}>('calibration/auto-drive', {
        steering: draft.steering.map(([angleDeg, servoUs]) => ({angle_deg: Number(angleDeg), servo_us: Number(servoUs)})),
        forward_throttle: draft.throttle.map(([raw, escUs]) => ({ch2_raw: Number(raw), esc_us: Number(escUs)})),
        brake_level: Number(draft.brakeLevel), brake_hold_s: Number(draft.brakeHold),
        ...(draft.table ? {proposal_sha256: draft.table, max_speed_mps: Number(draft.speedLimit)} : {}),
      });
      setYaml(result.yaml);
    } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }

  function download() {
    const url = URL.createObjectURL(new Blob([yaml], {type: 'application/yaml'}));
    const link = document.createElement('a');
    link.href = url; link.download = 'auto_drive.yaml'; link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  async function copy() {
    try { await navigator.clipboard.writeText(yaml); setCopied(true); }
    catch { setError('コピーできませんでした。YAML のダウンロードを使ってください。'); }
  }

  return <section ref={section} className="content-card calibration-history auto-calibration-editor" aria-labelledby="auto-calibration-heading">
    <div className="card-heading"><h3 id="auto-calibration-heading">自動走行の出力校正</h3></div>
    <form className="calibration-card-body" onSubmit={preview}>
      <p>同じ車両で測った入力と出力の対応から <code>auto_drive.yaml</code> を作成します。</p>
      <fieldset disabled={busy || reading} className="auto-calibration-inputs">
        {analysisRun && <AnalyzedActuators key={analysisRun} runId={analysisRun} onApply={importPoints}/>}
        <details className="calibration-optional">
          <summary>実測した旋回半径から舵角を計算</summary>
          <div className="auto-calibration-brake">
            <Field label="実測ホイールベース [mm]"><input type="number" step="any" value={wheelbaseInput}
              onChange={e => setWheelbase(e.target.value)}/></Field>
            <Field label="後輪軸中央の旋回半径 [m]"><input type="number" step="any" value={radius}
              onChange={e => setRadius(e.target.value)}/></Field>
            <Field label="旋回方向"><select value={side} onChange={e => setSide(e.target.value)}>
              <option value="right">右</option><option value="left">左</option>
            </select></Field>
          </div>
          {angle !== undefined && <output>等価前輪舵角 {angle.toFixed(3)}°</output>}
        </details>
        <PointRows title="操舵" description="右旋回・直進・左旋回の等価前輪舵角と、同時刻の Pico 報告 PWM を入力します。"
          rows={draft.steering} minRows={3} labels={['等価前輪舵角 [°]', 'サーボ PWM [µs]']}
          ranges={[[-89.99, 89.99, 'any'], [1000, 2000, 1]]}
          angleFromRadius={angle !== undefined && Math.abs(angle) <= 89.99 && angle !== 0 ? angle : undefined}
          onChange={steering => change({steering})}/>
        <PointRows title="前進スロットル" description="プロポ手動操作中の中立と前進について、同時刻の CH2 raw と Pico 報告 ESC PWM を入力します。"
          rows={draft.throttle} minRows={2} labels={['CH2 raw', 'ESC PWM [µs]']}
          ranges={[[0, 2047, 1], [1000, 1500, 1]]} onChange={throttle => change({throttle})}>
          <div className="auto-calibration-capture">
            <p>Jetson の <code>manual</code> を起動し、プロポ側で停車した状態で中立値を取得できます。</p>
            <div className="button-row wrapping">
              <button type="button" className="button small" onClick={() => void readPico(false)}>Pico の値を取得</button>
              <button type="button" className="button small" onClick={() => void readPico(true)}>中立値を取得して入力</button>
            </div>
            {sample && <p>取得値 · CH2 raw <strong>{sample.ch2_raw}</strong> · ESC <strong>{sample.esc_us} µs</strong>
              {' · '}サーボ {sample.servo_us} µs · 時刻差 {sample.skew_ms} ms · Pico {sample.serial}</p>}
            <p role="status">{reading ? 'Jetson から取得中…' : inputMessage}</p>
          </div>
        </PointRows>
        <fieldset className="auto-calibration-points"><legend>ブレーキ</legend>
          <p>ESC 試験で低速から後退せず停止できた、連続した一回の制動を入力します。</p>
          <div className="auto-calibration-brake">
            <Field label="ブレーキの強さ [0〜1]"><input type="number" min=".0015" max="1" step="any" required value={draft.brakeLevel}
              onChange={e => change({brakeLevel: e.target.value})}/></Field>
            <Field label="ブレーキ保持時間 [秒]"><input type="number" min=".1" max="2" step="any" required value={draft.brakeHold}
              onChange={e => change({brakeHold: e.target.value})}/></Field>
          </div>
        </fieldset>
        <fieldset className="auto-calibration-points"><legend>速度 FF 表との照合（任意）</legend>
          <p>地図走行で使う表を選ぶと、指定した速度上限までの CH2 raw を実測点がカバーするか確認できます。</p>
          <TableSelect tables={tables.data?.items ?? []} value={draft.table} onChange={table => change({table})}/>
          <div className="button-row wrapping"><TablesNotice tables={tables}/>
            {tables.data && <button type="button" className="button small" onClick={tables.refresh}>FF 表を更新</button>}
            {draft.table && <button type="button" className="button small" onClick={() => change({table: ''})}>選択を解除</button>}
          </div>
          {draft.table && <Field label="地図走行の速度上限 [m/s]"><input type="number" required min=".001" max="1.5" step="any"
            value={draft.speedLimit} onChange={e => change({speedLimit: e.target.value})}/></Field>}
        </fieldset>
      </fieldset>
      <button type="submit" className="button primary" disabled={busy || reading}>{busy ? '確認中…' : '入力を確認して YAML を作成'}</button>
      {error && <p className="inline-note" role="alert">{error}</p>}
      {yaml && <div className="auto-calibration-result">
        <p role="status">{draft.table ? '入力値と選択した FF 表の組み合わせを確認しました。' : '入力値を確認しました。速度 FF 表との照合は未実施です。'}</p>
        <pre aria-label="生成した auto_drive.yaml">{yaml}</pre>
        <div className="button-row wrapping">
          <button type="button" className="button" onClick={download}><Icon name="download" size={15}/>auto_drive.yaml をダウンロード</button>
          <button type="button" className="button" onClick={() => void copy()}>{copied ? 'コピー済み' : 'YAML をコピー'}</button>
        </div>
        <p>Jetson コンテナの <code>/data/results/runs/vehicle/auto_drive.yaml</code> に配置すると、次回の地図走行起動時に読み込まれます。</p>
      </div>}
    </form>
  </section>;
}
