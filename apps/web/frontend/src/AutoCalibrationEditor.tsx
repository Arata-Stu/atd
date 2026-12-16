import { useEffect, useRef, useState } from 'react';
import type { FormEvent, ReactNode } from 'react';
import { api } from './api';
import { AnalyzedActuators } from './AnalyzedActuators';
import type { MeasurementPoint } from './AnalyzedActuators';
import { TableSelect, TablesNotice, useSpeedTables } from './SpeedComparison';
import { Field, Icon } from './ui';
import { measuredMinimum, minimumFromPwm, minimumToPwm, type ThrottleMinimum } from './throttle_minimum';
import './auto_calibration.css';

type Point = MeasurementPoint;
type FFDocument = {
  proposal_sha256: string;
  output_unit: 'normalized_throttle' | 'sbus_raw_ch2';
  points: {speed_mps: number; throttle_raw: number; throttle?: number}[];
};

function downloadText(name: string, value: string, type: string) {
  const url = URL.createObjectURL(new Blob([value], {type}));
  const link = document.createElement('a');
  link.href = url; link.download = name; link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
type PicoSample = {ch2_raw: number; esc_us: number; servo_us: number; serial: string; skew_ms: number};
type Measurements = {
  throttle?: ThrottleMinimum;
  steering: {angle_deg: number; servo_us: number}[];
  forward_throttle?: {ch2_raw: number; esc_us: number}[];
  brake_level: number; brake_hold_s: number;
};
type DriveTarget = {
  identity: {instance_id: string; hostname?: string}; revision: string; yaml_present: boolean;
  ff_present: boolean; run_id?: string; proposal_sha256?: string;
};

function JetsonDriveFiles({yaml, table, speedLimit}: {yaml: string; table: string; speedLimit: string}) {
  const [target, setTarget] = useState<DriveTarget | null>(null);
  const [busy, setBusy] = useState(false), [message, setMessage] = useState('');
  async function check() {
    setTarget(null); setMessage(''); setBusy(true);
    try {
      const status = await api<DriveTarget>('vehicle/drive-files');
      if (!status.identity?.instance_id || !status.revision) throw Error('Jetson の保存先を確認できません。');
      setTarget(status);
    } catch (e) { setMessage((e as Error).message); }
    finally { setBusy(false); }
  }
  async function save() {
    if (!target || busy) return;
    setBusy(true); setMessage(''); setTarget(null);
    try {
      const reply = await api<{message: string}>('vehicle/drive-files', {
        yaml_text: yaml, instance_id: target.identity.instance_id, revision: target.revision,
        proposal_sha256: table, max_speed_mps: Number(speedLimit),
      });
      setMessage(reply.message);
    } catch (e) { setMessage((e as Error).message); }
    finally { setBusy(false); }
  }
  return <div className="auto-calibration-capture">
    <h4>Jetson の次回起動用に保存</h4>
    <p>走行・速度監視を終了し、Jetson の <code>input</code> を起動します。保存しても走行は開始しません。</p>
    <button type="button" className="button small" disabled={busy} onClick={() => void check()}>Jetson の保存状態を確認</button>
    {target && <>
      <p>接続先 <code>{target.identity.hostname ?? target.identity.instance_id}</code>　現在の YAML {target.yaml_present ? 'あり' : 'なし'}
        {'　'}FF 表 {target.ff_present ? target.run_id || 'あり' : 'なし'}</p>
      <p>上の YAML と選択中の FF 表 <code>{table.slice(0, 8)}</code> を一緒に配置します。既存のファイルはバックアップします。</p>
      <div className="button-row wrapping">
        <button type="button" className="button primary" disabled={busy} onClick={() => void save()}>確認して 2 ファイルを配置</button>
        <button type="button" className="button" disabled={busy} onClick={() => setTarget(null)}>キャンセル</button>
      </div>
    </>}
    <p role="status">{busy ? 'Jetson と通信中…' : message}</p>
  </div>;
}

type Draft = typeof measuredMinimum & {
  steering: Point[]; throttle: Point[]; brakeLevel: string; brakeHold: string;
  table: string; speedLimit: string;
};
const DRAFT_KEY = 'atd.auto-drive.calibration.v1';
const emptyDraft: Draft = {
  ...measuredMinimum,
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
        ['brakeLevel', 'brakeHold', 'table', 'speedLimit'].every(key => typeof saved[key] === 'string') &&
        Object.keys(measuredMinimum).every(key => !(key in saved) || typeof saved[key] === 'string'))
      return {...measuredMinimum, ...saved};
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
  const minimum = minimumFromPwm(draft);
  const [yaml, setYaml] = useState(''), [error, setError] = useState(''), [busy, setBusy] = useState(false);
  const [radius, setRadius] = useState(''), [wheelbase, setWheelbase] = useState<string | null>(null);
  const [side, setSide] = useState('right');
  const [copied, setCopied] = useState(false);
  const [sample, setSample] = useState<PicoSample | null>(null);
  const [reading, setReading] = useState(false);
  const [inputMessage, setInputMessage] = useState('');
  const tables = useSpeedTables();
  const [recordedMin, setRecordedMin] = useState('1000');
  const [ff, setFF] = useState<FFDocument | null>(null);
  const [ffError, setFFError] = useState('');
  const selected = tables.data?.items.find(t => t.proposal_sha256 === draft.table);
  const normalized = selected?.output_unit === 'normalized_throttle';
  const currentFF = ff && ff.proposal_sha256 === draft.table ? ff : null;
  useEffect(() => {
    setFF(null); setFFError('');
    if (!selected) return;
    const abort = new AbortController();
    api<FFDocument>('speed/tables/' + selected.proposal_sha256, undefined, 'GET', abort.signal)
      .then(value => { if (!abort.signal.aborted) setFF(value); })
      .catch(e => { if (!abort.signal.aborted) setFFError(e.message); });
    return () => abort.abort();
  }, [selected]);
  const wheelbaseInput = wheelbase ?? (measuredWheelbase || '257');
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

  async function loadYaml(file: File) {
    if (busy || reading) return;
    setReading(true); setError('');
    try {
      if (file.size > 32768) throw Error('32 KiB 以下の車両校正 YAML を選んでください。');
      const saved = await api<Measurements>('calibration/read-auto-drive', {yaml_text: await file.text()});
      change({
        ...minimumToPwm(saved.throttle),
        steering: saved.steering.map(p => [String(p.angle_deg), String(p.servo_us)]),
        throttle: saved.forward_throttle?.map(p => [String(p.ch2_raw), String(p.esc_us)]) ?? emptyDraft.throttle,
        brakeLevel: String(saved.brake_level), brakeHold: String(saved.brake_hold_s),
      });
    } catch (e) { setError((e as Error).message); }
    finally { setReading(false); }
  }

  function forwardPoints() {
    return draft.throttle.map(([raw, escUs]) => ({ch2_raw: Number(raw), esc_us: Number(escUs)}));
  }

  async function normalize() {
    if (busy || !selected || normalized) return;
    setBusy(true); setError('');
    try {
      if (draft.throttle.some(row => row.some(cell => !cell.trim())))
        throw new Error('収録時の CH2 raw と ESC PWM を全行に入力してください。');
      const result = await api<{table: {proposal_sha256: string}}>('speed/tables/normalize', {
        proposal_sha256: selected.proposal_sha256, forward_us: Number(recordedMin),
        forward_throttle: forwardPoints(),
      });
      change({table: result.table.proposal_sha256});
      tables.refresh();
    } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }

  async function preview(event: FormEvent) {
    event.preventDefault();
    if (busy) return;
    setBusy(true); setError(''); setYaml(''); setCopied(false);
    try {
      if (!minimum) throw Error('最低発進スロットルの PWM と前進端を確認してください。');
      const result = await api<{yaml: string}>('calibration/auto-drive', {
        throttle: minimum,
        steering: draft.steering.map(([angleDeg, servoUs]) => ({angle_deg: Number(angleDeg), servo_us: Number(servoUs)})),
        ...(!normalized ? {forward_throttle: forwardPoints()} : {}),
        brake_level: Number(draft.brakeLevel), brake_hold_s: Number(draft.brakeHold),
        ...(draft.table ? {proposal_sha256: draft.table, max_speed_mps: Number(draft.speedLimit)} : {}),
      });
      setYaml(result.yaml);
    } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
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
        <details className="calibration-optional">
          <summary>保存済みの車両校正 YAML を読み込む</summary>
          <p>ファイル選択で操舵・前進・発進と維持の下限・制動の入力欄を置き換えます。FF 表は別途選択してください。</p>
          <input type="file" accept=".yaml,.yml" aria-label="車両校正 YAML を読み込む" onChange={event => {
            const file = event.target.files?.[0]; event.target.value = '';
            if (file) void loadYaml(file);
          }}/>
        </details>
        {analysisRun && <AnalyzedActuators key={analysisRun} runId={analysisRun} onApply={importPoints}
          onMinimum={(kind, us) => change({[kind]: String(us)})}/>}
        <details className="calibration-optional">
          <summary>実測した旋回半径から舵角を計算</summary>
          <div className="auto-calibration-brake">
            <Field label="ホイールベース [mm]"><input type="number" step="any" value={wheelbaseInput}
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
        <p>基板に直進位置を保存した場合、操舵は 0° からの PWM 差分を使います。0° の値に直進補正を重ねて加える必要はありません。</p>
        {!normalized && <PointRows title="前進スロットル" description="プロポ手動操作中の中立と前進について、同時刻の CH2 raw と Pico 報告 ESC PWM を入力します。"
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
        </PointRows>}
        <fieldset className="auto-calibration-points"><legend>最低発進スロットル校正</legend>
          <p>中立は 1500 µs です。前進では PWM が小さいほど強くなります。計測時の前進端を使って正規化し、車両校正に保存します。</p>
          <div className="auto-calibration-brake">
            {([['startUs', '発進下限'], ['sustainUs', '走行維持下限'], ['forwardUs', '計測時の前進端']] as const).map(([key, label]) =>
              <Field key={key} label={label + ' [µs]'}><input type="number" min="1000" max="1499" step="1" required
                value={draft[key]} onChange={e => change({[key]: e.target.value})}/></Field>)}
          </div>
          {minimum ? <p role="status">発進 <strong>{minimum.start_min.toFixed(3)}（{(minimum.start_min * 100).toFixed(1)}%）</strong>
            {'　'}維持 <strong>{minimum.sustain_min.toFixed(3)}（{(minimum.sustain_min * 100).toFixed(1)}%）</strong></p> :
            <p role="alert">1000 ≤ 前進端 ≤ 発進下限 ≤ 走行維持下限 &lt; 1500 の範囲で、整数の µs を入力してください。</p>}
          <p>今回の実測では 1484 µs で発進・維持でき、1485 µs では発進せず、走行中も停止しました。床や荷重が変わったら再確認してください。</p>
          <p>FTG・地図走行の前進要求が下限未満なら中立になります。速度 FF 表やプロポの出力は変わりません。</p>
          <button type="button" className="button small" onClick={() => change(measuredMinimum)}>実測の既定値に戻す</button>
        </fieldset>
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
          <p>地図走行の速度上限までの校正範囲を確認します。正規化した表では、前進量を Pico が現在の ESC 端点に換算します。</p>
          <TableSelect tables={tables.data?.items ?? []} value={draft.table} onChange={table => change({table})}/>
          <div className="button-row wrapping"><TablesNotice tables={tables}/>
            {tables.data && <button type="button" className="button small" onClick={tables.refresh}>FF 表を更新</button>}
            {draft.table && <button type="button" className="button small" onClick={() => change({table: ''})}>選択を解除</button>}
          </div>
          {selected && !normalized && <div className="auto-calibration-capture">
            <p>上の「前進スロットル」に、この表を収録した当時の CH2 raw と ESC PWM を入力してください。全点が範囲に入ると、元の表を残して正規化した表を作成できます。</p>
            <div className="auto-calibration-brake">
              <Field label="収録時の ESC 前進端 [µs]"><input type="number" min="1000" max="1499" step="1"
                value={recordedMin} onChange={e => setRecordedMin(e.target.value)}/></Field>
              <button type="button" className="button small" disabled={!Number.isInteger(Number(recordedMin)) ||
                Number(recordedMin) < 1000 || Number(recordedMin) >= 1500} onClick={() => void normalize()}>正規化して別表に保存</button>
            </div>
          </div>}
          {normalized && <p>正規化 FF 表を選択中です。前進スロットルの換算は不要です。再校正後は速度と制動応答を確認してください。</p>}
          {ffError && <p role="alert">{ffError}</p>}
          {currentFF && <details className="calibration-optional">
            <summary>FF 表の確認と保存（{currentFF.points.length} 点）</summary>
            <div className="auto-ff-scroll"><table><thead><tr>
              <th>速度 [m/s]</th><th>収録時 CH2 raw</th>{normalized && <th>前進量 [%]</th>}
            </tr></thead><tbody>{currentFF.points.map(point => <tr key={point.speed_mps}>
              <td>{point.speed_mps.toFixed(3)}</td><td>{point.throttle_raw}</td>
              {normalized && <td>{point.throttle === undefined ? '—' : (100 * point.throttle).toFixed(2)}</td>}
            </tr>)}</tbody></table></div>
            <button type="button" className="button small" onClick={() =>
              downloadText('throttle_feedforward.json', JSON.stringify(currentFF, null, 2) + '\n', 'application/json')}>
              throttle_feedforward.json をダウンロード</button>
          </details>}
          {draft.table && <Field label="地図走行の速度上限 [m/s]"><input type="number" required min=".001" max="10" step="any"
            value={draft.speedLimit} onChange={e => change({speedLimit: e.target.value})}/></Field>}
        </fieldset>
      </fieldset>
      <button type="submit" className="button primary" disabled={busy || reading || (!!draft.table && !selected)}>{busy ? '確認中…' : '入力を確認して YAML を作成'}</button>
      {error && <p className="inline-note" role="alert">{error}</p>}
      {yaml && <div className="auto-calibration-result">
        <p role="status">{draft.table ? '入力値と選択した FF 表の組み合わせを確認しました。' : '入力値を確認しました。速度 FF 表との照合は未実施です。'}</p>
        <pre aria-label="生成した auto_drive.yaml">{yaml}</pre>
        <div className="button-row wrapping">
          <button type="button" className="button" onClick={() => downloadText('auto_drive.yaml', yaml, 'application/yaml')}><Icon name="download" size={15}/>auto_drive.yaml をダウンロード</button>
          <button type="button" className="button" onClick={() => void copy()}>{copied ? 'コピー済み' : 'YAML をコピー'}</button>
        </div>
        {draft.table && <JetsonDriveFiles yaml={yaml} table={draft.table} speedLimit={draft.speedLimit}/>}
        <p>Jetson コンテナの <code>/data/results/runs/vehicle/auto_drive.yaml</code> に配置すると、次回の地図走行・FTG 走行起動時に読み込まれます。</p>
      </div>}
    </form>
  </section>;
}
