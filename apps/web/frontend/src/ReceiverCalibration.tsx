import { useEffect, useState } from 'react';
import { api } from './api';
import {
  boardProfile, calibrationWriteIssue, legacyReceiver, parseReceiver, pwmComparison, pwmLimits,
  receiverDefaults, receiverIssue, receiverPulse, sameReceiver, validCalibration,
} from './receiver_calibration';
import type { Axis, CalibrationAction, PicoCalibration, ReceiverProfile } from './receiver_calibration';
import type { PropoState } from './propo_profile';
import { ReceiverTrace } from './ReceiverTrace';
import './receiver_calibration.css';

const storageKey = receiverDefaults.schema;
const axes = ['steering', 'throttle'] as const;
const label = {steering: 'CH1 操舵', throttle: 'CH2 スロットル'};
const names = ['最小', '中立', '最大'];
const actions = {
  apply: 'RAM に適用', save: 'Flash に保存', restore: 'Flash から復元', reset: '基板の既定値に戻す',
};
const confirmation = {
  apply: '下書きで現在の RAM 設定を置き換えます。電源を切ると元に戻ります。',
  save: '現在の RAM 設定を Flash に保存し、次回起動時から使用します。未適用の下書きは含みません。',
  restore: 'Flash に保存済みの設定を RAM に戻します。RAM の未保存の変更は失われます。',
  reset: 'RAM をファームウェアのビルド時設定に戻します。Flash の保存値は保持します。',
};

interface ReceiverProps {
  current: boolean; sampleFresh: (at: number) => boolean; samples?: number[][];
  board: PropoState['board']; channels?: number[]; bridgeId?: string; receivedAt: number;
}

function restoreDraft(): ReceiverProfile {
  try {
    const stored = localStorage.getItem(storageKey) ?? localStorage.getItem('atd.receiver.v1');
    if (stored) return parseReceiver(stored);
  } catch { /* ローカル保存なしでも編集可能 */ }
  return receiverDefaults;
}

function PicoSettings({board, bridgeId, receivedAt, draft, source, current: fresh, sampleFresh}: ReceiverProps & {
  draft: ReceiverProfile; source: string;
}) {
  const [review, setReview] = useState<{action: CalibrationAction; key: string}>();
  const [sending, setSending] = useState(false);
  const [expected, setExpected] = useState<{
    source: string; action: CalibrationAction; after: number; calibration: PicoCalibration;
  }>();
  const [message, setMessage] = useState('');
  const current = validCalibration(board?.calibration) ? board.calibration : null;
  const blocked = calibrationWriteIssue(board, bridgeId) || (!fresh ? '新しい受信値を待っています。' : '');
  const key = JSON.stringify([source, current?.revision, current?.generation, draft]);
  const busy = sending || !!expected;
  const can = (action: CalibrationAction) => !!current && !blocked && !busy &&
    (action === 'apply' ? !receiverIssue(draft) && !sameReceiver(current.profile, draft)
      : action === 'save' ? current.dirty || !current.generation || board?.flash_state === 'RECOVERED'
      : action === 'restore' ? current.generation > 0 && current.dirty : true);
  useEffect(() => {setReview(undefined);}, [key, blocked]);

  // 成功応答と、それ以降に同じ基板から届いたステータスを照合する。
  useEffect(() => {
    if (!fresh || !expected || !current || expected.source !== source || receivedAt <= expected.after) return;
    const value = expected.calibration;
    if (current.revision === value.revision && current.generation === value.generation &&
        current.dirty === value.dirty && sameReceiver(current.profile, value.profile)) {
      setMessage(actions[expected.action] + '　完了。基板から再取得した設定と一致しました。');
      setExpected(undefined);
    }
  }, [expected, current, source, receivedAt, fresh]);
  useEffect(() => {
    if (!expected) return;
    const timer = setTimeout(() => {
      setExpected(undefined);
      setMessage('応答後の照合ができませんでした。接続先と基板設定を確認してください。');
    }, 5000);
    return () => clearTimeout(timer);
  }, [expected]);

  async function submit() {
    if (!sampleFresh(Date.now()) || !review || review.key !== key || !can(review.action) || !board || !current) return;
    const {action} = review;
    setSending(true); setReview(undefined); setMessage('');
    try {
      const result = await api<{applied: boolean; calibration: PicoCalibration; message?: string}>('propo/calibration', {
        action, instance_id: bridgeId, board_instance_id: board.instance_id, serial: board.serial,
        revision: current.revision, ...(action === 'apply' ? {profile: draft} : {}),
      });
      const value = result.calibration;
      if (!result.applied) throw Error(result.message || '基板が設定変更を受け付けませんでした。');
      if (!validCalibration(value) || (action === 'apply' && !sameReceiver(value.profile, draft)) ||
          (action === 'save' && !sameReceiver(value.profile, current.profile)) ||
          ((action === 'save' || action === 'restore') && (value.dirty || !value.generation)))
        throw Error('基板の応答が操作内容と一致しません。RAM と Flash の状態を確認してください。');
      setExpected({source, action, after: Date.now(), calibration: value});
    } catch (e) { setMessage((e as Error).message); }
    finally { setSending(false); }
  }
  return <div className="receiver-board">
    <div className="receiver-heading"><h4>Pico への反映</h4>
      <span>{current ? 'RAM 版 ' + current.revision + '　／　' + (current.generation
        ? 'Flash 第 ' + current.generation + ' 世代　' + (current.dirty ? '未保存の変更あり' : 'RAM と一致')
        : 'Flash 未保存') : 'RAM・Flash 未確認'}</span></div>
    {board?.flash_state === 'CORRUPT' && <p role="alert" className="inline-note">
      Flash の校正データが破損し、出力が禁止されています。RAM の内容を確認し、必要なら下書きを適用してから Flash に保存してください。</p>}
    {board?.flash_state === 'RECOVERED' && <p role="alert" className="inline-note">
      Flash の有効な保存データから復旧しました。RAM の設定を確認して保存すると、もう一方の領域を修復できます。</p>}
    <p>下書きを RAM に適用して照合し、次回起動時も使う場合は Flash に保存します。復元・既定値への変更後も下書きは残ります。</p>
    <div className="button-row wrapping">{(Object.keys(actions) as CalibrationAction[]).map(action =>
      <button type="button" key={action} disabled={!can(action)} className={'button' + (action === 'apply' ? ' primary' : '')}
        onClick={() => {setReview({action, key}); setMessage('');}}>{actions[action]}</button>)}</div>
    {review?.key === key && can(review.action) && <div className="receiver-confirm">
      <p><strong>Pico {board?.serial}　RAM 版 {current?.revision}</strong>　{confirmation[review.action]}</p>
      <div className="button-row wrapping">
        <button type="button" className="button primary" onClick={submit}>確認して実行</button>
        <button type="button" className="button" onClick={() => setReview(undefined)}>キャンセル</button>
      </div>
    </div>}
    {blocked && <p className="small-note">{blocked}</p>}
    <div role="status">{sending ? '基板からの応答待ち…' : expected ? '基板設定を再取得して照合中…' : message}</div>
  </div>;
}

export function ReceiverCalibration(props: ReceiverProps) {
  const {board, bridgeId, channels, current: fresh, sampleFresh} = props;
  const canCapture = fresh && !!channels;
  const capture = (action: () => void) => { if (sampleFresh(Date.now())) action(); };
  const [draft, setDraft] = useState(restoreDraft);
  const [target, setTarget] = useState({steering: draft.servo_neutral_us, throttle: 1500});
  const [message, setMessage] = useState('');
  const current = validCalibration(board?.calibration) ? board.calibration : null;
  const active = current?.profile ?? (board?.calibration === undefined
    ? boardProfile(board?.receiver_raw, board?.servo_neutral_us) : null);
  const issue = receiverIssue(draft);
  const [history, setHistory] = useState<{source: string; frame: number; samples: number[][]}>();
  const source = JSON.stringify([bridgeId, board?.instance_id, board?.serial]);
  const frame = board?.telemetry?.sbus_frames;
  useEffect(() => {
    if (!channels || frame === undefined) {setHistory(undefined); return;}
    setHistory(previous => {
      const same = previous?.source === source && previous.frame <= frame;
      if (same && previous.frame === frame) return previous;
      const samples = same ? previous.samples.slice(-4) : [];
      return {source, frame, samples: [...samples, channels.slice(0, 2)]};
    });
  }, [channels, frame, source]);
  const matches = active && sameReceiver(active, draft);

  function change(next: ReceiverProfile) {
    if (next.servo_neutral_us !== draft.servo_neutral_us)
      setTarget(current => ({...current, steering: next.servo_neutral_us}));
    setDraft(next);
    setMessage('');
    if (!receiverIssue(next)) {
      try { localStorage.setItem(storageKey, JSON.stringify(next)); }
      catch { setMessage('ブラウザに保存できません。JSON を保存してください。'); }
    }
  }
  function edit(axis: Axis, index: number, value: number) {
    const next = {...draft, [axis]: [...draft[axis]]};
    next[axis][index] = value;
    change(next);
  }
  function download(legacy = false) {
    const data = legacy ? legacyReceiver(draft) : draft;
    if (issue || !data) return;
    const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 2) + '\n'], {type: 'application/json'}));
    const link = document.createElement('a');
    link.href = url; link.download = legacy ? 'receiver-v1.json' : 'receiver.json'; link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }
  async function load(file: File) {
    try { change(parseReceiver(await file.text())); }
    catch (e) { setMessage(e instanceof SyntaxError ? '受信機設定の JSON を読み込めませんでした。' : (e as Error).message); }
  }

  return <section className="receiver-cal" aria-label="受信機の PWM 校正">
    <div className="receiver-heading"><h4>受信機の PWM 校正</h4>
      <span>{!active ? '基板設定は未確認' : matches ? '基板設定と一致' : '基板設定と差あり'}</span>
    </div>
    <p>プロポのトリム・サブトリムを 0、EPA を 100% にして、無操作時と両端の S.BUS raw を取得します。中立付近の揺れは不感帯で吸収します。</p>
    <p className="small-note">取得中もプロポ操作は有効です。端点取得前にモーターとサーボの駆動を切り離してください。低い EPA で端点を登録すると、その入力でフル出力になります。</p>
    <div className="receiver-heading"><h4>ブラウザの下書き</h4>
      <button type="button" className="button" disabled={!active || !!matches || !fresh} onClick={() => capture(() => active && change(active))}>基板設定を取り込む</button>
    </div>
    {!current && active && <p className="inline-note">旧版の基板情報です。不感帯は 0、出力端点は 1000／2000 µs として取り込みます。</p>}
    <div className="receiver-grid">{axes.map((axis, index) => {
      const raw = channels?.[index];
      const recent = history?.source === source && history.frame === frame && raw !== undefined
        ? history.samples.map(sample => sample[index]).sort((a, b) => a - b) : [];
      const pulse = raw !== undefined && !issue ? receiverPulse(draft, axis, raw) : null;
      const bandKey = `${axis}_deadband` as const;
      const band = draft[bandKey];
      const prefix = axis === 'steering' ? 'servo' : 'esc';
      const output = pwmLimits(draft, axis);
      return <fieldset key={axis}><legend>{label[axis]}</legend>
        <div className="receiver-readout">{raw !== undefined && !fresh ? '前回の raw' : '現在の raw'} <strong>{raw ?? '—'}</strong> → 下書きの出力 <strong>{pulse ?? '—'} µs</strong></div>
        <div className="receiver-history">
          <small>{recent.length === 5 ? '直近5回の範囲 ' + recent[0] + '〜' + recent[4] + ' ／ 中央値 ' + recent[2] : '受信待ち ' + recent.length + ' / 5'}</small>
          <button type="button" className="text-button" disabled={!canCapture || recent.length !== 5}
            aria-label={label[axis] + ' 中央値を中立に設定'} onClick={() => capture(() => edit(axis, 1, recent[2]))}>中央値を中立に設定</button>
        </div>
        <div className="receiver-points">{names.map((name, i) => <div key={name}>
          <label>{name} raw<input aria-label={label[axis] + ' ' + name + ' raw'} type="number" min={0} max={2047}
            value={Number.isFinite(draft[axis][i]) ? draft[axis][i] : ''} onChange={e => edit(axis, i, e.target.valueAsNumber)}/></label>
          <button type="button" className="text-button" disabled={!canCapture || raw === undefined}
            aria-label={label[axis] + ' ' + name + 'を取得'} onClick={() => capture(() => raw !== undefined && edit(axis, i, raw))}>現在値を取得</button>
        </div>)}</div>
        <div className="receiver-band">
          <label>不感帯 ± raw<input type="number" min={0} max={255} aria-label={label[axis] + ' 不感帯'}
            value={Number.isFinite(band) ? band : ''} onChange={e => change({...draft, [bandKey]: e.target.valueAsNumber})}/></label>
          {!issue && <small>{draft[axis][1] - band}〜{draft[axis][1] + band} raw で {output[1]} µs</small>}
        </div>
        <div className="receiver-points">{(axis === 'steering' ? ['最小', '直進', '最大'] : ['前進', '中立', '制動・後退']).map((name, i) => {
          const key = i === 1 ? 'servo_neutral_us' : i === 0 ? `${prefix}_min_us` as const : `${prefix}_max_us` as const;
          return <label key={name}>{name} [µs]<input type="number" aria-label={label[axis] + ' ' + name + ' PWM'}
            disabled={axis === 'throttle' && i === 1} min={i === 2 ? 1501 : 1000} max={i === 0 ? 1499 : 2000}
            value={Number.isFinite(output[i]) ? output[i] : ''} onChange={e => change({...draft, [key]: e.target.valueAsNumber})}/></label>;
        })}</div>
        <small>基板の raw　{active ? active[axis].join(' / ') + '　±' + active[bandKey] : '未取得'}<br/>
          基板の PWM　{active ? pwmLimits(active, axis).join(' / ') + ' µs' : '未取得'}</small>
        {!issue && (draft[axis][1] - draft[axis][0] - band < (index ? 1500 - output[0] : 500) ||
          draft[axis][2] - draft[axis][1] - band < (index ? output[2] - 1500 : 500)) &&
          <p className="inline-note">入力の幅が狭く、一部の PWM に届かない場合があります。端点と EPA を確認してください。</p>}
      </fieldset>;
    })}</div>
    <ReceiverTrace source={source} telemetry={channels ? board?.telemetry : null} samples={props.samples}
      canCapture={canCapture} sampleFresh={sampleFresh} edit={edit}/>
    {issue && <p role="alert" className="inline-note">{issue}</p>}
    <p className="small-note">直進 PWM は 1500 µs を基準に設定します。補正が +16 µs なら 1516 µs です。プロポ側のトリムと重ねないでください。ESC の中立は 1500 µs 固定です。</p>
    <h4>同じ PWM を出すための入力</h4>
    <div className="mapping-scroll"><table className="mapping-table"><thead><tr>
      <th>出力</th><th>目標 [µs]</th><th>プロポ raw</th><th>プロポ [µs]</th><th>HOST 指令</th><th>HOST [µs]</th><th>差 [µs]</th>
    </tr></thead><tbody>{axes.map(axis => {
      const row = pwmComparison(draft, axis, target[axis]);
      const [min, , max] = pwmLimits(draft, axis);
      return <tr key={axis}><td>{label[axis]}</td><td><input aria-label={label[axis] + ' 目標 PWM'} type="number"
        min={min} max={max} value={Number.isFinite(target[axis]) ? target[axis] : ''}
        onChange={e => setTarget({...target, [axis]: e.target.valueAsNumber})}/></td>
        <td>{row?.raw ?? '—'}</td><td>{row?.pulse ?? '—'}</td><td>{row?.normalized.toFixed(3) ?? '—'}</td>
        <td>{row?.host ?? '—'}</td><td>{row ? row.delta === 0 ? '0' : row.delta + '（到達不可）' : issue ? '—' : '範囲外'}</td></tr>;
    })}</tbody></table></div>
    <p className="small-note">下書きと標準極性に基づく計算です。HOST 操舵は直進補正を含む指令、HOST スロットルは前進が正です。実際の基板報告は手動走行モニター、端子波形は計測器で確認してください。</p>
    <PicoSettings {...props} source={source} draft={draft}/>
    <details><summary>下書きの保存・読み込みと初期化</summary>
      <p>有効な下書きはこのブラウザに保存します。JSON の読み込みや下書きの初期化だけでは、Pico の設定は変わりません。</p>
      <div className="button-row wrapping">
        <button type="button" className="button" disabled={!!issue} onClick={() => download()}>receiver.json を保存</button>
        <button type="button" className="button" onClick={() => change(receiverDefaults)}>下書きを初期化</button>
        <label>JSON 読込 <input type="file" accept=".json" onChange={e => {
          const file = e.target.files?.[0]; e.target.value = ''; if (file) void load(file);
        }}/></label>
      </div>
      <p className="small-note">旧ビルド用 v1 は不感帯 0・端点 1000／2000 µs のときだけ保存できます。v1 の読み込みにもこの値を使います。</p>
      <button type="button" className="button" disabled={!legacyReceiver(draft)} onClick={() => download(true)}>receiver-v1.json を保存</button>
    </details>
    {message && <p role="alert">{message}</p>}
  </section>;
}
