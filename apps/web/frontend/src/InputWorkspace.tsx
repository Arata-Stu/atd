import { useCallback, useEffect, useRef, useState } from 'react';
import { api, availabilityText } from './api';
import { NumberInput } from './NumberInput';
import { Field, Icon, Tag } from './workspace_ui';
import { BUTTON_LABELS, TeleopSettingsPanel } from './TeleopSettingsPanel';
import { PropoSettingsPanel } from './PropoSettingsPanel';
import { RecordingStatusPanel } from './RecordingStatusPanel';
import { ManualDrivePanel } from './ManualDrivePanel';
import { ManualDriveReplay } from './ManualDriveReplay';
import type { Job } from './types';
import type { ManualDriveObservation } from './drive_monitor';
import { previewJoyAxis } from './joy_axis';
import type { AxisBinding } from './joy_axis';

interface ButtonBinding { source: 'button' | 'axis'; code: number; direction: number; threshold: number }
interface Profile { version: number; device: { vendor: number; product: number; name: string; unique: string }; axes: Record<string, AxisBinding>; buttons: Record<string, ButtonBinding> }
interface Sample { axes: number[]; buttons: number[]; stale?: boolean; age_s?: number; frame?: string }
interface InputState { connected: boolean; device_connected: boolean; ready: boolean; configuring: boolean | null; raw: Sample | null; normalized: Sample | null; identity?: { instance_id: string }; status?: { generation?: number; instance_id?: string; device?: { name?: string; path?: string }; axes?: { code: number; name?: string }[]; buttons?: { code: number; name?: string }[] }; button_capture?: { sequence: number; presses: { sequence: number; bindings: ButtonBinding[] }[] }; availability?: unknown; drive_monitor?: ManualDriveObservation }
interface ProfileResult { profile: Profile; revision: string | number | null; saved: boolean; connected: boolean; axes: string[]; buttons: string[] }
type Capture = { name: string; session: string; requestedAt: number } & (
  { kind: 'axes'; baseline: number[] } | { kind: 'buttons'; sequence: number }
);
const CAPTURE_TIMEOUT_MS = 10000;

function captureSession(state: InputState) {
  return JSON.stringify([state.identity?.instance_id, state.status?.instance_id, state.status?.generation]);
}
function hasIncompleteNumbers(profile: Profile): boolean {
  return !Number.isFinite(profile.device.vendor) || !Number.isFinite(profile.device.product)
    || Object.values(profile.axes).some(axis =>
      ![axis.code, axis.center, axis.negative, axis.positive, axis.deadzone].every(Number.isFinite))
    || Object.values(profile.buttons).some(button =>
      ![button.code, button.direction, button.threshold].every(Number.isFinite));
}

type InputProps = {notify: (message: string, error?: boolean) => void; onDirty: (value: boolean) => void};
export function InputWorkspace({notify, onDirty, jobs, onLog}: InputProps & {jobs: Job[]; onLog: (id: string) => void}) {
  const [view, setView] = useState(() => new URLSearchParams(window.location.hash.split('?')[1]).get('view') === 'bag' ? 'bag' : 'live');
  const dirty = useRef(false);
  const changes = useCallback((value: boolean) => { dirty.current = value; onDirty(value); }, [onDirty]);
  function select(next: 'live' | 'bag') {
    if (view === next || (dirty.current && !window.confirm('未保存の入力設定を破棄して切り替えますか？'))) return;
    changes(false);
    window.history.replaceState(null, '', next === 'bag' ? '#input?view=bag' : '#input');
    setView(next);
  }
  return <div className="content-page input-page">
    <div className="page-intro"><div><h2>コントローラ</h2></div></div>
    <div className="tabs" role="group" aria-label="入力の表示">
      <button className={view === 'live' ? 'active' : ''} aria-pressed={view === 'live'} onClick={() => select('live')}>ライブ・配置設定</button>
      <button className={view === 'bag' ? 'active' : ''} aria-pressed={view === 'bag'} onClick={() => select('bag')}>記録した走行</button>
    </div>
    {view === 'live' ? <LiveInput notify={notify} onDirty={changes}/> : <ManualDriveReplay jobs={jobs} onLog={onLog}/>}
  </div>;
}

function LiveInput({notify, onDirty}: InputProps) {
  const [status, setStatus] = useState<(InputState & {requestedAt: number; receivedAt: number}) | null>(null), [error, setError] = useState(''), [profile, setProfile] = useState<Profile | null>(null);
  const [revision, setRevision] = useState<string | number | null>(null), [saved, setSaved] = useState(false), [dirty, setDirty] = useState(false), [needsReload, setNeedsReload] = useState(false), [busy, setBusy] = useState(false);
  const [section, setSection] = useState<'axes' | 'buttons'>('axes'), [capture, setCapture] = useState<Capture | null>(null);
  const [teleopDirty, setTeleopDirty] = useState(false), [inputReceivedAt, setInputReceivedAt] = useState(0);
  const [propoDirty, setPropoDirty] = useState(false);
  const [device, setDevice] = useState<'joy' | 'propo'>('joy');
  const incomplete = !!profile && hasIncompleteNumbers(profile);
  useEffect(() => {
    const abort = new AbortController();
    api<ProfileResult>('input/profile', undefined, undefined, abort.signal).then(result => {
      if (abort.signal.aborted) return;
      setProfile(result.profile); setRevision(result.revision); setSaved(result.saved); setDirty(false);
    }).catch(e => { if (!abort.signal.aborted) notify(e.message, true); });
    return () => abort.abort();
  }, [notify]);
  useEffect(() => { onDirty(dirty || teleopDirty || propoDirty); }, [dirty, teleopDirty, propoDirty, onDirty]);
  useEffect(() => {
    let cancelled = false; let timer: ReturnType<typeof setTimeout>;
    async function poll() {
      const requestedAt = performance.now();
      try {
        const result = await api<InputState>('input/status');
        if (!cancelled) { setStatus({...result, requestedAt, receivedAt: performance.now()}); setInputReceivedAt(Date.now()); setError(''); }
      } catch (e) {
        if (!cancelled) { setError((e as Error).message); setStatus(null); }
      }
      if (!cancelled) timer = setTimeout(poll, 180);
    }
    void poll(); return () => { cancelled = true; clearTimeout(timer); };
  }, []);
  const fresh = !!status?.connected && !!status.device_connected && !!status.raw && !status.raw.stale;
  const raw = fresh ? status!.raw! : null, normalized = fresh && !status?.normalized?.stale ? status?.normalized : null;
  const axisCapabilities = status?.status?.axes;
  const configuring = status?.configuring === true;
  function monitorAxis(name: string, index: number) {
    if (!configuring) return normalized?.axes[index];
    const binding = profile?.axes[name];
    if (!raw || !binding || (axisCapabilities && !axisCapabilities.some(axis => axis.code === binding.code))) {
      return undefined;
    }
    return previewJoyAxis(raw.axes, binding);
  }
  const rawAxes = raw && (axisCapabilities
    ? axisCapabilities.map(({ code, name }) => ({ code, name, value: raw.axes[code] })).filter(axis => Number.isFinite(axis.value))
    : raw.axes.flatMap((value, code) => Math.abs(value) > .04 ? [{ code, name: '', value }] : []));
  const connectionIssue = error || (!status?.connected
    ? availabilityText(status?.availability) || '観測bridgeへの接続を待っています。接続先は右上の「Jetson 接続設定」で設定します。'
    : '');
  const edit = <K extends 'axes' | 'buttons'>(kind: K, name: string, patch: Partial<Profile[K][string]>) => {
    setProfile(current => current && { ...current, [kind]: { ...current[kind], [name]: { ...current[kind][name], ...patch } } });
    setDirty(true);
  };
  useEffect(() => {
    if (!capture) return;
    const timer = window.setTimeout(() => {
      setCapture(null);
      notify('入力を検出できませんでした。もう一度試してください', true);
    }, CAPTURE_TIMEOUT_MS);
    return () => window.clearTimeout(timer);
  }, [capture, notify]);
  useEffect(() => {
    if (!capture || !profile) return;
    if (device !== 'joy' || section !== capture.kind) { setCapture(null); return; }
    if (status && status.requestedAt < capture.requestedAt) return;
    if (!raw || !status?.configuring || captureSession(status) !== capture.session) {
      setCapture(null);
      notify('入力の接続または設定モードが変わりました。もう一度試してください', true);
      return;
    }
    if (capture.kind === 'buttons') {
      const press = status.button_capture?.presses.find(event => event.sequence > capture.sequence);
      if (!press) return;
      setCapture(null);
      if (press.sequence !== capture.sequence + 1 || press.bindings.length !== 1) {
        notify('ボタンを1つずつ押してください', true);
        return;
      }
      const binding = press.bindings[0];
      edit('buttons', capture.name, binding);
      notify(`${BUTTON_LABELS[capture.name] ?? capture.name} に ${binding.source === 'button' ? 'KEY' : 'ABS'} ${binding.code} を割り当てました`);
      return;
    }
    const moved = raw.axes.map((value, code) => ({ code, delta: Math.abs(value - (capture.baseline[code] ?? 0)) }))
      .sort((a, b) => b.delta - a.delta)[0];
    if (moved && moved.delta > .5) {
      setCapture(null);
      edit('axes', capture.name, { code: moved.code });
      notify(`${capture.name} を入力コード ${moved.code} に割り当てました`);
    }
  }, [status, capture, device, section]);
  async function run(action: () => Promise<void>) { setBusy(true); try { await action(); } catch (e) { notify((e as Error).message, true); } finally { setBusy(false); } }
  function editDevice<K extends keyof Profile['device']>(key: K, value: Profile['device'][K]) {
    if (!profile) return;
    setProfile({ ...profile, device: { ...profile.device, [key]: value } });
    setDirty(true);
  }
  async function detect(kind: 'axes' | 'buttons', name: string) {
    if (!raw) throw Error('新しい生入力を受信してから検出してください');
    if (!status?.configuring) throw Error('「設定を開始」で設定モードに入ってください');
    if (kind === 'axes') {
      setCapture({ kind, name, baseline: raw.axes, session: captureSession(status), requestedAt: status.requestedAt });
      return;
    }
    const requestedAt = performance.now();
    const current = await api<InputState>('input/status');
    if (!current.device_connected || !current.configuring || captureSession(current) !== captureSession(status)) {
      throw Error('DualSense の接続と設定モードを確認してください');
    }
    if (!current.button_capture) throw Error('ボタンの自動割り当てには Jetson の観測 bridge の更新が必要です');
    setCapture({ kind, name, sequence: current.button_capture.sequence, session: captureSession(current), requestedAt });
  }
  return <>
    <ManualDrivePanel connected={status?.connected === true} observation={status?.drive_monitor}
      requestedAt={status?.requestedAt} receivedAt={status?.receivedAt} bridgeId={status?.identity?.instance_id}
      connectionIssue={connectionIssue}/>
    <RecordingStatusPanel/>
    <div className="tabs" role="tablist" aria-label="入力デバイス"><button role="tab" id="input-tab-joy" aria-controls="input-panel-joy" aria-selected={device === 'joy'} className={device === 'joy' ? 'active' : ''} onClick={() => setDevice('joy')}>Bluetooth コントローラ{dirty || teleopDirty ? '（未保存）' : ''}</button><button role="tab" id="input-tab-propo" aria-controls="input-panel-propo" aria-selected={device === 'propo'} className={device === 'propo' ? 'active' : ''} onClick={() => setDevice('propo')}>プロポ・Pico{propoDirty ? '（未保存）' : ''}</button></div>
    <div role="tabpanel" id="input-panel-joy" aria-labelledby="input-tab-joy" style={{ display: device === 'joy' ? undefined : 'none' }}>
    <div className="controller-summary"><span className="controller-symbol"><Icon name="live" size={36}/></span><div><span className="eyebrow">CONNECTED DEVICE</span><h3>{status?.status?.device?.name || 'DualSense'}</h3><p>{status?.status?.device?.path || 'Bluetooth / USB · 接続先はJetson'}</p></div><div className="controller-state"><span className={'connection-indicator ' + (fresh ? 'online' : '')}><i/>{fresh ? '入力を受信中' : 'デバイス未接続'}</span><small>{status?.configuring ? '設定モード · 正規化出力は中立' : status?.ready ? 'Joy出力中' : 'Joy出力待機'}</small></div></div>
    <div className="input-columns">
      <section className="content-card monitor-card">
        <div className="card-heading">
          <h3>入力モニター</h3>
          <Tag>{raw ? '受信中' : '未受信'}</Tag>
        </div>
        {configuring && <p className="small-note">スティックとトリガーは、編集中の校正値でプレビューします。</p>}
        <div className="stick-monitors">
          {(['left', 'right'] as const).map((side, index) => {
            const x = monitorAxis(`${side}_x`, index * 2);
            const y = monitorAxis(`${side}_y`, index * 2 + 1);
            const label = side === 'left' ? '左スティック' : '右スティック';
            return <div className="stick-monitor" key={side}>
              <svg viewBox="0 0 140 140" role="img" aria-label={label}>
                <circle cx="70" cy="70" r="55" fill="#f3f6f4" stroke="#dce6df"/>
                <circle cx="70" cy="70" r="28" fill="none" stroke="#dce6df"/>
                <path d="M15 70h110M70 15v110" stroke="#dce6df"/>
                <circle cx={70 + (x ?? 0) * 45} cy={70 + (y ?? 0) * 45} r="11" fill={x !== undefined || y !== undefined ? '#298e72' : '#bbc8c1'}/>
              </svg>
              <strong>{label}</strong>
              <small>X {x?.toFixed(2) ?? '—'} / Y {y?.toFixed(2) ?? '—'}</small>
            </div>;
          })}
        </div>
        <div className="trigger-monitors">
          {(['l2', 'r2'] as const).map((name, index) => {
            const value = monitorAxis(name, index + 4);
            return <div key={name}><span>{name.toUpperCase()}</span>
              <div><i style={{ width: `${Math.max(0, Math.min(1, value ?? 0)) * 100}%` }}/></div>
              <b>{value?.toFixed(2) ?? '—'}</b>
            </div>;
          })}
        </div>
        <div className="joy-buttons">
          {['×', '○', '△', '□', 'L1', 'R1', 'L2', 'R2', 'Create', 'Options', 'PS', 'L3', 'R3', '↑', '↓', '←', '→'].map((label, index) =>
            <span key={index} className={normalized?.buttons[index] ? 'pressed' : ''}>{label}</span>)}
        </div>
        <div className="raw-input-summary">
          <span className="eyebrow">生入力</span>
          <div>{raw ? <>
            {rawAxes?.map(({ code, name, value }) => <span key={`a${code}`}>
              ABS {code}{name ? ` (${name})` : ''}: {value.toFixed(2)}
            </span>)}
            {raw.buttons.map((value, code) => value ? <span className="pressed" key={`b${code}`}>KEY {code}</span> : null)}
            {!rawAxes?.length && !raw.buttons.some(Boolean) && <p>操作されている入力はありません</p>}
          </> : <p>新しい生入力はありません</p>}</div>
        </div>
      </section>
    <section className="content-card input-config"><div className="card-heading"><h3>軸・ボタンの配置</h3><Tag>{dirty ? '未保存' : saved ? '保存済み' : '初期候補'}</Tag></div><div className="input-config-body"><div className="config-mode-bar"><Icon name="info" size={17}/><p>設定中は正規化出力を中立にします。保存・再読込・出力再開は別々に実行します。</p></div><div className="button-row wrapping"><button className="button" disabled={!status?.connected || busy || !!status?.configuring} onClick={() => void run(async () => { await api('input/configure', { enabled: true }); notify('設定モードを要求しました'); })}>設定を開始</button><button className="button primary" disabled={!profile || incomplete || !status?.configuring || !fresh || busy || !!capture || !dirty && saved} onClick={() => void run(async () => { const result = await api<ProfileResult>('input/profile', { profile, revision }, 'PUT'); setRevision(result.revision); setSaved(true); setDirty(false); setNeedsReload(true); notify('配置を保存しました。「再読込」でJetsonに反映してください'); })}><Icon name="save" size={15}/>保存</button><button className="button" disabled={!status?.configuring || !fresh || dirty || busy || !!capture} onClick={() => void run(async () => { await api('input/reload', {}); setNeedsReload(false); notify('配置を再読込しました。入力を離して出力を再開できます'); })}>再読込</button><button className="button" disabled={!status?.configuring || !fresh || dirty || needsReload || busy || !!capture} onClick={() => void run(async () => { await api('input/configure', { enabled: false }); notify('Joy出力の再開を要求しました。走行開始とは別の操作です'); })}>Joy出力を再開</button></div>{incomplete && <p className="inline-note">保存するには、軸・ボタンの配置と識別情報の数値欄を入力してください。</p>}{needsReload && <p className="inline-note">保存した配置はまだ再読込されていません。</p>}
    <div className="tabs"><button className={section === 'axes' ? 'active' : ''} onClick={() => setSection('axes')}>軸の校正</button><button className={section === 'buttons' ? 'active' : ''} onClick={() => setSection('buttons')}>ボタンの配置</button></div>
    {section === 'buttons' && !capture && <p className="small-note">設定モードで「押して登録」を選び、DualSense のボタンを1つ押します。</p>}
    {capture && <div className="inline-note">
      <span role="status">{capture.kind === 'buttons'
        ? `DualSense の ${BUTTON_LABELS[capture.name] ?? capture.name} を押してください（10秒）`
        : `DualSense の ${capture.name} を動かしてください（10秒）`}</span>
      <button className="text-button" onClick={() => setCapture(null)}>キャンセル</button>
    </div>}
    {profile && <><div className="mapping-scroll"><table className="mapping-table"><thead><tr><th>標準入力</th><th>入力コード</th><th>{section === 'axes' ? '形式' : '入力種別'}</th><th>{section === 'axes' ? '静止 / 負端 / 正端' : '方向 / 閾値'}</th><th>{section === 'axes' ? 'deadzone' : '生入力'}</th></tr></thead><tbody>{section === 'axes' ? Object.entries(profile.axes).map(([name, axis]) => <tr key={name}><td><strong>{name}</strong><button className="text-button" disabled={!fresh || !status?.configuring || busy || !!capture} onClick={() => void run(() => detect('axes', name))}>{capture?.kind === 'axes' && capture.name === name ? '検出中…' : '検出'}</button></td><td><NumberInput aria-label={`${name} 入力コード`} min="-1" value={axis.code} onValueChange={value => edit('axes', name, { code: value })}/></td><td><select aria-label={`${name} 形式`} value={axis.mode} onChange={e => edit('axes', name, { mode: e.target.value as AxisBinding['mode'] })}><option value="bipolar">−1 ～ 1</option><option value="unipolar">0 ～ 1</option></select></td><td><div className="calibration-inputs">{(['center', 'negative', 'positive'] as const).map(key => <label key={key}><small>{{ center: '静止', negative: '負端', positive: '正端' }[key]}</small><NumberInput step="0.01" aria-label={`${name} ${key}`} value={axis[key]} onValueChange={value => edit('axes', name, { [key]: value })}/><button className="text-button" disabled={!raw || axis.code < 0 || raw.axes[axis.code] === undefined} onClick={() => edit('axes', name, { [key]: raw!.axes[axis.code] })}>取得</button></label>)}</div></td><td><NumberInput aria-label={`${name} deadzone`} min="0" max="0.9" step="0.01" value={axis.deadzone} onValueChange={value => edit('axes', name, { deadzone: value })}/></td></tr>) : Object.entries(profile.buttons).map(([name, button]) => <tr key={name}><td><strong>{BUTTON_LABELS[name] ?? name}</strong><button className="text-button"
      aria-label={`${BUTTON_LABELS[name] ?? name} を押して登録`}
      disabled={!fresh || !status?.configuring || busy || !!capture}
      onClick={() => void run(() => detect('buttons', name))}
    >{capture?.kind === 'buttons' && capture.name === name ? '入力待ち…' : '押して登録'}</button></td><td><NumberInput aria-label={`${name} 入力コード`} min="-1" value={button.code} onValueChange={value => edit('buttons', name, { code: value })}/></td><td><select aria-label={`${name} 入力種別`} value={button.source} onChange={e => edit('buttons', name, { source: e.target.value as ButtonBinding['source'] })}><option value="button">ボタン</option><option value="axis">軸</option></select></td><td><div className="calibration-inputs"><label><small>方向</small><NumberInput aria-label={`${name} 方向`} min="-1" max="1" step="2" value={button.direction} onValueChange={value => edit('buttons', name, { direction: value })}/></label><label><small>閾値</small><NumberInput aria-label={`${name} 閾値`} min="0" max="1" step="0.01" value={button.threshold} onValueChange={value => edit('buttons', name, { threshold: value })}/></label></div></td><td>{raw && button.code >= 0 ? (button.source === 'axis' ? raw.axes[button.code]?.toFixed(2) : raw.buttons[button.code]) ?? '—' : '—'}</td></tr>)}</tbody></table></div><details><summary>コントローラの識別情報</summary><div className="field-grid">{(['vendor', 'product', 'name', 'unique'] as const).map(key => <Field key={key} label={key}>{key === 'vendor' || key === 'product'
      ? <NumberInput value={profile.device[key]} onValueChange={value => editDevice(key, value)}/>
      : <input type="text" value={profile.device[key]} onChange={e => editDevice(key, e.target.value)}/>}</Field>)}</div></details></>}
    {!profile && <p className="small-note">配置設定を読み込めません。右上の「Jetson 接続設定」とJetsonのbridgeを確認してください。</p>}<p className="small-note">ここでは物理入力から標準軸・ボタンへの配置を編集します。走行モード等の車両動作の割当とは別です。</p></div></section></div>
    <TeleopSettingsPanel normalized={normalized ?? null} inputReady={fresh && !!status?.ready} inputReceivedAt={inputReceivedAt} notify={notify} onDirty={setTeleopDirty}/>
    </div>
    <div role="tabpanel" id="input-panel-propo" aria-labelledby="input-tab-propo" style={{ display: device === 'propo' ? undefined : 'none' }}><PropoSettingsPanel notify={notify} onDirty={setPropoDirty}/></div>
  </>;
}
