import { useEffect, useState } from 'react';
import { api } from './api';
import { fieldTitle, speedRange, tuningChanges, tuningLines, tuningNodes } from './drive_tuning';
import type { TuningDraft, TuningSnapshot, TuningTarget } from './drive_tuning';
import { parameterText, presetGroups, presetValues, sameParameters } from './parameter_presets';
import type { ParameterPreset } from './parameter_presets';
import type { Parameter } from './types';
import { Field, Modal } from './ui';
import './parameter_presets.css';

interface Props {
  target: TuningTarget; instance: string; connected: boolean; nodes: string[]; onClose: () => void;
}

export function ParameterPresetsDialog({target, instance, connected, nodes, onClose}: Props) {
  const library = 'live/parameter-presets';
  const scope = '?target=' + target;
  const driveNode = tuningNodes[target];
  const preference = 'atd.live.parameter-preset.' + target;
  const [presets, setPresets] = useState<ParameterPreset[] | null>(null);
  const [choice, setChoice] = useState('');
  const [customNode, setCustomNode] = useState('');
  const [busy, setBusy] = useState(false);
  const [revision, setRevision] = useState(0);
  const [error, setError] = useState('');
  useEffect(() => {
    const controller = new AbortController();
    api<{items: ParameterPreset[]}>(library + scope, undefined, 'GET', controller.signal)
      .then(({items}) => {
        if (controller.signal.aborted) return;
        let previous = '';
        try { previous = localStorage.getItem(preference) || ''; } catch { /* Optional browser preference. */ }
        if (items.some(p => p.id === previous)) setChoice(previous);
        setPresets(items);
      })
      .catch(e => { if (!controller.signal.aborted) setError((e as Error).message); });
    return () => controller.abort();
  }, [scope, preference, revision]);
  const availableDrive = nodes.includes(driveNode);
  const selected = choice || (presets?.length ? presets[0].id : availableDrive ? 'lookahead' : 'custom');
  const saved = presets?.find(p => p.id === selected);
  const group = presetGroups.find(g => g.id === selected);
  const custom = selected === 'custom';
  const node = saved?.node ?? (custom ? customNode || (availableDrive ? driveNode : nodes[0] || '') : driveNode);
  function choose(id: string, remember: boolean) {
    setChoice(id); setError('');
    if (remember) {
      try { localStorage.setItem(preference, id); } catch { /* Selection still works in this session. */ }
    }
  }
  async function remove() {
    if (!saved || busy || !window.confirm('プリセット「' + saved.name + '」を削除しますか？')) return;
    setBusy(true); setError('');
    try {
      await api(library + '/' + encodeURIComponent(saved.id) + scope, undefined, 'DELETE');
      setPresets(current => current?.filter(p => p.id !== saved.id) ?? []);
      setChoice('');
    } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }
  return <Modal title="パラメータプリセット" subtitle={target === 'jetson' ? 'Jetson' : 'Gazebo'}
    onClose={() => { if (!busy) onClose(); }}>
    {error && <p className="inline-note" role="alert">{error} {!presets &&
      <button className="button small" onClick={() => { setError(''); setRevision(n => n + 1); }}>再取得</button>}</p>}
    {!presets && !error && <p role="status">保存したプリセットを読み込み中…</p>}
    {presets && <div className="preset-dialog">
      <Field label="使うプリセット"><select value={selected} disabled={busy}
        onChange={e => choose(e.target.value, presets.some(p => p.id === e.target.value))}>
        {presets.length > 0 && <optgroup label="保存済み">{presets.map(p => <option key={p.id} value={p.id}>{p.name}</option>)}</optgroup>}
        <optgroup label="走行設定の項目">{presetGroups.map(g => <option key={g.id} value={g.id} disabled={!availableDrive}>{g.title}</option>)}</optgroup>
        <option value="custom">ノードから項目を選ぶ</option>
      </select></Field>
      {custom ? <Field label="対象ノード"><select value={node} disabled={busy || !nodes.length} onChange={e => setCustomNode(e.target.value)}>
        {node && !nodes.includes(node) && <option value={node}>{node}</option>}
        {nodes.map(name => <option key={name}>{name}</option>)}</select></Field>
        : <div className="preset-source"><code>{node}</code>{saved &&
          <button className="button small" disabled={busy} onClick={() => void remove()}>プリセットを削除</button>}</div>}
      <PresetEditor key={selected + '/' + node} node={node} group={group} preset={saved} scope={scope}
        target={target} instance={instance} active={connected && nodes.includes(node)} busy={busy} setBusy={setBusy}
        onSave={p => { setPresets(list => [...(list ?? []), p]); choose(p.id, true); }}/>
    </div>}
  </Modal>;
}

interface EditorProps {
  node: string; group?: typeof presetGroups[number]; preset?: ParameterPreset; scope: string;
  target: TuningTarget; instance: string; active: boolean; busy: boolean; setBusy: (value: boolean) => void;
  onSave: (preset: ParameterPreset) => void;
}

function PresetEditor({node, group, preset, scope, target, instance, active, busy, setBusy, onSave}: EditorProps) {
  const endpoint = 'live/parameters' + scope;
  const [items, setItems] = useState<Parameter[] | null>(null);
  const [draft, setDraft] = useState<Record<string, string>>({});
  const [checked, setChecked] = useState<string[]>([]);
  const [revision, setRevision] = useState(0);
  const [reading, setReading] = useState(false);
  const [uncertain, setUncertain] = useState(false);
  const [error, setError] = useState('');
  const [message, setMessage] = useState('');
  const [name, setName] = useState('');
  useEffect(() => {
    // A saved preset already contains its values. It can be applied without listing ROS parameters.
    if (!active || !node || (preset && revision === 0)) return;
    const abort = new AbortController();
    const query = new URLSearchParams({node});
    const names = preset ? Object.keys(preset.values) : group?.names;
    for (const key of names ?? []) query.append('names', key);
    if (group?.id === 'route') {
      query.append('names', 'available_lines');
      query.append('names', 'launch_speed_cap_mps');
    }
    setReading(true); setError('');
    api<TuningSnapshot>(endpoint + '&' + query, undefined, 'GET', abort.signal)
      .then(data => {
        if (abort.signal.aborted) return;
        if (data.node !== node || data.identity?.environment !== target || data.identity?.instance_id !== instance)
          throw Error('接続先が変わりました。プリセット画面を開き直してください。');
        setItems(data.items); setUncertain(false);
        if (revision) setMessage('現在値を再取得しました。');
      }).catch(e => {
        if (!abort.signal.aborted) { setUncertain(true); setError((e as Error).message); }
      })
      .finally(() => { if (!abort.signal.aborted) setReading(false); });
    return () => abort.abort();
  }, [node, endpoint, group, preset, revision, active, target, instance]);

  const writable = (items ?? []).filter(p => p.allowed === true && !p.read_only && p.name !== 'operator_paused');
  const visible = preset ? Object.entries(preset.values).map(([name, value]) => ({...writable.find(p => p.name === name), name, value}))
    : group ? group.names.flatMap(name => writable.filter(p => p.name === name)) : writable;
  const custom = !group && !preset;
  const rows = custom ? visible.filter(p => checked.includes(p.name)) : visible;
  const {values, error: typeIssue} = presetValues(rows, draft);
  const driveIssue = group && items ? tuningChanges(items, draft as TuningDraft).issue : '';
  const issue = typeIssue || driveIssue;
  const missing = !!group && !!items && visible.length < group.names.length || !!preset && !!items &&
    Object.keys(preset.values).some(key => !writable.some(p => p.name === key));
  const canUse = active && !busy && !reading && !missing && rows.length > 0 && !issue;
  const lines = tuningLines(items ?? []);
  const speedCap = group?.id === 'route' ? speedRange(items ?? []).max : undefined;
  function change(key: string, value: string) {
    setDraft(current => ({...current, [key]: value})); setError(''); setMessage('');
  }
  async function apply() {
    if (!canUse || uncertain) return;
    setBusy(true); setMessage(''); setError('');
    try {
      const result = await api<TuningSnapshot & {applied: boolean; values: Record<string, unknown>}>(endpoint,
        {preset: true, node, instance_id: instance, values});
      if (result.node !== node || result.identity?.environment !== target || result.identity?.instance_id !== instance ||
          result.applied !== true || !sameParameters(values, result.values)) throw Error('指定値の読戻しを確認できません。');
      // The write response contains only the submitted rows; keep unselected descriptors and line choices.
      setItems(previous => previous ? previous.map(p => Object.hasOwn(result.values, p.name) ? {...p, value: result.values[p.name]} : p)
        : result.items);
      setMessage(rows.length + ' 項目を一括適用し、読戻しを確認しました。');
    } catch (e) { setUncertain(true); setError((e as Error).message + ' 現在値を再取得してください。'); }
    finally { setBusy(false); }
  }
  async function save() {
    if (!canUse || !name.trim()) return;
    setBusy(true); setError(''); setMessage('');
    try {
      const response = await api<ParameterPreset>('live/parameter-presets' + scope, {name: name.trim(), node, values});
      onSave(response);
    } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }
  return <>
    {!active && <p className="inline-note" role="status">この接続先の対象ノードを確認できません。</p>}
    {reading && active && <p role="status">現在値を読み込み中…</p>}
    {missing && <p className="inline-note">このノードでは、選んだ項目の一部を変更できません。</p>}
    {speedCap !== undefined && <p className="small-note">起動時の速度上限 {speedCap} m/s</p>}
    {items && !visible.length && !missing && <p className="inline-note">このノードに変更が許可された項目はありません。</p>}
    <div className="preset-values">{visible.map(row => {
      const text = Object.hasOwn(draft, row.name) ? draft[row.name] : parameterText(row.value);
      const disabled = busy || reading || !active || (custom && !checked.includes(row.name));
      const title = fieldTitle(row.name);
      const current = items?.find(p => p.name === row.name);
      return <div className="preset-value" key={row.name}>
        <div>{custom && <input type="checkbox" aria-label={title + ' を含める'} disabled={busy || !active}
          checked={checked.includes(row.name)} onChange={e => {
            setChecked(e.target.checked ? [...checked, row.name] : checked.filter(n => n !== row.name)); setMessage('');
          }}/>}<label htmlFor={'preset-' + row.name}>{title}</label></div>
        {typeof row.value === 'boolean' || (row.name === 'line' && lines.length > 0)
          ? <select id={'preset-' + row.name} disabled={disabled} value={text} onChange={e => change(row.name, e.target.value)}>
            {(typeof row.value === 'boolean' ? ['true', 'false'] : lines).map(value => <option key={value}>{value}</option>)}</select>
          : <input id={'preset-' + row.name} type={typeof row.value === 'number' ? 'number' : 'text'}
            step="any" value={text} disabled={disabled} onChange={e => change(row.name, e.target.value)}/>}
        {current && (preset || text !== parameterText(current.value)) && <small>現在値 {parameterText(current.value)}</small>}
      </div>;
    })}</div>
    {(error || issue) && <p className="inline-note" role="alert">{error || issue}</p>}
    {uncertain && !error && <p className="inline-note">適用前に現在値を再取得してください。</p>}
    {message && <p role="status">{message}</p>}
    <div className="preset-actions">
      <button className="button small" disabled={!active || busy || reading}
        onClick={() => setRevision(n => n + 1)}>現在値を再取得</button>
      <button className="button primary" disabled={!canUse || uncertain} onClick={() => void apply()}>
        {rows.length || ''}{rows.length ? ' 項目を一括適用' : '一括適用'}</button>
    </div>
    <form className="preset-save" onSubmit={e => { e.preventDefault(); void save(); }}>
      <Field label="プリセット名"><input value={name} disabled={busy} onChange={e => setName(e.target.value)}
        placeholder={preset ? '別名で保存' : '例　低速試走'}/></Field>
      <button className="button" disabled={!canUse || !name.trim()}>Notebook に保存</button>
    </form>
  </>;
}
