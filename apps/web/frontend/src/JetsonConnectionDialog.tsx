import { useEffect, useRef, useState } from 'react';
import { api } from './api';
import { Field, Icon } from './ui';
import { NumberInput } from './NumberInput';
import { addTransferPreset, BUILTIN_TRANSFER_PRESETS, loadTransferPresets, saveTransferPresets } from './transferPresets';

export interface JetsonConnection {
  host: string; user: string; port: number; record_root: string; map_root: string; bridge_port: number;
}

const labels = { host: 'ホスト名 / IP', user: 'SSHユーザー', port: 'SSHポート', bridge_port: '観測ポート' };

export function JetsonConnectionDialog({ connection, loadError, retry, onSave, onClose }: {
  connection: JetsonConnection | null; loadError: string; retry: () => void;
  onSave: (connection: JetsonConnection) => void; onClose: () => void;
}) {
  const dialog = useRef<HTMLDialogElement>(null);
  useEffect(() => {
    if (dialog.current && !dialog.current.open) dialog.current.showModal();
  }, []);

  return <dialog ref={dialog} className="modal jetson-connection-dialog" aria-labelledby="jetson-connection-title" onClose={onClose}>
    <header><div><h2 id="jetson-connection-title">Jetson 接続設定</h2>
      <p>ライブ・コントローラ・データ転送で共通の接続先を使います。</p></div>
      <button className="icon-button" aria-label="接続設定を閉じる" onClick={() => dialog.current?.close()}><Icon name="close"/></button>
    </header>
    {connection ? <ConnectionForm connection={connection} onSave={onSave}/> : loadError
      ? <><p role="alert">{loadError}</p><button className="button" onClick={retry}>接続設定を再取得</button></>
      : <p role="status">接続設定を読み込み中…</p>}
  </dialog>;
}

function ConnectionForm({connection, onSave}: {connection: JetsonConnection; onSave: (value: JetsonConnection) => void}) {
  const [draft, setDraft] = useState(() => connection.host
    ? connection : { ...connection, host: BUILTIN_TRANSFER_PRESETS[0].host });
  const [customPresets, setCustomPresets] = useState(loadTransferPresets);
  const [preset, setPreset] = useState<{name: string; host: string} | null>(null);
  const [presetError, setPresetError] = useState('');
  const [busy, setBusy] = useState(false), [error, setError] = useState('');
  const range = (value: number, min: number) => Number.isInteger(value) && value >= min && value <= 65535;
  const valid = [draft.host, draft.user].every(value => value.trim()) && range(draft.port, 1) && range(draft.bridge_port, 1024)
    && [draft.record_root, draft.map_root].every(value => value.trim().startsWith('/'));

  async function save() {
    setBusy(true); setError('');
    try { onSave(await api<JetsonConnection>('connection', draft, 'PUT')); }
    catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }

  return <>
    <form onSubmit={e => { e.preventDefault(); if (valid && !busy) void save(); }}>
      <fieldset className="transfer-settings" disabled={busy}>
        <div className="transfer-presets" role="group" aria-label="IP プリセット">
          {[...BUILTIN_TRANSFER_PRESETS, ...customPresets].map(item => <button key={item.host} type="button"
            className="transfer-preset" aria-pressed={draft.host === item.host} onClick={() => setDraft({...draft, host:item.host})}>
            <strong>{item.name}</strong><span>{item.host}</span>
          </button>)}
          <button type="button" className="button small" onClick={() => {
            setPresetError(''); setPreset({name:'', host:draft.host});
          }}><Icon name="plus" size={15}/>プリセットを追加</button>
        </div>
        <div className="connection-fields">{(['host', 'user', 'port', 'bridge_port'] as const).map(key =>
          <Field key={key} label={labels[key]}>{key === 'port' || key === 'bridge_port'
            ? <NumberInput required value={draft[key]} min={key === 'port' ? 1 : 1024} max={65535} onValueChange={value => setDraft({...draft, [key]:value})}/>
            : <input required value={draft[key]} onChange={e => setDraft({...draft, [key]:e.target.value})}/>}</Field>
        )}</div>
        <details>
          <summary>Jetson のデータディレクトリ</summary>
          <div className="field-grid">{(['record_root', 'map_root'] as const).map(key =>
            <Field key={key} label={key === 'record_root' ? '記録ディレクトリ' : '地図ディレクトリ'}>
              <input value={draft[key]} onChange={e => setDraft({...draft, [key]:e.target.value})}/>
            </Field>
          )}</div>
        </details>
        {error && <p role="alert" className="transfer-error">{error}</p>}
        <div className="modal-actions"><button className="button primary" disabled={!valid || !!preset}><Icon name="save" size={16}/>{busy ? '保存中…' : '接続設定を保存'}</button></div>
      </fieldset>
    </form>
    {preset && <form className="jetson-preset-editor" onSubmit={e => {
      e.preventDefault();
      try {
        const next = addTransferPreset(loadTransferPresets(), preset.name, preset.host);
        saveTransferPresets(next); setCustomPresets(next);
        setDraft({...draft, host:preset.host.trim()}); setPreset(null);
      } catch (e) { setPresetError((e as Error).message); }
    }}>
      <h3>IP プリセットを追加</h3>
      <Field label="プリセット名"><input autoFocus required value={preset.name} onChange={e => setPreset({...preset, name:e.target.value})}/></Field>
      <Field label="プリセットのホスト名 / IP"><input required value={preset.host} onChange={e => setPreset({...preset, host:e.target.value})}/></Field>
      {presetError && <p role="alert" className="transfer-error">{presetError}</p>}
      <div className="modal-actions"><button type="button" className="button" onClick={() => setPreset(null)}>キャンセル</button><button className="button">追加して選択</button></div>
    </form>}
  </>;
}
