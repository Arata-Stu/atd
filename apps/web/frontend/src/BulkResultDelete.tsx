import { useState } from 'react';
import { api } from './api';
import { Modal } from './ui';
import './job_history.css';

type Entry = { id: string; title: string; unavailable?: string };
type Props = {
  entries: Entry[];
  endpoint: string;
  onDeleted: (ids: string[]) => void;
};

export function BulkResultDelete({ entries, endpoint, onDeleted }: Props) {
  const [open, setOpen] = useState(false);
  return <>
    <button type="button" className="button small" disabled={!entries.length}
      onClick={() => setOpen(true)}>結果をまとめて削除</button>
    {open && <BulkResultDialog entries={entries} endpoint={endpoint} onDeleted={onDeleted} onClose={() => setOpen(false)}/>}
  </>;
}

function BulkResultDialog({ entries, endpoint, onDeleted, onClose }: Props & { onClose: () => void }) {
  const [selection, setSelection] = useState<Set<string>>(new Set());
  const [progress, setProgress] = useState<{ done: number; total: number } | null>(null);
  const [removed, setRemoved] = useState(0);
  const [errors, setErrors] = useState<{ id: string; message: string }[]>([]);
  const eligible = entries.filter(item => !item.unavailable);
  const targets = eligible.filter(item => selection.has(item.id));

  function toggle(id: string) {
    setSelection(previous => {
      const next = new Set(previous);
      if (next.has(id)) next.delete(id); else next.add(id);
      return next;
    });
  }

  async function remove() {
    if (progress || !targets.length) return;
    const deleted: string[] = [];
    const failures: typeof errors = [];
    setProgress({ done: 0, total: targets.length });
    setErrors([]);
    for (const item of targets) {
      try {
        const key = item.id.split('/').map(encodeURIComponent).join('/');
        await api(endpoint + '/' + key, undefined, 'DELETE');
        deleted.push(item.id);
      } catch (e) {
        failures.push({ id: item.id, message: (e as Error).message });
      }
      setProgress({ done: deleted.length + failures.length, total: targets.length });
    }
    if (failures.length) {
      setErrors(failures);
      setRemoved(count => count + deleted.length);
      setSelection(new Set(failures.map(item => item.id)));
      setProgress(null);
    } else {
      onClose();
    }
    if (deleted.length) onDeleted(deleted);
  }

  return <Modal title="評価結果をまとめて削除" subtitle="この履歴から削除する結果を選んでください。"
    onClose={() => { if (!progress) onClose(); }}>
    <div className="button-row">
      <button className="button small" disabled={!!progress || targets.length === eligible.length}
        onClick={() => setSelection(new Set(eligible.map(item => item.id)))}>削除可能な {eligible.length} 件を全選択</button>
      <button className="button small" disabled={!!progress || !targets.length} onClick={() => setSelection(new Set())}>選択を解除</button>
    </div>
    <div className="history-list">
      {entries.map(item => <label key={item.id} className="history-entry">
        <input type="checkbox" checked={!item.unavailable && selection.has(item.id)}
          disabled={!!progress || !!item.unavailable} onChange={() => toggle(item.id)}/>
        <span><strong>{item.title}</strong><small>{item.id}{item.unavailable && ' · ' + item.unavailable}</small></span>
      </label>)}
    </div>
    {progress && <p role="status">削除処理中 {progress.done} / {progress.total} 件</p>}
    {removed > 0 && <p role="status">{removed} 件を削除しました。</p>}
    {errors.length > 0 && <div role="alert"><p>{errors.length} 件を削除できませんでした。</p>
      <ul>{errors.map(error => <li key={error.id}>{error.id}　{error.message}</li>)}</ul>
    </div>}
    <div className="modal-actions button-row">
      <button className="button" disabled={!!progress} onClick={onClose}>閉じる</button>
      <button className="button danger" disabled={!!progress || !targets.length} onClick={() => void remove()}>
        {targets.length} 件を削除
      </button>
    </div>
  </Modal>;
}
