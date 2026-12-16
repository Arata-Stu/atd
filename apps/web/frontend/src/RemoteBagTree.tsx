import { useEffect, useRef, useState } from 'react';
import { bytes } from './api';
import type { RemoteEntry } from './types';
import { Icon } from './ui';

interface Folder {
  entries?: RemoteEntry[];
  loading: boolean;
  error?: string;
}

export function RemoteBagTree({ enabled, canReceive, selected, load, onSelect, onReceive }: {
  enabled: boolean;
  canReceive: boolean;
  selected: string[];
  load: (relative: string, signal: AbortSignal) => Promise<RemoteEntry[]>;
  onSelect: (relative: string, checked: boolean) => void;
  onReceive: (relative: string) => void;
}) {
  const [folders, setFolders] = useState<Record<string, Folder>>({});
  const [expanded, setExpanded] = useState<Set<string>>(() => new Set());
  const [refreshing, setRefreshing] = useState(false);
  const requests = useRef(new Map<string, AbortController>());
  const unmounted = useRef(false);

  useEffect(() => {
    unmounted.current = false;
    return () => {
      unmounted.current = true;
      for (const request of requests.current.values()) request.abort();
      requests.current.clear();
    };
  }, []);

  async function read(relative: string): Promise<RemoteEntry[] | undefined> {
    if (unmounted.current || requests.current.has(relative)) return;
    const request = new AbortController();
    requests.current.set(relative, request);
    setFolders(current => ({ ...current, [relative]: { ...current[relative], loading: true, error: undefined } }));
    try {
      const entries = await load(relative, request.signal);
      if (request.signal.aborted) return;
      setFolders(current => ({ ...current, [relative]: { entries, loading: false } }));
      return entries;
    } catch (error) {
      if (!request.signal.aborted) {
        setFolders(current => ({ ...current, [relative]: { ...current[relative], loading: false,
          error: (error as Error).message } }));
      }
    } finally {
      if (requests.current.get(relative) === request) requests.current.delete(relative);
    }
  }

  function toggle(relative: string) {
    const open = !expanded.has(relative);
    setExpanded(current => {
      const next = new Set(current);
      if (open) next.add(relative);
      else next.delete(relative);
      return next;
    });
    if (open && !folders[relative]?.entries) void read(relative);
  }

  async function refresh() {
    setRefreshing(true);
    async function refreshBranch(relative: string) {
      const entries = await read(relative);
      if (!entries) return;
      for (const entry of entries) {
        if (entry.is_dir && !entry.is_bag && expanded.has(entry.relative)) {
          await refreshBranch(entry.relative);
        }
      }
    }
    try {
      await refreshBranch('');
    } finally {
      if (!unmounted.current) setRefreshing(false);
    }
  }

  function branch(relative: string) {
    const folder = folders[relative];
    return <>
      {folder?.loading && <p className="remote-tree-note" role="status">読み込み中…</p>}
      {folder?.error && <p className="remote-tree-note transfer-error" role="alert">
        {folder.error} <button className="text-button" disabled={!enabled || refreshing} onClick={() => void read(relative)}>再取得</button>
      </p>}
      {folder?.entries?.length === 0 && <p className="remote-tree-note">このフォルダは空です</p>}
      {!!folder?.entries?.length && <ul className="remote-tree">
        {folder.entries.map(entry => {
          const open = expanded.has(entry.relative);
          return <li key={entry.relative}>
            {entry.is_bag ? <div className="remote-entry remote-tree-bag">
              <label className="remote-tree-label" title={entry.relative}>
                <input className="transfer-checkbox" type="checkbox" aria-label={`${entry.relative} を受信対象に選択`}
                  checked={selected.includes(entry.relative)} onChange={e => onSelect(entry.relative, e.target.checked)}/>
                <strong>{entry.name}</strong>
              </label>
              <span className="remote-tree-size" title={entry.bytes == null ? undefined : `${entry.bytes.toLocaleString('ja-JP')} B`}>
                {entry.bytes == null ? '容量不明' : bytes(entry.bytes)}
              </span>
              <button className="button small" disabled={!canReceive} onClick={() => onReceive(entry.relative)}>
                <Icon name="download" size={15}/>受信
              </button>
            </div> : <div className="remote-entry">
              <button className="remote-tree-folder" disabled={!enabled || !entry.is_dir} aria-expanded={open}
                title={entry.relative} onClick={() => toggle(entry.relative)}>
                <span className="remote-tree-chevron"><Icon name="chevron" size={14}/></span>
                <Icon name="folder" size={16}/><strong>{entry.name}</strong>
              </button>
            </div>}
            {!relative && !entry.is_bag && /^01-01(?:_(?:boot|session)-.+)?$/.test(entry.name) &&
              <p className="remote-tree-note">{entry.name === '01-01'
                ? '日付要確認 · 時計の未同期で複数日の記録が混在している可能性があります。'
                : '日付要確認 · ' + (entry.name.startsWith('01-01_boot-') ? 'Jetson の起動別' : '録画プロセス別') + 'に保存しています。'}</p>}
            {!entry.is_bag && open && <div className="remote-tree-branch">{branch(entry.relative)}</div>}
          </li>;
        })}
      </ul>}
    </>;
  }

  return <>
    <div className="remote-path remote-tree-root">
      <Icon name="folder" size={17}/><span>記録ディレクトリ</span>
      <button className="button small" disabled={!enabled || refreshing || !!folders['']?.loading}
        onClick={() => void refresh()}><Icon name="refresh" size={15}/>{folders['']?.entries ? '一覧を更新' : '一覧を取得'}</button>
    </div>
    <div className="remote-list">
      {folders[''] ? branch('') : <div className="card-empty">
        <Icon name="folder" size={32}/><h4>Jetson の記録を探す</h4><p>接続設定を保存し、「一覧を取得」を押してください。</p>
      </div>}
    </div>
  </>;
}
