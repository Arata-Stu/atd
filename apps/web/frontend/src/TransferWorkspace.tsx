import { useEffect, useState } from 'react';
import { api } from './api';
import { receivedBag } from './calibration';
import { RemoteBagTree } from './RemoteBagTree';
import { TransferProgress } from './TransferProgress';
import { loadTransferPresets, transferNetwork } from './transferPresets';
import type { Job, MapDocument, RemoteEntry } from './types';
import { Field, Icon } from './ui';
import type { JetsonConnection } from './JetsonConnectionDialog';

export function TransferWorkspace({ connection, onConnection, notify, onJob, onLog, jobs, onCalibration }: {
  connection: JetsonConnection | null; onConnection: () => void;
  notify: (message: string, error?: boolean) => void; onJob: (id?: string) => void; onLog: (id: string) => void;
  jobs: Job[]; onCalibration: (bag: string) => void;
}) {
  const pullJob = jobs.find(job => job.action === 'pull');
  const pushJob = jobs.find(job => job.action === 'push');
  const transferring = [pullJob, pushJob].some(job => job?.status === 'starting' || job?.status === 'running');
  const lastReceived = receivedBag(pullJob);
  const [selectedBags, setSelectedBags] = useState<string[]>([]);
  const [busy, setBusy] = useState(false);
  const [maps, setMaps] = useState<MapDocument[]>([]);
  const [map, setMap] = useState(() => new URLSearchParams(window.location.hash.split('?')[1]).get('map') ?? '');
  useEffect(() => {
    const abort = new AbortController();
    api<{ items: MapDocument[] }>('maps', undefined, undefined, abort.signal)
      .then(result => setMaps(result.items)).catch(e => { if (!abort.signal.aborted) notify(e.message, true); });
    return () => abort.abort();
  }, [notify]);

  async function run(action: () => Promise<void>) {
    setBusy(true);
    try { await action(); } catch (e) { notify((e as Error).message, true); } finally { setBusy(false); }
  }

  const canTransfer = !!connection?.host && !busy;
  const selectedMap = maps.find(item => item.id === map);
  const source = selectedMap?.source as Record<string, unknown> | undefined;

  async function browse(relative: string, signal: AbortSignal) {
    const { items } = await api<{ items: RemoteEntry[] }>(
      'transfer/browse', { relative, expected_connection: connection }, undefined, signal);
    return items;
  }
  function transfer(direction: 'pull' | 'push', target: string | string[]) {
    if (!connection || !canTransfer || transferring) return;
    const multiple = Array.isArray(target);
    const network = transferNetwork(connection.host, loadTransferPresets());
    const action = multiple ? `rosbag ${target.length} 件を受信` : direction === 'pull'
      ? `rosbag「${target}」を受信` : `地図「${target}」を送信`;
    if (!network.isUsb && !window.confirm(
      `現在の接続先は ${network.label}（${connection.user}@${connection.host}）です。\nUSB 用の宛先以外で${action}しますか？`
    )) return;
    void run(async () => {
      const body = multiple ? { relatives: target } : direction === 'pull' ? { relative: target } : { id: target };
      const job = await api<Job>(`transfer/${multiple ? 'pull-batch' : direction}`, { ...body, expected_connection: connection });
      onJob(job.id);
      if (multiple) setSelectedBags([]);
      notify(action + 'するジョブを開始しました');
    });
  }
  return <div className="content-page transfer-page">
    <div className="page-intro"><div><h2>データ転送</h2>
      <p>{connection?.host ? `転送先 · ${connection.user}@${connection.host}` : 'Jetson の接続先が未設定です。'}</p></div>
      <button className="button" onClick={onConnection}><Icon name="settings" size={16}/>接続設定</button>
    </div>
    <div className="transfer-columns">
      <section className="content-card">
        <div className="card-heading"><div className="transfer-direction"><span className="direction-icon"><Icon name="download"/></span><div><span className="eyebrow">JETSON → NOTEBOOK</span><h3>rosbag を受信</h3></div></div></div>
        {selectedBags.length > 0 && <div className="transfer-selection">
          <button className="button primary small" disabled={!canTransfer || transferring}
            onClick={() => transfer('pull', selectedBags)}>選択した {selectedBags.length} 件を順次受信</button>
          <button className="text-button" onClick={() => setSelectedBags([])}>選択を解除</button>
        </div>}
        <RemoteBagTree key={JSON.stringify(connection)} enabled={canTransfer} canReceive={canTransfer && !transferring}
          selected={selectedBags} load={browse}
          onSelect={(relative, checked) => setSelectedBags(items => checked
            ? [...items, relative] : items.filter(id => id !== relative))}
          onReceive={relative => transfer('pull', relative)}/>
        <TransferProgress job={pullJob}/>
        <div className="card-footnote">記録を停止したbagのディレクトリ全体を転送します。
          {pullJob && <button className="text-button" onClick={() => onLog(pullJob.id)}>実行ログ</button>}{lastReceived && <div className="calibration-pull-link"><span>受信済み · {lastReceived}</span><button className="button small" onClick={() => onCalibration(lastReceived)}>この bag を車両校正へ<Icon name="arrow" size={14}/></button></div>}</div>
      </section>
      <section className="content-card">
        <div className="card-heading"><div className="transfer-direction"><span className="direction-icon upload"><Icon name="upload"/></span><div><span className="eyebrow">NOTEBOOK → JETSON</span><h3>地図を送信</h3></div></div></div>
        <div className="send-content"><Field label="送信する地図"><select value={map} onChange={e => setMap(e.target.value)}><option value="">保存済みの地図を選択</option>{maps.map(item => <option key={item.id} value={item.id}>{item.title || item.id} · rev {item.revision}</option>)}</select></Field>
          <div className="transfer-route"><span>このPC<strong>地図・HDMap・ライン</strong></span><Icon name="arrow"/><span>Jetson<strong>{connection?.host || '未設定'}</strong></span></div>
          <p className="small-note">{map && !source?.cuvslam_ready && source?.kind !== 'nvidia_offline' && <strong>この地図はHDMapのみです。自己位置推定用のNVIDIA地図は含みません。<br/></strong>}地図を検証してから新しいディレクトリに配置します。転送した地図の走行への適用は別の操作です。</p>
          <button className="button primary full" disabled={!canTransfer || transferring || !selectedMap} onClick={() => transfer('push', map)}><Icon name="upload" size={17}/>地図を送信する</button>
        </div>
        <TransferProgress job={pushJob}/>
        {pushJob && <div className="card-footnote"><button className="text-button" onClick={() => onLog(pushJob.id)}>実行ログ</button></div>}
      </section>
    </div>
  </div>;
}
