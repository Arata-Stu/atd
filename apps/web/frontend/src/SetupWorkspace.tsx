import { useEffect, useState } from 'react';
import { api } from './api';
import { Icon } from './ui';
import './setup.css';

type Host = 'jetson' | 'notebook';
type State = 'ready' | 'pending' | 'unknown';
type Step = { id: string; title: string; state: State; detail: string; action: string };
type Progress = { host: Host; available: boolean; detail: string; steps: Step[]; map_id?: string | null };

const labels: Record<State, string> = { ready: '完了', pending: '要対応', unknown: '未確認' };

function StepLink({ id, mapId, onConnection }: { id: string; mapId?: string | null; onConnection: () => void }) {
  if (id === 'connection') return <button className="button small" onClick={onConnection}>Jetson 接続設定</button>;
  if (id === 'feedforward') return <div className="button-row wrapping">
    <a className="button small" href="#calibration">車両校正で表を選ぶ</a>
    <a className="button small" href="#live">ライブで表を適用</a>
  </div>;
  const map = mapId ? '#map?' + new URLSearchParams({map: mapId}) : '#map';
  const links: Record<string, [string, string]> = {
    vehicle_tf: ['#vehicle', '車両設定を開く'],
    auto_drive: ['#calibration?view=auto-drive', '出力校正を開く'],
    bag: ['#transfer', 'データ転送を開く'],
    cuvslam: [map, '地図とラインを開く'],
    vgl: [map, '地図とラインを開く'],
    pointcloud: [map, '地図とラインを開く'],
    line: [map, '地図とラインを開く'],
  };
  const link = links[id];
  return link && <a className="button small" href={link[0]}>{link[1]}<Icon name="arrow" size={13}/></a>;
}

function Milestones({ host, onConnection }: { host: Host; onConnection: () => void }) {
  const [revision, setRevision] = useState(0);
  const [progress, setProgress] = useState<Progress | null>(null);
  const [error, setError] = useState('');
  useEffect(() => {
    const abort = new AbortController();
    api<Progress>('setup/progress/' + host, undefined, undefined, abort.signal)
      .then(result => { if (!abort.signal.aborted) setProgress(result); })
      .catch((reason: Error) => { if (!abort.signal.aborted) setError(reason.message); });
    return () => abort.abort();
  }, [host, revision]);
  function refresh() {
    setProgress(null);
    setError('');
    setRevision(n => n + 1);
  }
  const vehicle = host === 'jetson';
  const title = vehicle ? '車両の初期設定' : '接続と地図の準備';
  const loading = !progress && !error;
  const steps = progress?.available ? progress.steps : [];
  const done = steps.filter(step => step.state === 'ready').length;
  const next = steps.find(step => step.state !== 'ready');
  return <section className="content-card setup-card" aria-label={title}>
    <header className="setup-card-header">
      <div><span className="setup-host">{vehicle ? 'Jetson' : 'Notebook'}</span><h3>{title}</h3></div>
      <div className="setup-controls">
        {steps.length > 0 && <span className="setup-count">{done} / {steps.length} 完了</span>}
        <button className="button small" onClick={refresh} disabled={loading}
          aria-label={(vehicle ? 'Jetson' : 'Notebook') + ' の進捗を再確認'}><Icon name="refresh" size={14}/>再確認</button>
      </div>
    </header>
    {loading ? <p className="setup-message" role="status">{vehicle ? 'Jetson の保存設定' : 'Notebook の保存データ'}を確認中…</p>
      : !progress?.available || error ? <div className="setup-unavailable">
        <strong>未確認</strong><p>{error || progress?.detail}</p>
        {vehicle && <><p>接続先と Jetson の観測 bridge の起動状態を確認してください。車両 TF、速度 FF 表、auto_drive.yaml は Jetson の Docker 内で <code>atd setup-status</code> を実行しても確認できます。</p>
          <button className="button small" onClick={onConnection}>Jetson 接続設定</button></>}
      </div> : <>
        {progress.detail && <p className="setup-message">{progress.detail}</p>}
        <ol className="setup-steps">{steps.map(step => <li key={step.id}
          aria-current={next === step ? 'step' : undefined} className={'setup-step ' + step.state}>
          <span className="setup-marker" aria-hidden="true">{step.state === 'ready' ? <Icon name="check" size={14}/>
            : step.state === 'unknown' ? '?' : <i/>}</span>
          <div className="setup-step-body">
            <div className="setup-step-title"><h4>{step.title}</h4><span>{labels[step.state]}</span></div>
            <p>{step.detail}</p>
            {next === step ? <div className="setup-action">
              <strong>次の作業</strong><p>{step.action}</p>
              <StepLink id={step.id} mapId={progress.map_id} onConnection={onConnection}/>
            </div> : step.state !== 'ready' && <details className="setup-action">
              <summary>作業手順</summary><p>{step.action}</p>
              <StepLink id={step.id} mapId={progress.map_id} onConnection={onConnection}/>
            </details>}
          </div>
        </li>)}</ol>
        {steps.length > 0 && !next && <div className="setup-complete">
          {vehicle ? <><p>車両の設定がそろいました。「車両設定」で TF の適用状態を確認できます。</p>
            <a className="button small" href="#vehicle">適用状態を確認</a></>
            : <><p>Notebook で地図の準備ができました。走行に使う地図を Jetson に転送できます。</p>
              <a className="button small" href="#transfer">データ転送を開く</a></>}
        </div>}
      </>}
  </section>;
}

export default function SetupWorkspace({ onConnection }: { onConnection: () => void }) {
  return <div className="content-page setup-page">
    <div className="page-intro"><div><h2>セットアップの進捗</h2>
      <p>保存した設定と地図データを表示します。Docker・ROS の準備状況は各ホストの <code>atd setup-status</code> で確認できます。</p></div></div>
    <div className="setup-columns">
      <Milestones host="jetson" onConnection={onConnection}/>
      <Milestones host="notebook" onConnection={onConnection}/>
    </div>
    <p className="setup-footnote">車両 TF は次回の bringup で反映されます。実車での自己位置の追跡と制動は別途確認してください。 <a href="#vehicle">TF の適用状態を確認</a></p>
  </div>;
}
