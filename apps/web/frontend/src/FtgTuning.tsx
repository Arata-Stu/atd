import {useState} from 'react';
import {api} from './api';
import type {FtgSample} from './workspace_types';

const fields = [
  ['左右の余裕', 20, 120, 1, 55],
  ['前後の余裕', 35, 150, 1, 55],
  ['片壁との目標距離', 100, 600, 1, 350],
  ['候補数', 21, 41, 2, 21],
  ['経路の確認間隔', 20, 35, 5, 35],
] as const;

const same = (a?:number[], b?:number[]) => !!a && !!b && a.join() === b.join();

export function FtgTuning({instance, sample, initial}: {
  instance:string; sample?:FtgSample|null; initial:number[];
}) {
  const [text, setText] = useState(() => initial.map(String));
  const [base, setBase] = useState(initial);
  const [previous, setPrevious] = useState<number[]>();
  const [busy, setBusy] = useState(false);
  const [notice, setNotice] = useState('');
  const [error, setError] = useState('');
  const active = sample?.tuning;
  const draft = text.map(Number);
  const valid = fields.every(([,min,max,step],i) =>
    Number.isInteger(draft[i]) && draft[i]>=min && draft[i]<=max && (draft[i]-min)%step===0);
  const synced = same(base, active);
  const dirty = !same(active, draft);
  const comparison = sample?.comparison;
  const disabled = !instance || !active || busy || !synced;
  const edit = (values:string[]) => { setText(values); setError(''); setNotice(''); };
  async function submit(operation:'apply'|'compare'|'save'|'load') {
    if (disabled || !active) return;
    setBusy(true); setError(''); setNotice('');
    try {
      const result = await api<{values:number[];identity:{instance_id:string}}>('live/ftg-tuning', {
        instance_id: instance, operation, current:active, draft:operation==='load'?active:draft,
      });
      if (result.identity?.instance_id !== instance) throw new Error('接続先が変わりました');
      if (operation === 'load') {
        edit(result.values.map(String));
        setNotice('保存値を編集中の欄に読み込みました');
      } else if (operation === 'apply') {
        setPrevious(active); setBase(draft);
        setNotice('RAM に反映しました。再起動後も使う場合は保存してください');
      } else if (operation === 'compare') {
        setNotice('20 秒間、同じ Depth で比較します。走行には現行値を使用します');
      } else setNotice('Jetson の ftg_tuning.yaml に保存しました');
    } catch (e) {
      setError(e instanceof Error ? e.message : '反映を確認できません');
    } finally { setBusy(false); }
  }
  return <section className="ftg-tune" aria-label="FTG リアルタイム調整">
    <header><b>経路の調整</b><span>現行 → 編集中</span></header>
    {fields.map(([label,min,max,step],i) => <div className="ftg-field-row" key={label}>
      <label htmlFor={'ftg-value-'+i}>{label} <small>{i===3?'本':'mm'}</small></label>
      <output>{active?.[i] ?? '—'}</output>
      <input id={'ftg-value-'+i} type="number" min={min} max={max} step={step} value={text[i]}
        disabled={busy} onChange={e=>edit(text.map((v,k)=>k===i?e.target.value:v))}/>
      <input type="range" aria-label={label+'の調整'} min={min} max={max} step={step}
        value={draft[i]} disabled={busy} onChange={e=>edit(text.map((v,k)=>k===i?e.target.value:v))}/>
    </div>)}
    {valid && sample?.body && <p>編集中の必要幅　<strong>{Math.round(sample.body[0]*1000)+2*draft[0]} mm</strong></p>}
    {comparison && sample && <div className="ftg-trial">
      <div><b>同一フレーム</b><span>候補</span><span>速度</span><span>通過距離</span></div>
      <div><b>現行</b><span>{sample.diagnostics?.passed ?? '—'}/{active?.[3]}</span>
        <span>{sample.target_speed_mps.toFixed(2)} m/s</span><span>{sample.clearance_m.toFixed(2)} m</span></div>
      <div><b>{same(comparison.tuning,draft)?'編集案':'前の案'}{comparison.trajectory.length?' · 紫破線':''}</b>
        <span>{comparison.passed}/{comparison.tuning[3]}</span><span>{comparison.speed.toFixed(2)} m/s</span>
        <span>{comparison.clearance.toFixed(2)} m</span></div>
    </div>}
    <div className="ftg-actions">
      <button className="button small" disabled={disabled || !valid || !dirty || sample?.state==='waiting_input'}
        onClick={()=>void submit('compare')}>比較 20 秒</button>
      <button className="button small primary" disabled={disabled || !valid || !dirty}
        onClick={()=>void submit('apply')}>RAM に適用</button>
      <button className="button small" disabled={disabled || dirty} onClick={()=>void submit('save')}>YAML 保存</button>
      <button className="button small" disabled={disabled} onClick={()=>void submit('load')}>保存値を読込</button>
    </div>
    <div className="ftg-reset">
      <button disabled={!active || busy} onClick={()=>{if(active){setBase(active);edit(active.map(String));}}}>現行値に戻す</button>
      <button disabled={!previous || busy} onClick={()=>previous && edit(previous.map(String))}>適用前の値</button>
      <button disabled={busy} onClick={()=>edit(fields.map(f=>String(f[4])))}>標準値</button>
    </div>
    <p role="status" className={error || !valid ? 'ftg-error' : ''}>{error || (!active ? '判定の更新待ち' :
      !synced ? '最新の判定を待っています。値が異なる場合は「現行値に戻す」を選んでください' :
      !valid ? '範囲と刻みを確認してください' : busy ? 'Jetson に確認中…' : notice)}</p>
    <p>適用すると次の計画から走行に反映されます。余裕を小さくすると接触のリスクが増えます。保存値は次回の評価・走行で共通です。</p>
  </section>;
}
