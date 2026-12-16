import { useEffect, useMemo, useState } from 'react';
import { api } from './api';
import { Modal } from './ui';
import { MapCanvas } from './MapCanvas';
import { LINE_NAMES } from './planning_view';
import type { GenerationSettings, Line, LineKind, MapDocument, Point } from './types';
import './line_history.css';

interface Review {rating:string; favorite:boolean; note:string}
interface Trial extends Review {
  id:string; kind:LineKind; settings:Partial<GenerationSettings>; requested_at:number; first:number|null; action:string;
  count:number; mae:number|null; peak:number|null; speed:number|null; compatible:boolean;
}
type Sample = [number,number,number,number,number,number];
interface Detail {id:string; bags:string[]; segments:Sample[][]; line:Line}
interface Props {doc:MapDocument; onClose:()=>void; adopt:(id:string,name:string)=>Promise<void>}
const colors = ['#086aa6','#b5471f'];
const format = (value?:number|null) => value == null ? '—' : value.toFixed(2);
const timestamp = (s:number) => new Date(s*1000).toLocaleString('ja-JP',{hour12:false});

function Plot({items,field}: {items:Detail[]; field:3|4}) {
  let end = 0, maximum = .01;
  for (const item of items) for (const segment of item.segments) for (const row of segment) {
    end = Math.max(end,row[0]-item.segments[0][0][0]);
    maximum = Math.max(maximum,Math.abs(row[field]));
  }
  if (!end) return null;
  return <figure><figcaption>{field===3?'推定速度 [m/s]':'横偏差 [m]'}　±{format(maximum)}　観測開始から {end.toFixed(1)} 秒</figcaption>
    <svg viewBox="0 0 800 84" preserveAspectRatio="none">
      <path d="M0 42H800" stroke="#bbcdc3"/>
      {items.map((item,i) => item.segments.map((rows,j) => <polyline key={i+'-'+j} fill="none"
        stroke={colors[i]} strokeWidth="1.5" vectorEffect="non-scaling-stroke"
        points={rows.map(r => ((r[0]-item.segments[0][0][0])*800/end).toFixed(1)+','+(42-r[field]*40/maximum).toFixed(1)).join(' ')}/>))}
    </svg>
  </figure>;
}

export default function LineHistory({doc,onClose,adopt}:Props) {
  const url = 'maps/'+encodeURIComponent(doc.id)+'/line-history';
  const [rows,setRows] = useState<Trial[]>([]), [ids,setIds] = useState<string[]>([]);
  const [details,setDetails] = useState<Detail[]>([]);
  const [message,setMessage] = useState('履歴を読み込み中…'), [busy,setBusy] = useState(false);
  const [starred,setStarred] = useState(false), [destination,setDestination] = useState('');
  const [draft,setDraft] = useState<Review | null>(null);
  const selected = ids.map(id => rows.find(row => row.id===id)!);
  const first = selected[0];
  const review = draft ?? {rating:first?.rating ?? '',note:first?.note ?? '',favorite:first?.favorite ?? false};
  const discard = () => !draft || window.confirm('未保存の評価とメモを破棄しますか？');
  useEffect(() => {
    const abort = new AbortController();
    api<Trial[]>(url,undefined,'GET',abort.signal).then(data => {
      if (abort.signal.aborted) return;
      setRows(data); setIds(data.slice(0,1).map(r=>r.id));
      setMessage(data.length ? '' : 'ライブの「ライン編集」で走行に反映すると、ここに履歴が残ります。');
    }).catch(e=>{if (!abort.signal.aborted) setMessage(e.message);});
    return () => abort.abort();
  },[url]);
  useEffect(() => {
    setDetails([]);
    if (!ids.length) return;
    const abort = new AbortController();
    setDestination(doc.id.slice(0,85)+'_'+ids[0].slice(0,8));
    Promise.all(ids.map(id=>api<Detail>(url+'/'+id,undefined,'GET',abort.signal))).then(items=>{
      if (!abort.signal.aborted) setDetails(items);
    }).catch(e=>{if (!abort.signal.aborted) setMessage(e.message);});
    return () => abort.abort();
  },[ids,url,doc.id]);
  const ready = !!first && details.length === ids.length && details.every((d,i)=>d.id===ids[i]);
  const layers = useMemo(()=>details.map((item,i)=>({color:colors[i], planned:item.line.points,
    observed:item.segments.map(rows=>rows.map(r=>[r[1],r[2]] as Point))})),[details]);
  function select(id:string,compare:boolean) {
    if (busy || (!compare && !discard())) return;
    if (!compare) setDraft(null);
    setMessage('');
    setIds(compare && first ? ids[1]===id ? [first.id] : [first.id,id] : [id]);
  }
  async function save() {
    if (!draft) return;
    setBusy(true);
    try {
      const saved = await api<Review>(url+'/'+first.id,draft,'PUT');
      setRows(rows.map(r=>r.id===first.id?{...r,...saved}:r)); setDraft(null); setMessage('評価を保存しました。');
    } catch(e) {setMessage((e as Error).message);} finally {setBusy(false);}
  }
  async function publish() {
    setBusy(true);
    try {await adopt(first.id,destination);} catch(e) {setMessage((e as Error).message);} finally {setBusy(false);}
  }
  return <Modal title="実験履歴・比較" subtitle={doc.id+'　青の実験を選び、別の実験を「比較」で重ねます。'}
    onClose={()=>{if (!busy && discard()) onClose();}}>
    <div className="trial-layout">
      <aside>
        <label><input type="checkbox" checked={starred} onChange={e=>setStarred(e.target.checked)}/> ★ お気に入りのみ</label>
        {rows.filter(r=>!starred || r.favorite).map(r=><div key={r.id} className="trial-row" style={{borderLeftColor:colors[ids.indexOf(r.id)]}}>
          <button onClick={()=>select(r.id,false)} aria-pressed={r.id===ids[0]}>
            <strong>{r.favorite?'★ ':''}{LINE_NAMES[r.kind]}　{r.rating} {r.action==='rollback'?'復帰':''}</strong>
            <span>{timestamp(r.requested_at)} · {r.id.slice(0,8)}</span>
            <span>上限 {format(r.settings.max_speed)} m/s · {r.count ? '平均偏差 '+format(r.mae)+' m' : '観測なし'}</span>
            {r.note && <small>{r.note}</small>}
          </button>
          {r.id!==ids[0] && <button className="text-button" disabled={!first?.compatible || !r.compatible}
            onClick={()=>select(r.id,true)}>{r.id===ids[1]?'解除':'比較'}</button>}
        </div>)}
      </aside>
      <section>
        <div className="trial-map"><MapCanvas doc={doc} autoFit mode="pan" referenceLine={null}
          trials={ready && first.compatible ? layers : []}/></div>
        <p>破線は計画、実線は観測した軌跡です。観測には手動走行・停車中も含みます。欠測区間は補間しません。</p>
        {ready && selected.map((row,i)=><div className="trial-stats" style={{borderColor:colors[i]}} key={row.id}>
          <strong>{LINE_NAMES[row.kind]} · {row.id.slice(0,8)}</strong>　最高速度 {format(row.speed)} m/s　|横偏差| 平均 {format(row.mae)} / 最大 {format(row.peak)} m
          <p>上限 {format(row.settings.max_speed)} m/s　横加速度 {format(row.settings.lateral_accel)}　加速 {format(row.settings.accel)}　減速 {format(row.settings.decel)} m/s²</p>
          <p>計画の初回観測 {row.first == null ? "なし" : timestamp(row.first)} · {row.count} 点 · rosbag {details[i].bags.join('、') || '未確認'}</p>
        </div>)}
        {ready && <><Plot items={details} field={3}/><Plot items={details} field={4}/></>}
      </section>
      <fieldset disabled={busy || !first}>
        {first && <>
          <strong>選択中 · {LINE_NAMES[first.kind]}</strong><p>Jetson 反映要求 {timestamp(first.requested_at)}</p>
          <label>評価<select value={review.rating} onChange={e=>setDraft({...review,rating:e.target.value})}>
            {['','◎','○','△','×'].map(value=><option key={value} value={value}>{value || '未評価'}</option>)}</select></label>
          <label><input type="checkbox" checked={review.favorite} onChange={e=>setDraft({...review,favorite:e.target.checked})}/> お気に入り</label>
          <label>メモ<textarea rows={4} maxLength={2000} value={review.note} onChange={e=>setDraft({...review,note:e.target.value})}/></label>
          <button className="button full" disabled={!draft} onClick={save}>評価・メモを保存</button>
          <hr/>
          {first.compatible ? <>
            <label>採用先の新しい地図 ID<input value={destination} maxLength={96} onChange={e=>setDestination(e.target.value)}/></label>
            <p>元の地図は残ります。Jetson への送信は地図の作成後に行います。</p>
            {first.kind==='centerline' && <p>境界変更時は Raceline と Customline、中心線形状の変更時は Raceline の再生成が必要です。</p>}
            <button className="button primary full" onClick={publish} disabled={!ready || !!draft || !destination}>新しい地図に正式採用</button>
          </> : <p>実験時と地図の版が異なります。重ね合わせと採用はできません。</p>}
        </>}
      </fieldset>
    </div>
    <p role="status" className="trial-message">{message}</p>
  </Modal>;
}
