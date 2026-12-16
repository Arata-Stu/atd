import {useEffect, useRef, useState} from 'react';
import {api} from './api';
import type {Job} from './types';
import {ACTIVE} from './job_status';
import './camera.css';

type Mode='stereo_calib'|'stereo_rgb_calib';
type Point=[number,number];
type Frame={sharpness?:Record<string,number>;images?:Record<string,string>;points:Record<string,Point[]>;stamps:Record<string,string>;synced?:boolean};
type Reference={reference:string;first:string;factory?:string;sizes:Record<string,Point>;serial:string|null;mode:Mode};
type Summary=Reference & {id:string;source:string;count:number};
type Model={cameras:Record<string,{K:number[][];D:number[]}>;pairs:Record<string,{baseline_m:number;t_m:number[];R:number[][]}>;ir_vertical_error_px?:{median:number;p95:number}};
type Score={rms:Record<string,number>;errors:Record<string,number>[];projections:Record<string,Point[]>[];poses:{yaw:number;pitch:number;distance_m:number}[]};
type Result={models:Record<string,Model>;scores:Record<string,Score|null>;summary?:Summary};
type Recording={state:string;bag_path?:string};
const root='camera-calibration/';
const names:Record<string,string>={infra1:'左 IR',infra2:'右 IR',color:'RGB'};
const modes:Record<Mode,string>={stereo_calib:'Stereo',stereo_rgb_calib:'Stereo + RGB'};
const columns:Record<string,string>={factory:'出荷時（利用者確認）',initial:'初回基準',original:'記録時',candidate:'今回の候補',past:'保存済み候補'};
const key=(f:Frame)=>f.stamps.infra1;
const fmt=(v?:number,d=2)=>v!=null && Number.isFinite(v)?v.toFixed(d):'—';
const time=(s:string)=>new Date(Number(BigInt(s)/1000000n)).toLocaleTimeString('ja-JP',{hour12:false});
const label=(s:Summary)=>s.id.slice(0,19).replace('_',' ')+' · '+modes[s.mode]+' · '+s.count+'組 · '+(s.serial||'個体不明');
function distinct(a:Frame,b:Frame,width:number){
  return Math.sqrt(a.points.infra1.reduce((sum,[x,y],i)=>sum+(x-b.points.infra1[i][0])**2+(y-b.points.infra1[i][1])**2,0)/108)>=width*.015;
}
function Coverage({rows,size,score}:{rows:Frame[];size:Point;score?:Score|null}){
  const bins=Array(20).fill(0), tips:string[]=[];
  for(const row of rows)for(const [x,y] of row.points.infra1)bins[Math.floor(y/size[1]*4)*5+Math.floor(x/size[0]*5)]++;
  const missing=[0,4,15,19].filter(i=>!bins[i]).map(i=>({0:'左上',4:'右上',15:'左下',19:'右下'}[i]));
  if(missing.length)tips.push(missing.join('・')+'に盤面を移動');
  if(rows.length<12)tips.push('あと '+(12-rows.length)+' 姿勢以上。上下・左右に傾けてください');
  const poses=score?.poses??[];
  function range(k:'yaw'|'pitch'|'distance_m',name:string,unit:string){
    const values=poses.map(p=>p[k]);if(!values.length)return null;
    const min=Math.min(...values),max=Math.max(...values);
    if(k==='distance_m'?max/min<1.4:max-min<25)tips.push(name+'の幅を広げてください');
    return <span>{name}　{fmt(min,k==='distance_m'?2:0)} 〜 {fmt(max,k==='distance_m'?2:0)} {unit}</span>;
  }
  return <><div className="cam-tiles">{bins.map((v,i)=><i key={i} title={v+' 内点'} style={{background:v?'rgba(18,135,108,'+(.2+.8*v/Math.max(...bins))+')':'#e7efed'}}/>)}</div>
    <div className="cam-ranges">{range('yaw','左右の傾き','°')}{range('pitch','上下の傾き','°')}{range('distance_m','奥行き','m')}</div>
    <p>{tips.join(' ／ ')||'周辺まで撮影済み。別の距離・姿勢でも確認してください。'}</p><small>左 IR の内点分布。撮影ガイドは目安です。</small></>;
}
function Trends({values}:{values:number[][]}){
  if(values.length<2)return null;
  return <div className="cam-trends">{['左 IR 焦点距離 fx [px]','基線長 [mm]'].map((name,i)=>{
    const samples=values.map(v=>v[i+1]),lo=Math.min(...samples),hi=Math.max(...samples);
    const y=(v:number)=>hi===lo?28:50-44*(v-lo)/(hi-lo);
    const x=(n:number)=>6+n*268/(samples.length-1);
    return <div key={name}><strong>{name}</strong>　{fmt(samples.at(-1),3)}
      <svg viewBox="0 0 280 56" role="img" aria-label={name+'の推移'}>
        <polyline fill="none" stroke="#168368" strokeWidth="2" points={samples.map((v,n)=>x(n)+','+y(v)).join(' ')}/>
        {samples.map((v,n)=><circle key={n} cx={x(n)} cy={y(v)} r="3" fill="#117d66"><title>{values[n][0]} 組 · {fmt(v,3)}</title></circle>)}
      </svg><small>直近 {values.length} 回の計算　最小 {fmt(lo,3)} ／ 最大 {fmt(hi,3)}</small></div>
  })}</div>
}
function Comparison({result,eyes,reference}:{result:Result;eyes:string[];reference:Reference}){
  const factory=reference.factory;
  const ids=['factory','initial','original','candidate','past'].filter(id=>result.models[id]);
  const row=(name:string,read:(m:Model,s:Score|null)=>string)=><tr key={name}><th>{name}</th>{ids.map(id=><td key={id}>{read(result.models[id],result.scores[id])}</td>)}</tr>;
  const header=<thead><tr><th>評価項目</th>{ids.map(id=><th key={id}>{(id==='original'&&factory===reference.reference)||(id==='initial'&&factory===reference.first)?columns.factory:id==='original'&&!ids.includes('initial')?'記録時の基準':columns[id]}</th>)}</tr></thead>;
  return <><table>{header}<tbody>
    {eyes.map(k=>row(names[k]+' 予測 RMS [px]',(_,s)=>fmt(s?.rms[k],3)))}
    {eyes.slice(1).map(k=>row('左 IR → '+names[k]+' 距離 [mm]',m=>fmt(m.pairs[k+'_from_infra1']?.baseline_m*1000,3)))}
    </tbody></table>
    <details><summary>内部パラメータ・カメラ間の変換</summary><table>{header}<tbody>
    {eyes.map(k=>row(names[k]+' fx / fy [px]',m=>[0,1].map(i=>fmt(m.cameras[k]?.K[i][i])).join(' / ')))}
    {eyes.map(k=>row(names[k]+' cx / cy [px]',m=>[0,1].map(i=>fmt(m.cameras[k]?.K[i][2])).join(' / ')))}
    {eyes.map(k=>row(names[k]+' D',m=>m.cameras[k]?.D.map(v=>fmt(v,5)).join(', ')||'—'))}
    {eyes.slice(1).map(k=>row(names[k]+' t [mm]',m=>m.pairs[k+'_from_infra1']?.t_m.map(v=>fmt(v*1000)).join(', ')||'—'))}
    {eyes.slice(1).map(k=>row(names[k]+' R',m=>m.pairs[k+'_from_infra1']?.R.map(r=>r.map(v=>fmt(v,5)).join(', ')).join(' / ')||'—'))}
    </tbody></table></details>
    <p>同じ採用画像で左 IR から盤面姿勢を求め、各カメラへの投影誤差を比較します。今回の候補は推定に使った画像での評価です。</p></>;
}
export default function CameraWorkspace({jobs,onJob,onDirty}:{jobs:Job[];onJob:()=>void;onDirty:(v:boolean)=>void}){
  const [live,setLive]=useState(true),[running,setRunning]=useState(false),[auto,setAuto]=useState(true);
  const [mode,setMode]=useState<Mode>('stereo_calib'),[bag,setBag]=useState(''),[bags,setBags]=useState<string[]>([]);
  const [square,setSquare]=useState('25'),[source,setSource]=useState(''),[ref,setRef]=useState<Reference>();
  const [rows,setRows]=useState<Frame[]>([]),[excluded,setExcluded]=useState<string[]>([]),[selected,pick]=useState('');
  const [latest,setLatest]=useState<Frame>(),[recording,setRecording]=useState<Recording>();
  const [jobId,setJob]=useState(''),[busy,setBusy]=useState(false),[message,say]=useState(''),[warning,warn]=useState('');
  const [history,setHistory]=useState<Summary[]>([]),[compare,setCompare]=useState(''),[loadId,setLoad]=useState('');
  const [result,setResult]=useState<Result>(),[fitted,setFitted]=useState<string[]>([]),[trend,setTrend]=useState<number[][]>([]);
  const [saved,setSaved]=useState(false),lastFit=useRef(''),session=useRef('');
  const eyes=mode==='stereo_calib'?['infra1','infra2']:['infra1','infra2','color'];
  const active=rows.filter(r=>!excluded.includes(key(r))),signature=[square,compare,...active.map(key)].join('/');
  const displayed=rows.find(r=>key(r)===selected)??latest??rows.at(-1);
  const valid=(f:Frame)=>f.synced!==false&&eyes.every(k=>f.points[k]?.length===54);
  const locked=busy||!!jobId;
  const job=jobs.find(j=>j.id===jobId);
  const refresh=()=>Promise.all([api<Summary[]>(root+'results').then(setHistory),api<{items:{id:string}[]}>('records').then(v=>setBags(v.items.map(b=>b.id).sort().reverse()))]).catch(e=>say(e.message));
  useEffect(()=>{void refresh()},[]);
  useEffect(()=>{onDirty(rows.length>0&&!saved);return ()=>onDirty(false)},[rows,saved,onDirty]);
  function clear(){
    if(rows.length&&!saved&&!confirm('未保存の採用画像をクリアしますか？'))return false;
    setRunning(false);setRef(undefined);setLatest(undefined);setRows([]);setExcluded([]);pick('');setResult(undefined);setTrend([]);setRecording(undefined);setCompare('');setSource('');setSaved(false);setFitted([]);warn('');say('');lastFit.current='';session.current='';return true;
  }
  function add(f:Frame,width:number,force=false){
    if(!valid(f))return;
    setRows(old=>old.length>=120||old.some(a=>key(a)===key(f)||(!force&&!distinct(a,f,width)))?old:[...old,f]);
  }
  useEffect(()=>{
    if(!running)return;
    const abort=new AbortController();let timer:ReturnType<typeof setTimeout>;
    async function poll(){
      try{
        const data=await api<{frame?:(Reference&Frame);identity:{instance_id:string};recording?:Recording}>(root+'live',undefined,undefined,abort.signal);
        if(abort.signal.aborted)return;
        setRecording(data.recording);const f=data.frame;
        if(!f)throw Error('校正映像を待っています。Jetson で manual のカメラ校正プロファイルを起動してください。');
        if(f.mode!==mode)throw Error('Jetson の記録設定は '+modes[f.mode]+' です。モードを合わせてください。');
        const identity=data.identity.instance_id+f.reference;
        if(session.current&&session.current!==identity){setRunning(false);throw Error('接続先または基準が変わりました。撮影を分けてください。')}
        session.current=identity;setLatest(f);setRef(f);setSource(old=>old||'Live · '+(data.recording?.bag_path||f.serial));
        warn('');if(auto)add(f,f.sizes.infra1[0]);
      }catch(e){if(!abort.signal.aborted){warn((e as Error).message);setLatest(undefined);setRecording(undefined)}}
      if(!abort.signal.aborted)timer=setTimeout(poll,180);
    }
    void poll();return ()=>{abort.abort();clearTimeout(timer)};
  },[running,auto,mode]);
  useEffect(()=>{
    if(!job||ACTIVE.has(job.status))return;
    if(!job.result?.frames_id){say(job.message||'抽出に失敗しました');setJob('');return}
    const ac=new AbortController();
    api<Reference&{frames:Frame[];bag:string;sampled:number}>(root+'frames/'+job.result.frames_id,undefined,undefined,ac.signal).then(data=>{
      setRef(data);setRows(data.frames);pick(key(data.frames[0]));setSource(data.bag);say(data.sampled+' 組から '+data.frames.length+' 組を抽出しました');
    }).catch(e=>{if(!ac.signal.aborted)say(e.message)}).finally(()=>{if(!ac.signal.aborted)setJob('')});
    return ()=>ac.abort();
  },[job?.id,job?.status]);
  async function readBag(){
    if(!clear())return;
    setBusy(true);
    try{const j=await api<Job>(root+'bag',{mode,bag});setJob(j.id);onJob()}catch(e){say((e as Error).message)}finally{setBusy(false)}
  }
  async function calculate(save=false){
    if(!ref||locked||active.length<12||!(+square>0))return;
    lastFit.current=signature;setBusy(true);say('');
    try{
      const r=await api<Result>(root+'fit',{reference:ref.reference,mode,compare,square:+square,source,save,frames:active.map(({stamps,points})=>({stamps,points}))});
      setResult(r);setFitted(active.map(key));setSaved(save);
      const model=r.models.candidate;
      setTrend(a=>[...(a.at(-1)?.[0]===active.length?a.slice(0,-1):a).slice(-11),
        [active.length,model.cameras.infra1.K[0][0],model.pairs.infra2_from_infra1.baseline_m*1000]]);
      if(save&&r.summary){setHistory(h=>[r.summary!,...h]);setLoad(r.summary.id);say('基準を保持し、新しい候補を保存しました。')}
    }catch(e){say((e as Error).message)}finally{setBusy(false)}
  }
  useEffect(()=>{
    if(locked||active.length<12||!ref||lastFit.current===signature||+square<=0)return;
    if(running&&fitted.length&&active.length-fitted.length>0&&active.length-fitted.length<3)return;
    const timer=setTimeout(()=>void calculate(),running?50:400);return ()=>clearTimeout(timer)
  },[signature,locked,running,ref?.reference]);
  async function load(){
    if(!clear())return;
    setBusy(true);
    try{
      const data=await api<Result&{summary:Summary;inputs:{square:number;frames:Frame[]};compared_to:string}>(root+'results/'+loadId);
      const a=data.inputs.frames;setLive(false);setMode(data.summary.mode);setRef(data.summary);setRows(a);setSource(data.summary.source);
      pick(key(a[0]));setSquare(String(data.inputs.square));setFitted(a.map(key));setSaved(true);setResult(data);setCompare(data.compared_to);
      lastFit.current=[data.inputs.square,data.compared_to,...a.map(key)].join('/');say('保存した内点を復元しました。プレビュー画像は元の bag から再抽出できます。')
    }catch(e){say((e as Error).message)}finally{setBusy(false)}
  }
  async function confirmFactory(){
    if(!ref||!confirm('D455 '+ref.serial+' の記録時の設定が出荷時から変更されていないと確認できましたか？ 登録後、この個体・画像構成の出荷時基準は上書きできません。'))return;
    setBusy(true);
    try{
      const {factory}=await api<{factory:string}>(root+'reference/'+ref.reference+'/factory',{unchanged:true});
      setRef({...ref,factory});say('利用者確認済みの出荷時基準を登録しました。');
    }catch(e){say((e as Error).message)}finally{setBusy(false)}
  }
  function invalidate(){setSaved(false);setFitted([]);setResult(undefined);setTrend([]);lastFit.current=''}
  const score=result?.scores.candidate;
  const ready=!!ref&&!locked&&active.length>=12&&+square>0;
  const stale=result&&(active.length!==fitted.length||active.some((f,i)=>key(f)!==fitted[i]));
  const current=displayed?fitted.indexOf(key(displayed)):-1;
  return <div className="cam-work"><div className="cam-bar"><div><small>REALSENSE D455</small><h2>カメラ校正</h2></div>
    <div className="cam-tabs">{[true,false].map(v=><button key={String(v)} disabled={locked} className={v===live?'on':''} onClick={()=>{if(v!==live&&clear())setLive(v)}}>{v?'Live':'rosbag'}</button>)}</div>
    <select aria-label="校正対象" disabled={locked||running} value={mode} onChange={e=>{if(clear())setMode(e.target.value as Mode)}}>{Object.entries(modes).map(([v,n])=><option key={v} value={v}>{n}</option>)}</select>
    <label>マス幅 <input type="number" min="0.1" max="1000" step=".1" value={square} disabled={locked} onChange={e=>{setSquare(e.target.value);invalidate()}}/> mm</label>
    <button className="button" disabled={locked} onClick={clear}>クリア</button>
    <button className="button primary" disabled={!ready||running} onClick={()=>calculate(true)}>候補を保存</button></div>
    <div className="cam-actions">{live?<><button className="button primary" disabled={!!jobId} onClick={()=>{setRunning(!running);pick('');setSaved(false);if(running)setRecording(undefined)}}>{running?'観測を一時停止':'観測開始'}</button>
      <label><input type="checkbox" checked={auto} onChange={e=>setAuto(e.target.checked)}/> 自動採用</label>
      <button className="button" disabled={!running||!latest||!valid(latest)||rows.length>=120} onClick={()=>{if(latest&&ref)add(latest,ref.sizes.infra1[0],true)}}>今の姿勢を採用</button>
      <span>rosbag　{recording?.state==='recording'?'● 記録中 '+(recording.bag_path||''):recording?.state||'未確認'}　録画はプロポ・Joy で操作</span></>:<>
      <select aria-label="記録" value={bag} disabled={locked} onChange={e=>setBag(e.target.value)}><option value="">Notebook の bag を選択</option>{bags.map(b=><option key={b}>{b}</option>)}</select>
      <button className="button" onClick={refresh}>更新</button><button className="button primary" disabled={locked||!bag} onClick={readBag}>{jobId?'内点を抽出中…':'画像を抽出'}</button></>}
      <button className="button" onClick={()=>calculate()} disabled={!ready}>{busy?'処理中…':'再計算'}</button></div>
    {(message||warning)&&<p role="status" className="cam-notice">{warning||message}</p>}
    <div className="cam-grid"><section><div className="cam-title"><h3>校正板の検出</h3><span>{selected?'採用一覧を表示中':running&&!warning?'Live':'9 × 6 内点'}</span>{live&&selected&&<button className="button small" onClick={()=>pick('')}>最新に戻る</button>}</div>
    <div className="cam-views">{eyes.map(k=>{
      const [w,h]=ref?.sizes[k]??[640,480],image=displayed?.images?.[k],pts=displayed?.points[k]??[];
      return <div key={k}><svg viewBox={'0 0 '+w+' '+h} aria-label={names[k]}>{image&&<image width={w} height={h} href={'data:image/jpeg;base64,'+image}/>}
        {pts.map(([x,y],i)=><circle key={i} cx={x} cy={y} r={w/220} fill="#44efb5" stroke="#004735" strokeWidth={w/800}/>)}
        {score?.projections[current]?.[k]?.map(([x,y],i)=><circle key={i} cx={x} cy={y} r={w/150} fill="none" stroke="#ffb753" strokeWidth={w/430}/>)}
        {!displayed&&<text x="50%" y="52%" fill="#c0d5d3" textAnchor="middle" fontSize={w/22}>{names[k]}</text>}</svg>
        <div className="cam-title">{names[k]}　{pts.length}/54 <small title="鮮明度はラプラシアン分散。被写体・解像度で変化します">{displayed&&'鮮明度 '+fmt(displayed.sharpness?.[k],0)+' · '}{displayed&&fmt(Number(BigInt(displayed.stamps[k])-BigInt(key(displayed)))/1e6,1)+' ms'}</small></div></div>})}</div>
    <small>緑は検出点、橙は計算済みの投影点。時刻差は左 IR 基準。{displayed?.synced===false?' 時刻差が大きいため採用不可。':''}</small>
    <div className="cam-title"><h3>姿勢の選別　{active.length} / {rows.length} 組</h3><span>{rows.length>=120?'上限 120 組':'12 組から計算'}</span></div>
    <div className="cam-strip">{rows.map((r,i)=>{
      const id=key(r),idx=fitted.indexOf(id);
      return <div key={id} className={id===selected?'picked':''}><button onClick={()=>pick(id)}>{r.images?<img src={'data:image/jpeg;base64,'+r.images.infra1}/>:time(id)}<small>#{i+1}　{fmt(score?.errors[idx]?.infra2)} px</small></button>
      <label><input type="checkbox" disabled={locked} checked={!excluded.includes(id)} onChange={e=>{setExcluded(e.target.checked?excluded.filter(k=>k!==id):[...excluded,id]);invalidate()}}/> 採用</label></div>})}</div>
    {!rows.length&&<p>{live?'manual の記録プロファイルに '+modes[mode]+' calib を選択し、観測開始を押してください。':'校正板を撮影した記録を選んでください。'}</p>}
    </section><section><h3>撮影範囲と不足箇所</h3><Coverage rows={active} size={ref?.sizes.infra1??[640,480]} score={score}/>
      <h3>基準値</h3>{ref?<><p>{ref.serial?'D455　'+ref.serial:'個体番号の記録なし'}　{ref.sizes.infra1.join(' × ')}</p>
      <a download="camera-original.json" href={'/api/'+root+'reference/'+ref.reference}>記録時の値を取得</a>{ref.first!==ref.reference&&<>　<a download="camera-first.json" href={'/api/'+root+'reference/'+ref.first}>初回値を取得</a></>}{ref.factory?<p><a download="factory-confirmed.json" href={'/api/'+root+'reference/'+ref.factory}>出荷時基準（利用者確認）</a></p>:ref.serial&&<button className="button small" disabled={running||locked} onClick={confirmFactory}>記録値を出荷時基準に登録</button>}</>:<p>接続または抽出時に保存します。</p>}
      <p>出荷時からの変更履歴は判定できません。デバイスへの書き込みはありません。</p></section></div>
    <section><div className="cam-title"><h3>校正結果の比較　{result&&fitted.length+' 組'} {stale&&'（更新待ち）'}</h3>
      <select aria-label="比較対象" value={compare} disabled={!ref||locked} onChange={e=>{setCompare(e.target.value);invalidate()}}><option value="">基準と今回の候補を比較</option>
      {history.filter(h=>!!h.serial&&h.mode===mode&&h.serial===ref?.serial&&eyes.every(k=>String(h.sizes[k])===String(ref?.sizes[k]))).map(h=><option key={h.id} value={h.id}>{label(h)}</option>)}</select></div>
      {result?<><p>左右 IR の縦ずれ　中央値 {fmt(result.models.candidate.ir_vertical_error_px?.median,3)} px　 /　95%点 {fmt(result.models.candidate.ir_vertical_error_px?.p95,3)} px</p>
        {ref&&<Comparison result={result} eyes={eyes} reference={ref}/>}<Trends values={trend}/></>:<p>採用した画像で自動計算します。保存は Live 観測を一時停止してから行えます。</p>}
    </section>
    <section><div className="cam-actions"><h3>保存した候補</h3><select aria-label="保存した候補" value={loadId} onChange={e=>setLoad(e.target.value)}><option value="">履歴から選択</option>{history.map(h=><option key={h.id} value={h.id}>{label(h)}</option>)}</select>
      <button className="button" disabled={!loadId||locked} onClick={load}>内点と結果を復元</button>{loadId&&<a download={loadId+'.json'} href={'/api/'+root+'results/'+loadId}>JSON を取得</a>}</div>{source&&<small>現在のデータ　{source}</small>}</section>
  </div>
}
