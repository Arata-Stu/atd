import {useEffect, useState} from 'react';
import {api} from './api';
import {floorGapMs} from './live_timing';
import {floorCorrection, sameVehicleProfile, type VehicleProfileResult} from './vehicle_profile';
import {floorStats, reading, type DepthAnalysis, type DepthFrame, type FloorReading} from './ftg_depth';

const issues = {
  accel:'加速度の受信・蓄積待ち', gyro:'ジャイロの受信・蓄積待ち',
  tf:'加速度センサーから車体への TF 待ち', motion:'動きや振動を検出。水平な床で停車してください',
  orientation:'鉛直方向が想定外です。センサーの軸と取付 TF を確認してください',
};
const labels=['光学中心高','前方傾斜','左傾斜'];
const format=(n:number,i:number)=>n.toFixed(i?2:1)+(i?'°':' mm');
type Row = {stamp:number; depth:FloorReading; imu:FloorReading|null};
type Mount = Pick<DepthFrame,'origin'|'rear_axle_m'>;
type Measurement = {start:number; geometry:string; mount:Mount; rows:Row[]; done:boolean; error?:string};
type Stats = ReturnType<typeof floorStats>;
const geometry=(d:DepthFrame)=>JSON.stringify([d.origin,d.axes,d.rear_axle_m,d.intrinsics,d.width,d.height]);

export function FtgFloor({d,analysis,withImu,fresh,instance,moving,interrupted}:{
  d:DepthFrame; analysis:DepthAnalysis; withImu:boolean; fresh:boolean;
  instance?:string; moving:boolean; interrupted:boolean;
}) {
  const [run,setRun]=useState<Measurement>();
  const [saving,setSaving]=useState(false);
  const gravity=d.floor_imu;
  const depth=reading(d.origin,analysis.floor);
  const imu=reading(d.origin,analysis.imuFloor);
  const ready=fresh && !moving && !!depth && (!withImu || !!imu);
  const running=!!run && !run.done;
  useEffect(()=>{
    if(!running) return;
    setRun(prev=>{
      if(!prev || prev.done) return prev;
      const stamp=d.stamp_s;
      const last=prev.rows.at(-1)?.stamp ?? prev.start;
      if(interrupted || stamp<last || (stamp-last)*1000>floorGapMs) {
        return {...prev,done:true,error:'観測が途切れました。再測定してください'};
      }
      if(geometry(d)!==prev.geometry) {
        return {...prev,done:true,error:'カメラ設定が変わりました。再測定してください'};
      }
      if(moving || (withImu && d.floor_imu?.state==='motion')) {
        return {...prev,done:true,error:'動きを検出しました。停車して再測定してください'};
      }
      if(!fresh || stamp===last) return prev;
      const a=reading(d.origin,analysis.floor), b=reading(d.origin,analysis.imuFloor);
      const rows=a && (!withImu || b) ? [...prev.rows,{stamp,depth:a,imu:b}] : prev.rows;
      const done=stamp-prev.start>=5;
      if(done && (rows.length<8 || rows.at(-1)!.stamp-rows[0].stamp<4)) {
        return {...prev,rows,done,error:'有効な観測が不足しています。床の広がりと静止状態を確認してください'};
      }
      return {...prev,rows,done};
    });
  },[running,d,analysis,withImu,fresh,moving,interrupted]);
  useEffect(()=>{
    if(!running) return;
    const id=setTimeout(()=>setRun(prev=>prev && !prev.done ?
      {...prev,done:true,error:'Depth 時刻が進みません。再測定してください'} : prev),7500);
    return ()=>clearTimeout(id);
  },[running]);
  const stats=run?.done && !run.error ? floorStats(run.rows.map(r=>r.depth)) : null;
  const paired=stats && withImu ? floorStats(run!.rows.map(r=>r.imu!)) : null;
  const issue=!fresh?'更新待ち · 最終観測を表示中':moving?'停車して測定してください':!withImu?'':!gravity?'IMU 併用の起動が必要です':
    gravity.state!=='ok'?issues[gravity.state]:!imu?'水平面と一致する Depth が不足しています':'';
  const result=(v:ReturnType<typeof floorStats>[number],i:number)=>
    <>{format(v.median,i)}<small>σ {format(v.sd,i)}</small></>;
  return <section className="ftg-floor" aria-label="床面の静止測定">
    <b>{withImu?'Depth と IMU の比較':'Depth 単独の床面推定'}</b>
    <p>水平な床で停車してください。測定後に取付 TF の補正案を確認できます。測定だけでは保存されません。</p>
    <table><thead><tr><th>{fresh?'現在値':'最終観測'}</th><th>Depth</th>{withImu && <th>Depth＋IMU</th>}</tr></thead>
      <tbody>{labels.map((label,i)=><tr key={label}><th>{label}</th>
        <td>{depth ? format(depth[i],i):'—'}</td>
        {withImu && <td>{imu ? format(imu[i],i):'—'}</td>}</tr>)}</tbody></table>
    <button className="button small" disabled={saving || (!running && !ready)}
      onClick={()=>setRun(running?undefined:{start:d.stamp_s,geometry:geometry(d),rows:[],done:false,
        mount:{origin:d.origin,rear_axle_m:d.rear_axle_m}})}>
      {running?'測定中止':'5 秒間測定'}</button>
    {run && <span role="status">{running?'測定中 · ':run.error?'': '測定完了 · '}{run.rows.length} フレーム</span>}
    {issue && <p className="ftg-floor-warning">{issue}</p>}
    {withImu && gravity?.state==='ok' && <>
      <p>直前 0.5 秒 · 加速度 {gravity.accel_samples} 件 / ジャイロ {gravity.gyro_samples} 件
        <br/>加速度のばらつき {gravity.rms.toFixed(3)} m/s² · 最大角速度 {gravity.peak.toFixed(3)} rad/s</p>
      {analysis.imuFloor && <p>IMU 併用時の床残差 RMS {(analysis.imuFloor.rms*1000).toFixed(1)} mm</p>}
      {imu && depth && Math.hypot(imu[1]-depth[1],imu[2]-depth[2])>.5 &&
        <p className="ftg-floor-warning">傾斜の差が 0.5° を超えています。床の水平度やセンサーの偏りを確認してください。</p>}
    </>}
    {run?.error && <p className="ftg-floor-warning">{run.error}</p>}
    {stats && <table><thead><tr><th>5 秒中央値</th><th>Depth</th>{paired && <th>Depth＋IMU</th>}</tr></thead>
      <tbody>{labels.map((label,i)=><tr key={label}><th>{label}</th><td>{result(stats[i],i)}</td>
        {paired && <td>{result(paired[i],i)}</td>}</tr>)}</tbody></table>}
    {instance && run && !run.error && <FloorApply key={run.start} instance={instance} d={run.mount}
      depth={stats} imu={paired} ready={ready && run.geometry===geometry(d) && d.stamp_s>=(run.rows.at(-1)?.stamp ?? run.start)}
      saving={saving} setSaving={setSaving}/>}
  </section>;
}

// 測定開始時の設定に紐付ける。保存時には Jetson でも TF ノードと設定の版を再確認する。
function FloorApply({instance,d,depth,imu,ready,saving,setSaving}:{
  instance:string; d:Mount; depth:Stats|null; imu:Stats|null; ready:boolean;
  saving:boolean; setSaving:(value:boolean)=>void;
}) {
  const [base,setBase]=useState<VehicleProfileResult>();
  const [useDepth,setUseDepth]=useState(false);
  const [error,setError]=useState('');
  const [saved,setSaved]=useState(false);
  useEffect(()=>{
    const controller=new AbortController();
    api<VehicleProfileResult>('vehicle/profile',undefined,'GET',controller.signal).then(value=>{
      if(!value.connected || value.identity?.instance_id!==instance) throw Error('接続先が変わりました。再測定してください。');
      if(!value.saved || !value.applied || !sameVehicleProfile(value.profile,value.active_profile))
        throw Error('保存値と配信中の TF が一致していません。「車両設定」で適用状態を確認し、再測定してください。');
      if(!value.camera_tf_instance || value.frames.camera!=='camera_link' || value.frames.base!=='base_link')
        throw Error('カメラ TF の配信元を確認できません。Jetson の bridge と車両設定を確認してください。');
      setBase(value);
    }).catch(e=>{if(!controller.signal.aborted) setError(String(e.message));});
    return ()=>controller.abort();
  },[instance]);
  if(!depth) return null;
  if(error) return <p role="alert" className="ftg-floor-warning">{error}</p>;
  if(!base) return <p>適用中の車両設定を確認中…</p>;
  const selected=imu && !useDepth ? imu : depth;
  const source=selected===depth?'Depth 単独':'Depth＋IMU';
  const [height,forward,left]=selected.map(v=>v.median);
  const patch=floorCorrection(base.profile,d.origin,d.rear_axle_m,height,forward,left);
  if(!patch) return <p className="ftg-floor-warning">取付姿勢または後輪軸高を確認してください。</p>;
  const {translation_m:t,rotation_rpy_rad:r}=base.profile.camera;
  const deg=180/Math.PI;
  const before=[t.z!*1000,r.roll!*deg,r.pitch!*deg];
  const after=[patch.z*1000,patch.roll*deg,patch.pitch*deg];
  const differs=imu && Math.hypot(imu[1].median-depth[1].median,imu[2].median-depth[2].median)>.5;
  const changed=after.some((v,i)=>format(before[i],i)!==format(v,i));
  async function save() {
    if(!base || !patch || !ready || saving || saved || !changed) return;
    setSaving(true);
    try {
      const result=await api<VehicleProfileResult>('vehicle/profile',{
        instance_id:instance,camera_tf_instance:base.camera_tf_instance,revision:base.revision,floor_correction:patch,
      },'PUT');
      const expected={...base.profile,camera:{...base.profile.camera,translation_m:{...t,z:patch.z},
        rotation_rpy_rad:{...r,roll:patch.roll,pitch:patch.pitch}}};
      if(!result.connected || result.identity?.instance_id!==instance || !result.saved ||
          !sameVehicleProfile(result.profile,expected)) throw Error('保存結果が一致しません。');
      setSaved(true);
    } catch(e) {
      setError((e instanceof Error?e.message:String(e))+' 「車両設定」で保存状態を確認してください。');
    } finally {setSaving(false);}
  }
  return <div className="ftg-correction">
    <b>カメラ取付 TF · {source}</b>
    {imu && !saved && <div className="ftg-tabs">
      <button disabled={saving} aria-pressed={useDepth} onClick={()=>setUseDepth(true)}>Depth 単独</button>
      <button disabled={saving} aria-pressed={!useDepth} onClick={()=>setUseDepth(false)}>Depth＋IMU</button>
    </div>}
    <table><thead><tr><th>取付値</th><th>適用中</th><th>{saved?'保存済み':'補正案'}</th></tr></thead>
      <tbody>{['Z','ロール','ピッチ'].map((label,i)=><tr key={label}><th>{label}</th>
        <td>{format(before[i],i)}</td><td><b>{format(after[i],i)}</b></td></tr>)}</tbody></table>
    {saved ? <p role="status">Jetson に保存しました。停車したまま bringup を再起動し、「車両設定」で適用済みを確認してください。</p> : <>
      <p>後輪軸高 {format(d.rear_axle_m*1000,0)} を使用。X・Y・ヨーは維持します。FTG と地図走行の両方に次回起動から反映されます。</p>
      {differs && <p className="ftg-floor-warning">5 秒間の傾斜の差が 0.5° を超えています。保存前に水平な床で再測定してください。</p>}
      {!ready && <p className="ftg-floor-warning">測定時と同じ条件の観測を待っています。設定変更後は再測定してください。</p>}
      {changed ? <button className="button small primary" disabled={saving || !ready} onClick={save}>
        {saving?'保存中…':'補正を車両設定に保存'}</button> : <p>表示精度内で補正は不要です。</p>}
    </>}
  </div>;
}
