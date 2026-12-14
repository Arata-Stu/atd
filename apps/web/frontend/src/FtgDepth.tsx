import {useEffect, useRef, useState} from 'react';
import type {FtgDepthFilter, FtgSample} from './workspace_types';
import {project, type DepthFrame, type DepthAnalysis, type XYZ} from './ftg_depth';
import {limits, missingDetails} from './ftg_diagnostics';

export const modes = {plan:'FTG',scan:'2D スキャン',cloud:'3D 点群',image:'Depth',floor:'床断面',imu:'床＋IMU'};
export type DepthMode = Exclude<keyof typeof modes,'plan'>;
type Scene = {sample:FtgSample; d:DepthFrame; analysis:DepthAnalysis; mode:DepthMode};
const initial = {yaw:.48,pitch:.54,zoom:1};
const mm = (m:number)=>Math.round(m*1000)+' mm';
const angle = (s:number)=>(Math.atan(s)*180/Math.PI).toFixed(2)+'°';
const rangeColors = Array.from({length:256},(_,i)=>'hsl('+(26+i*.76)+' 82% 58%)');
const ink='#94b8bc', mint='#5ff1bc', gold='#ffc779';
type XY = [number,number];

function render(canvas:HTMLCanvasElement, {sample,d,analysis,mode}:Scene, view:typeof initial) {
  const {width:w,height:h}=canvas.getBoundingClientRect(), ratio=Math.min(2,window.devicePixelRatio||1);
  if(w<10||h<10) return;
  canvas.width=Math.round(w*ratio);canvas.height=Math.round(h*ratio);
  const ctx=canvas.getContext('2d')!;
  ctx.scale(ratio,ratio); ctx.fillStyle='#10282f';ctx.fillRect(0,0,w,h);
  ctx.font='11px system-ui'; ctx.textBaseline='middle';
  function line(a:XY,b:XY,color:string,width=1) {
    ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();
  }
  function text(label:string,[x,y]:XY,color=ink) {ctx.fillStyle=color;ctx.fillText(label,x,y);}
  function dot([x,y]:XY,size:number,color:string) {
    ctx.fillStyle=color;ctx.beginPath();ctx.arc(x,y,size,0,Math.PI*2);ctx.fill();
  }
  const {points,returns,floor}=analysis;
  const {yaw,pitch,zoom}=view;
  const [ox,oy,oz]=d.origin;
  const imageScale=Math.min(w/d.width,h/d.height);
  const pixel=(u:number,v:number):XY=>[(w-d.width*imageScale)/2+u*imageScale,(h-d.height*imageScale)/2+v*imageScale];
  const scale=mode==='scan'?Math.min((w-34)/4,(h-48)/3.2)*zoom:Math.min(w/4.2,h/2.65)*zoom;
  const floorPoint=(x:number,z:number):XY=>[44+x*(w-64)/2.2,h*.68-z*h*1.4];
  function position(p:XYZ):XY|null {
    const [x,y,z]=p;
    if(mode==='image') {
      const uv=project(d,p);
      return uv && uv[0]>=0 && uv[0]<d.width && uv[1]>=0 && uv[1]<d.height ? pixel(uv[0]+.5,uv[1]+.5) : null;
    }
    if(mode==='floor' || mode==='imu') return Math.abs(y-oy)<.3 && x>=0 && x<=2.2 ? floorPoint(x,z) : null;
    if(mode==='scan') return [w/2-scale*y,h-24-scale*x];
    const f=(x-1.35)*Math.cos(yaw)-y*Math.sin(yaw);
    return [w/2-scale*((x-1.35)*Math.sin(yaw)+y*Math.cos(yaw)),h*.6-scale*(z*Math.cos(pitch)+f*Math.sin(pitch))];
  }
  const segment=(a:XYZ,b:XYZ,color:string,width=1)=>{
    const start=position(a),end=position(b);
    if(start && end) line(start,end,color,width);
  };
  if(mode==='image') {
    ctx.fillStyle='#060e14';ctx.fillRect(...pixel(0,0),d.width*imageScale,d.height*imageScale);
    for(const {index,depth} of points) {
      ctx.fillStyle=rangeColors[Math.min(255,Math.floor(depth*51))];
      ctx.fillRect(...pixel(index%d.width,Math.floor(index/d.width)),imageScale+.5,imageScale+.5);
    }
  } else if(mode==='floor' || mode==='imu') {
    for(let i=-2;i<=4;i++) {
      line(floorPoint(0,i/10),floorPoint(2.2,i/10),i===0?mint:'#28474e');
      text(i*10+' cm',[5,floorPoint(0,i/10)[1]]);
    }
    for(let i=0;i<=4;i++) {
      const x=i*.5;
      line(floorPoint(x,-.2),floorPoint(x,.4),'#28474e');
      text(x+' m',[floorPoint(x,0)[0],h-9]);
    }
    const band=sample.diagnostics?.depth_filter?.vertical;
    if(band?.eye_m!==undefined && band.half_height_m!==undefined) {
      const [x,y]=floorPoint(ox,band.eye_m+band.half_height_m);
      const [end,bottom]=floorPoint(1.95,band.eye_m-band.half_height_m);
      ctx.fillStyle='#b39aff4d';
      ctx.fillRect(x,y,end-x,bottom-y);
      text('目線帯',[end-40,y-9],'#dccaff');
    }
    ctx.setLineDash([4,5]);
    line(floorPoint(0,.012),floorPoint(2.2,.012),'#e38367');
    ctx.setLineDash([]);
    for(const {p} of points) {
      const q=position(p);
      if(q && p[2]>=-.2 && p[2]<=.4) dot(q,1.6,'#86cddb');
    }
    if(floor) line(floorPoint(floor.from,floor.at(floor.from,oy)),floorPoint(floor.to,floor.at(floor.to,oy)),gold,2.6);
    const plane=sample.diagnostics?.depth_filter?.floor;
    if(plane) {
      const at=(x:number)=>floorPoint(x,plane.forward*(x-ox)-plane.delta_m);
      ctx.setLineDash([7,4]);
      line(at(.3),at(1.95),'white',2);
      ctx.setLineDash([]);
    }
    const level=analysis.imuFloor;
    if(mode==='imu' && level) {
      ctx.setLineDash([5,3]);
      line(floorPoint(level.from,level.at(level.from,oy)),floorPoint(level.to,level.at(level.to,oy)),'#ff86db',2.8);
      ctx.setLineDash([]);
    }
    dot(floorPoint(ox,oz),4,gold);
    text('カメラ',floorPoint(ox+.035,oz+.025),gold);
  } else {
    for(let i=-4;i<=4;i++) segment([0,i/2,0],[3,i/2,0],'#28474e');
    for(let i=0;i<=6;i++) segment([i/2,-2,0],[i/2,2,0],'#28474e');
    if(mode==='scan') {
      for(let i=1;i<=3;i++) {
        ctx.beginPath();ctx.arc(...position(d.origin)!,i*scale,Math.PI,2*Math.PI);
        ctx.strokeStyle='#456269';ctx.lineWidth=1;ctx.stroke();
        const [a,b]=position([ox+i,oy,0])!;
        text(i+' m',[a+6,b+9]);
      }
      for(const {p} of returns) {
        segment(d.origin,p,'#2c96894d');
        dot(position(p)!,2.3,mint);
      }
    } else {
      if(floor) {
        for(const x of [floor.from,floor.to]) segment([x,-.5,floor.at(x,-.5)],[x,.5,floor.at(x,.5)],gold);
        for(const y of [-.5,.5]) segment([floor.from,y,floor.at(floor.from,y)],[floor.to,y,floor.at(floor.to,y)],gold);
      }
      for (const {p,depth} of points) {
        if(depth>5 || p[2]<-.35 || p[2]>2.5) continue;
        const [a,b]=position(p)!;
        ctx.fillStyle=p[2]<-.012?'#9983ed':p[2]<=.012?'#63bba8':p[2]<d.body_m+.025?'#ffaf67':'#6eb7e5';
        ctx.fillRect(a,b,2.2,2.2);
      }
      const axes: [XYZ,string,string][]=[[[.45,0,0],'前',mint],[[0,.45,0],'左','#8cc9ff'],[[0,0,.32],'上',gold]];
      for(const [end,name,color] of axes){segment([0,0,0],end,color,2);text(name,position(end)!,color);}
    }
    dot(position(d.origin)!,4,gold);
    dot(position([0,0,0])!,3,'white');
    if(sample.trajectory.length) {
      let prev:XYZ=[0,0,0];
      for(const [x,y] of sample.trajectory) {
        const next:XYZ=[x,y,0];segment(prev,next,'#fff',3);prev=next;
      }
    }
  }
  for(const row of sample.diagnostics?.rejected??[]) {
    if(row[0]==='horizon' || row[0]==='outside' && mode==='image') continue;
    const q=position([row[1],row[2],row[3]]);
    if(!q) continue;
    dot(q,4.5,'white');dot(q,3.6,limits[row[0]].color);
    const [x,y]=q;
    line([x-2,y-2],[x+2,y+2],'white');line([x-2,y+2],[x+2,y-2],'white');
  }
}

const legends = {
  image:'光軸方向の距離　橙 近 → 青 遠（5 m 以上は同色） · 黒 欠測',
  scan:'カメラから方位ごとに最近点 · 空白は未確認 · 白線は選択経路',
  cloud:'緑 床付近 / 橙 車高内 / 青 上方 / 紫 床下 · ドラッグで回転',
  imu:'黄 Depth 単独 · 桃破線 Depth＋IMU · 緑 設定床 · 横軸は後輪軸から前方',
  floor:'中央幅 60 cm · 緑 設定床 · 破線 +12 mm · 黄 推定床 · 横軸は後輪軸から前方',
};
export function DepthViewer(props:Scene) {
  const ref=useRef<HTMLCanvasElement>(null);
  const [view,set]=useState(initial);
  const drag=useRef<{x:number;y:number}|null>(null);
  const {sample,d,mode,analysis}=props;
  useEffect(()=>{
    const canvas=ref.current!;
    const draw=()=>render(canvas,{sample,d,mode,analysis},view);
    const observer=new ResizeObserver(draw);
    observer.observe(canvas);draw();
    return ()=>observer.disconnect();
  },[sample,d,mode,analysis,view]);
  return <div className="depth-view">
    <canvas ref={ref} aria-label={modes[mode]} className={mode}
      onPointerDown={e=>{if(mode==='cloud'){drag.current={x:e.clientX,y:e.clientY};e.currentTarget.setPointerCapture(e.pointerId);}}}
      onPointerMove={e=>{
        if(!drag.current || mode!=='cloud') return;
        const dx=e.clientX-drag.current.x,dy=e.clientY-drag.current.y;
        drag.current={x:e.clientX,y:e.clientY};
        set(v=>({...v,yaw:v.yaw-dx*.009,pitch:Math.max(-.25,Math.min(Math.PI/2,v.pitch+dy*.009))}));
      }}
      onLostPointerCapture={()=>{drag.current=null;}}/>
    {(mode==='cloud'||mode==='scan') && <div className="depth-controls">
      <button aria-label="縮小" onClick={()=>set(v=>({...v,zoom:Math.max(.4,v.zoom/1.3)}))}>−</button>
      <button aria-label="拡大" onClick={()=>set(v=>({...v,zoom:Math.min(5,v.zoom*1.3)}))}>＋</button>
      <button onClick={()=>set(initial)}>視点リセット</button>
    </div>}
    <p>{legends[mode]}{(mode==='floor' || mode==='imu') && sample.diagnostics?.depth_filter?.floor && ' · 白破線 Jetson 推定床'}</p>
  </div>;
}

export function DepthInfo({d,analysis,mode}:Omit<Scene,'sample'>) {
  const {floor,returns,missing}=analysis;
  return <div className="depth-info">
    <b>Depth 観測　{d.width} × {d.height}</b>
    <dl>
      <div><dt>表示画素の欠測率</dt><dd>{(missing*100).toFixed(1)}%</dd></div>
      {mode==='scan' && <div><dt>有効方位</dt><dd>{returns.length}</dd></div>}
      <div><dt>設定光学中心高</dt><dd>{mm(d.origin[2])}</dd></div>
      <div><dt>後輪軸からの光学中心高</dt><dd>{mm(d.origin[2]-d.rear_axle_m)}</dd></div>
      <div><dt>設定後輪軸高</dt><dd>{mm(d.rear_axle_m)}</dd></div>
    </dl>
    {mode==='scan' && (d.scan_mm ? <p>Jetson の経路判定に使った障害物の最近点。方位 0.5° 刻み。空白は通行可能を意味しません。</p> :
      <p>床上 12 mm 超〜{mm(d.body_m+.025)}、方位 0.5° 刻み。表示用に間引いた Depth から計算。</p>)}
    <b>Depth 単独 · 表示用の間引き画像</b>
    {floor ? <><dl>
      <div><dt>光学中心直下の床ずれ</dt><dd>{floor.offset>0?'+':''}{mm(floor.offset)}</dd></div>
      <div><dt>床からの推定高</dt><dd>{mm(d.origin[2]-floor.offset)}</dd></div>
      <div><dt>前方 / 左への傾斜</dt><dd>{angle(floor.forward)} / {angle(floor.left)}</dd></div>
      <div><dt>床の残差 RMS</dt><dd>{(floor.rms*1000).toFixed(1)} mm</dd></div>
      {[.5,1,1.5,2].filter(x=>x>=floor.from&&x<=floor.to).map(x=>
        <div key={x}><dt>前方 {x} m の推定床高</dt><dd>{mm(floor.at(x,d.origin[1]))}</dd></div>)}
    </dl>
    {Math.max(floor.at(floor.from,d.origin[1]),floor.at(floor.to,d.origin[1]))>.012 &&
      <p className="depth-height-alert">推定床の一部が標準判定の +12 mm を超えています。</p>}
    <p>前方 {floor.from.toFixed(2)}〜{floor.to.toFixed(2)} m の範囲から推定。直下は外挿値。正のずれは床が設定より上に見える状態です。</p></> :
      <p>推定保留 · 平らな床の広がりや点数が不足、または傾斜・ばらつきが大きい状態です。</p>}
    <p>平坦な床で停車して確認してください。机や段差を床と誤認する場合があります。現在値は自動保存されません。</p>
  </div>;
}

export function DepthFilterInfo({stats:f,total}:{stats:FtgDepthFilter;total?:number}) {
  const p=f.floor;
  const s=f.vertical;
  const eye=s?.eye_m, half=s?.half_height_m;
  const detail=missingDetails(f.missing_probes,eye!==undefined,total);
  const rate=(n:number,size:number)=>(100*n/(size*f.missing)).toFixed(0)+'%';
  return <div className="depth-info">
    <b>Jetson の経路判定 · {eye!==undefined?'目線スキャン':'Depth フィルタ'}</b>
    {eye!==undefined && half!==undefined && <p>目線帯 {mm(eye-half)} 〜 {mm(eye+half)}。車体干渉は全高で確認。目線より低い欠測は未確認です。</p>}
    <dl>
      {s && <>
        <div><dt>高さ帯 · 単一フレーム</dt><dd>{s.bands} 回</dd></div>
        <div><dt>高さ帯の有効率</dt><dd>{s.samples ? (100*s.valid/s.samples).toFixed(1)+'%' : '—'}</dd></div>
        <div><dt>高さ帯で補完 / 手前に点</dt><dd>{s.supported} / {s.near}</dd></div>
        <div><dt>観測不足 / 連続欠測</dt><dd>{s.sparse} / {s.gaps}</dd></div>
      </>}
      <div><dt>孤立欠測の補完 / 欠測照会</dt><dd>{f.recovered} / {f.missing}</dd></div>
      {f.missing>0 && <>
        <div><dt>近傍に手前の点 / 未補完</dt><dd>{f.foreground} / {f.missing-f.foreground-f.recovered-(s?.supported??0)}</dd></div>
        <div><dt>有効率 3×3 / 5×5</dt><dd>{rate(f.valid3,9)} / {rate(f.valid5,25)}</dd></div>
      </>}
      <div><dt>床面 RANSAC</dt><dd>{p?'採用':'保留 · 固定閾値'}</dd></div>
      {p && <>
        <div><dt>推定光学中心高</dt><dd>{mm(p.height_m)}</dd></div>
        <div><dt>推定高 − 設定高</dt><dd>{p.delta_m>0?'+':''}{mm(p.delta_m)}</dd></div>
        <div><dt>前方 / 左への傾斜</dt><dd>{angle(p.forward)} / {angle(p.left)}</dd></div>
        <div><dt>支持率 / 残差 RMS</dt><dd>{(100*p.support).toFixed(1)}% / {(1000*p.rms_m).toFixed(1)} mm</dd></div>
        <div><dt>障害物から除外 / 追加</dt><dd>{f.floor_removed} / {f.floor_added} 点</dd></div>
      </>}
    </dl>
    {detail && <>
      <b>欠測で除外した候補</b>
      <dl>
        {eye!==undefined ? <div><dt>目線帯</dt><dd>{detail.lower+detail.upper} 本</dd></div> :
          <div><dt>下段 / 上段</dt><dd>{detail.lower} / {detail.upper} 本</dd></div>}
        {detail.counts.map(([label,n])=><div key={label}><dt>{label}</dt><dd>{n} 本</dd></div>)}
      </dl>
      {detail.straight && <p>{detail.straight}</p>}
    </>}
    <p>欠測は全経路の照会回数。有効率は欠測中心を含む元画像の近傍平均。床面補正はこのフレームだけに適用します。</p>
  </div>;
}
