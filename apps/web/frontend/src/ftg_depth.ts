// Camera optical coordinates use right, down, forward. The FTG transform already
// includes rear axle height, so z=0 is the expected floor, not the axle.
export type XYZ = [number, number, number];
export type FloorImu = {state:'accel'|'gyro'|'tf'|'orientation'|'motion'} |
  {state:'ok'; up:XYZ; accel_samples:number; gyro_samples:number; rms:number; peak:number};
export interface DepthFrame {
  floor_imu?:FloorImu;
  scan_mm?:number[];
  stamp_s:number; width:number; height:number; step:number; mm:string;
  origin:XYZ; axes:[XYZ,XYZ,XYZ]; intrinsics:[number,number,number,number];
  rear_axle_m:number; body_m:number;
}
export interface CloudPoint {p:XYZ; depth:number; index:number}

export function project(d:DepthFrame, p:XYZ):[number, number] | null {
  const [fx,fy,cx,cy] = d.intrinsics;
  const [u,v,z] = d.axes.map(a => a.reduce((s,n,i) => s + n*(p[i]-d.origin[i]), 0));
  return z > 0 ? [cx + u*fx/z, cy + v*fy/z] : null;
}

export function unproject(d:DepthFrame) {
  const points:CloudPoint[] = [];
  const [fx,fy,cx,cy] = d.intrinsics;
  const [r,b,f] = d.axes;
  for(let i=0; i<d.width*d.height; ++i) {
    const depth = parseInt(d.mm.slice(i*4,i*4+4),16)/1000;
    if (!depth) continue;
    const u = (i%d.width-cx)/fx, v = (Math.floor(i/d.width)-cy)/fy;
    const p = d.origin.map((o,j) => o + depth*(u*r[j]+v*b[j]+f[j])) as XYZ;
    points.push({p,depth,index:i});
  }
  return points;
}

// Nearest return in each half-degree bin. Gaps have no return; never join them.
export function scan(points:CloudPoint[], origin:XYZ, lower:number, upper:number) {
  const bins = new Map<number,{p:XYZ;range:number}>();
  for (const {p} of points) {
    if (p[2] <= lower || p[2] > upper) continue;
    const x = p[0]-origin[0], y = p[1]-origin[1];
    const range = Math.hypot(x,y);
    const bin = Math.round(Math.atan2(y,x)*360/Math.PI);
    if (x>0 && range<=5 && range < (bins.get(bin)?.range ?? Infinity)) bins.set(bin,{p,range});
  }
  return Array.from(bins.values());
}

function fit(samples:XYZ[]) {
  const n = samples.length;
  if(n<3) return null;
  let x=0,y=0,z=0;
  for(const [a,b,c] of samples) {x+=a/n; y+=b/n; z+=c/n;}
  let xx=0,xy=0,yy=0,xz=0,yz=0;
  for(const [a,b,c] of samples) {
    xx+=(a-x)**2; xy+=(a-x)*(b-y); yy+=(b-y)**2; xz+=(a-x)*(c-z); yz+=(b-y)*(c-z);
  }
  const det=xx*yy-xy*xy;
  if(det<1e-7) return null;
  const forward=(xz*yy-yz*xy)/det, left=(yz*xx-xz*xy)/det;
  return {forward,left,at:(u:number,v:number)=>z+forward*(u-x)+left*(v-y)};
}

// Equal weight per 5 cm cell for both diagnostic fits.
function floorCells(points:CloudPoint[], origin:XYZ) {
  const cells=new Map<number,XYZ>();
  for(const {p} of points) {
    const [x,y,z]=p;
    if(x<.3 || x>2.1 || Math.abs(y)>.85 || Math.abs(z)>.14 || z>=origin[2]-.025) continue;
    const key=Math.floor(x*20)*100+Math.floor(y*20);
    if(!cells.has(key)) cells.set(key,p);
  }
  return [...cells.values()];
}

function fitDepth(all:XYZ[], origin:XYZ) {
  if(all.length<48) return null;
  let seed=97;
  const pick=()=>all[(seed=seed*16807%2147483647)%all.length];
  let best:XYZ[]=[];
  for(let i=0;i<90;++i) {
    const m=fit([pick(),pick(),pick()]);
    if(!m || Math.hypot(m.forward,m.left)>.2) continue;
    const group=all.filter(([x,y,z])=>Math.abs(z-m.at(x,y))<=.012);
    if(group.length>best.length) best=group;
  }
  return checkedPlane(all, best, origin, fit(best));
}

function checkedPlane(all:XYZ[], best:XYZ[], origin:XYZ, model:ReturnType<typeof fit>) {
  if(best.length<48 || best.length<all.length*.55) return null;
  if(!model || Math.hypot(model.forward,model.left)>.2) return null;
  const xs=best.map(p=>p[0]).sort((a,b)=>a-b), ys=best.map(p=>p[1]).sort((a,b)=>a-b);
  const i=Math.floor(best.length*.05), j=best.length-1-i;
  if(xs[j]-xs[i]<.45 || ys[j]-ys[i]<.35 || xs[i]>1 ||
     ys[i]>origin[1] || ys[j]<origin[1]) return null;
  const rms=Math.sqrt(best.reduce((s,[x,y,z])=>s+(z-model.at(x,y))**2,0)/best.length);
  const offset=model.at(origin[0],origin[1]);
  if(rms>.009 || origin[2]-offset<.025) return null;
  return {...model,offset,rms,from:xs[i],to:xs[j],cells:best.length};
}

export function estimateFloor(points:CloudPoint[], origin:XYZ) {
  return fitDepth(floorCells(points,origin),origin);
}

function median(values:number[]) {
  const sorted=values.slice().sort((a,b)=>a-b);
  const mid=Math.floor(sorted.length/2);
  return sorted.length%2 ? sorted[mid] : (sorted[mid-1]+sorted[mid])/2;
}

// On level ground the specific force is normal to the floor. Estimate only
// the intercept from Depth, independently of the unconstrained plane fit.
function fitLevel(all:XYZ[], origin:XYZ, up:XYZ) {
  if(all.length<48 || !(up[2]>.98) || !up.every(Number.isFinite)) return null;
  const forward=-up[0]/up[2], left=-up[1]/up[2];
  const height=([x,y,z]:XYZ)=>z-forward*(x-origin[0])-left*(y-origin[1]);
  const seed=median(all.map(height));
  const best=all.filter(p=>Math.abs(height(p)-seed)<=.012);
  if(best.length<48) return null;
  const offset=median(best.map(height));
  const at=(x:number,y:number)=>offset+forward*(x-origin[0])+left*(y-origin[1]);
  return checkedPlane(all,best,origin,{forward,left,at});
}

export type FloorReading = [heightMm:number, forwardDeg:number, leftDeg:number];
export function reading(origin:XYZ, plane:ReturnType<typeof estimateFloor>):FloorReading|null {
  if(!plane) return null;
  return [(origin[2]-plane.offset)*1000, Math.atan(plane.forward)*180/Math.PI, Math.atan(plane.left)*180/Math.PI];
}

export function floorStats(rows:FloorReading[]) {
  return [0,1,2].map(i=>{
    const values=rows.map(row=>row[i]);
    const mean=values.reduce((s,a)=>s+a,0)/values.length;
    return {median:median(values),sd:Math.sqrt(values.reduce((s,a)=>s+(a-mean)**2,0)/values.length)};
  });
}

export function analyse(d:DepthFrame) {
  const points=unproject(d);
  const cells=floorCells(points,d.origin);
  const floor=fitDepth(cells,d.origin);
  const imuFloor=d.floor_imu?.state==='ok' ? fitLevel(cells,d.origin,d.floor_imu.up) : null;
  const returns=d.scan_mm ? d.scan_mm.flatMap((mm,i)=>{
    if (!mm) return [];
    const a=(i-180)*Math.PI/360, range=mm/1000;
    const p:XYZ=[d.origin[0]+range*Math.cos(a), d.origin[1]+range*Math.sin(a), d.origin[2]];
    return [{p,range}];
  }) : scan(points,d.origin,.012,d.body_m+.025);
  return {points, floor, imuFloor, returns, missing:1-points.length/(d.width*d.height)};
}
export type DepthAnalysis = ReturnType<typeof analyse>;
