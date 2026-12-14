import type { FtgDepthFilter, FtgDiagnostics, FtgHole, FtgLimit } from './workspace_types';

export const limits = {
  obstacle: {label:'車体干渉', color:'#be3b31', hint:'余裕を含む車体範囲に障害物の観測点あり'},
  missing: {label:'Depth 欠測', color:'#8050bc', hint:'確認位置の奥行きが未計測または無効'},
  outside: {label:'視野外', color:'#2163ba', hint:'確認位置が画角外またはカメラに近すぎます'},
  occluded: {label:'奥行き不足', color:'#ad5900', hint:'確認位置の 2.5 cm 奥まで見通せません'},
  horizon: {label:'探索距離不足', color:'#53695e', hint:'探索範囲内に必要な停止距離を確保できません'},
};

export function breakdown(d?: FtgDiagnostics | null) {
  return (Object.keys(limits) as FtgLimit[]).map(key => ({
    ...limits[key], key, count:d?.rejected.filter(row => row[0] === key).length ?? 0,
  })).filter(x => x.count).sort((a,b) => b.count - a.count);
}

export function explain(d?: FtgDiagnostics | null) {
  if (!d) return '判定の詳細は未受信';
  if (d.issue) return d.issue;
  const reasons = breakdown(d);
  if (d.passed) return d.passed + ' / ' + (d.total ?? 21) + ' 候補が通過可能';
  return reasons.map(r => r.label + ' ' + r.count).join(' ・ ') || '判定の詳細は未受信';
}

const holes:Record<FtgHole,string> = {
  edge:'画像端', empty:'5×5 全欠測', adjacent:'隣接欠測', sparse:'外周不足',
  coverage:'高さ帯の観測不足', gap:'高さ帯の連続欠測',
  range:'5 m 超', spread:'距離差', inconsistent:'逆深度不一致',
};

export function missingDetails(probes:FtgDepthFilter['missing_probes'], eye=false, total=21) {
  if (!probes?.length) return null;
  const counts = new Map<string,number>();
  let upper = 0;
  let straight = '';
  for (const [arc,cause,high,u,v,n3,n5] of probes) {
    const label = holes[cause];
    counts.set(label,(counts.get(label) ?? 0)+1);
    upper += high;
    if (arc===Math.floor(total/2)) straight = '直進候補の'+(eye?'目線':high?'上段':'下段')+' · '+label+
      ' · 元画素 ('+u+', '+v+') · '+(cause==='coverage'||cause==='gap' ?
        '最小有効 '+n3+'/9、最長欠測 '+n5+'段' : '有効 '+n3+'/9、'+n5+'/25');
  }
  return {upper, lower:probes.length-upper, straight, counts:[...counts].sort((a,b)=>b[1]-a[1])};
}
