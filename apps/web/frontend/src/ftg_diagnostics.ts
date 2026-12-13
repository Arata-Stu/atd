import type { FtgDiagnostics, FtgLimit } from './workspace_types';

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
  if (d.passed) return d.passed + ' / 21 候補が通過可能';
  return reasons.map(r => r.label + ' ' + r.count).join(' ・ ') || '判定の詳細は未受信';
}
