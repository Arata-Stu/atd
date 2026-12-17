import { useState } from 'react';
import { cloudStops, colorProfiles, defaultCloudColors, maxHeight, minHeight, parseCloudColors } from './map_cloud_colors';
import type { CloudColors } from './map_cloud_colors';
import './map_cloud_colors.css';

const key = 'atd.map.cloud-colors.v1';

export function useCloudColors() {
  const [colors, setColors] = useState(() => {
    try { return parseCloudColors(JSON.parse(localStorage.getItem(key) ?? 'null')); }
    catch { return defaultCloudColors; }
  });
  return [colors, (next: CloudColors) => {
    setColors(next);
    try { localStorage.setItem(key, JSON.stringify(next)); } catch { /* 閲覧中の選択は保持する。 */ }
  }] as const;
}

export function CloudColorControl({ colors, onChange }: { colors: CloudColors; onChange: (colors: CloudColors) => void }) {
  const picker = (channel: 'solid' | 'low' | 'high', label: string) =>
    <input type="color" aria-label={label} title={label} value={colors[channel]}
      onChange={event => onChange({ ...colors, [channel]: event.target.value })}/>;
  return <div className="cloud-colors" role="group" aria-label="点群の配色">
    <select aria-label="点群のカラーマップ" title="点群のカラーマップ" value={colors.profile}
      onChange={event => onChange({ ...colors, profile: event.target.value as CloudColors['profile'] })}>
      {Object.entries(colorProfiles).map(([name, label]) => <option value={name} key={name}>{label}</option>)}
    </select>
    {colors.profile === 'solid' ? picker('solid', '点群の色') : <>
      {colors.profile === 'custom' && picker('low', '低い点の色')}
      <span className="cloud-height-key" title="地図の Z 座標。範囲外は両端の色で表示します">
        <span className="cloud-height-bar" style={{ background: 'linear-gradient(to right,' + cloudStops(colors).join(',') + ')' }}/>
        <span className="cloud-height-ticks"><span>{minHeight} 以下</span><span>高さ (m)</span><span>{maxHeight} 以上</span></span>
      </span>
      {colors.profile === 'custom' && picker('high', '高い点の色')}
    </>}
  </div>;
}
