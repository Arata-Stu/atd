import type { Cloud } from './types';

export const colorProfiles = {
  height: '高さ・青〜橙',
  viridis: '高さ・Viridis',
  plasma: '高さ・Plasma',
  custom: 'グラデーション',
  solid: '単色',
};
export type CloudColors = { profile: keyof typeof colorProfiles; solid: string; low: string; high: string };
export const defaultCloudColors: CloudColors = { profile: 'height', solid: '#718d7e', low: '#43c7ff', high: '#fc729f' };

// 全地図で同じ Z [m] に同じ色を対応させる。範囲外の点も端の色で描く。
export const minHeight = -1, maxHeight = 3;
const palettes = {
  height: ['#7987ff', '#599ffb', '#34c7fe', '#38dcd9', '#5cdeb1', '#a4e794', '#d2df70', '#efd95c', '#ffad6b'],
  viridis: ['#440154', '#472d7b', '#3b528b', '#2c728e', '#21918c', '#28ae80', '#5ec962', '#addc30', '#fde725'],
  plasma: ['#0d0887', '#4c02a1', '#7e03a8', '#aa2395', '#cc4778', '#e66c5c', '#f89540', '#fdc527', '#f0f921'],
};

export function parseCloudColors(value: unknown): CloudColors {
  if (!value || typeof value !== 'object') return defaultCloudColors;
  const config = value as Partial<CloudColors>;
  const hex = (key: 'solid' | 'low' | 'high') => {
    const c = config[key];
    return typeof c === 'string' && /^#[a-f0-9]{6}$/i.test(c) ? c : defaultCloudColors[key];
  };
  return {
    profile: typeof config.profile === 'string' && Object.hasOwn(colorProfiles, config.profile)
      ? config.profile : defaultCloudColors.profile,
    solid: hex('solid'), low: hex('low'), high: hex('high'),
  };
}

export function cloudStops(colors: CloudColors): string[] {
  if (colors.profile === 'solid') return [colors.solid];
  if (colors.profile === 'custom') return [colors.low, colors.high];
  return palettes[colors.profile];
}

// 再描画のたびに数万回 fillStyle を変えず、点の参照を高さ別にまとめておく。
export function cloudLayers(cloud: Cloud | null | undefined, colors?: CloudColors) {
  if (!cloud?.points.length) return [];
  const stops = colors ? cloudStops(colors) : [defaultCloudColors.solid];
  const gradient = stops.length > 1;
  const layers = Array.from({ length: gradient ? 33 : 1 }, (_, i) => {
    const x = (stops.length - 1) * i / 32;
    const start = Math.floor(x);
    let color = stops[start];
    if (x !== start) {
      color = '#' + [1, 3, 5].map(offset => {
        const channel = (s: string) => parseInt(s.slice(offset, offset + 2), 16);
        const a = channel(stops[start]), b = channel(stops[start + 1]);
        return Math.round(a + (b - a) * (x - start)).toString(16).padStart(2, '0');
      }).join('');
    }
    return { color: color + (gradient ? 'cc' : '66'), points: [] as Cloud['points'] };
  });
  const unknown = { color: '#87979299', points: [] as Cloud['points'] };
  const stride = Math.max(1, Math.ceil(cloud.points.length / 60_000));
  for (let i = 0; i < cloud.points.length; i += stride) {
    const point = cloud.points[i], z = point[2];
    if (!Number.isFinite(point[0]) || !Number.isFinite(point[1])) continue;
    if (!gradient) layers[0].points.push(point);
    else if (!Number.isFinite(z)) unknown.points.push(point);
    else {
      const t = Math.max(0, Math.min(1, (z - minHeight) / (maxHeight - minHeight)));
      layers[Math.round(t * (layers.length - 1))].points.push(point);
    }
  }
  return [unknown, ...layers].filter(layer => layer.points.length);
}
