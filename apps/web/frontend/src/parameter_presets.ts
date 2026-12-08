import type { TuningTarget } from './drive_tuning';
import type { Parameter } from './types';

export interface ParameterPreset {
  id: string; name: string; target: TuningTarget; node: string; values: Record<string, unknown>;
}

export const presetGroups = [
  {id: 'lookahead', title: 'Pure Pursuit の先読み', names: ['min_lookahead_m', 'lookahead_time_s', 'max_lookahead_m']},
  {id: 'pid', title: '速度 PID', names: ['speed_kp', 'speed_ki', 'speed_kd']},
  {id: 'route', title: '参照ライン・速度上限', names: ['line', 'max_speed_mps']},
];

export function parameterText(value: unknown): string {
  return typeof value === 'string' ? value : JSON.stringify(value) ?? '';
}

function matchesArray(value: unknown, example: unknown[], type: Parameter['type']) {
  if (!Array.isArray(value)) return false;
  const kind = type === 6 ? 'boolean' : type === 9 ? 'string' : [5, 7, 8].includes(Number(type))
    ? 'number' : typeof (example[0] ?? value[0]);
  return value.every(item => {
    if (typeof item !== kind) return false;
    if (typeof item !== 'number') return typeof item === 'boolean' || typeof item === 'string';
    if (type === 5) return Number.isInteger(item) && item >= 0 && item <= 255;
    if (type === 7) return Number.isSafeInteger(item);
    if (type === undefined && Number.isInteger(item) && !Number.isSafeInteger(item)) return false;
    return Number.isFinite(item);
  });
}

export function presetValues(rows: Parameter[], drafts: Record<string, string>) {
  const entries: [string, unknown][] = [];
  for (const row of rows) {
    const text = Object.hasOwn(drafts, row.name) ? drafts[row.name] : parameterText(row.value);
    try {
      let value: unknown;
      if (typeof row.value === 'string') value = text;
      else if (typeof row.value === 'number') {
        value = text.trim() ? Number(text) : NaN;
        // Without a descriptor, an int64 rounded by JSON.parse cannot safely be replayed.
        const integer = row.type === 2 || (row.type === undefined && Number.isInteger(value));
        if (!Number.isFinite(value) || (integer && !Number.isSafeInteger(value))) throw new Error();
      } else {
        value = JSON.parse(text);
        const valid = Array.isArray(row.value) ? matchesArray(value, row.value, row.type) :
          typeof value === 'boolean' && typeof row.value === 'boolean';
        if (!valid) throw new Error();
      }
      entries.push([row.name, value]);
    } catch {
      return {values: {}, error: row.name + ' の値と型を確認してください。'};
    }
  }
  const values: Record<string, unknown> = Object.fromEntries(entries);
  return {values, error: ''};
}

export function sameParameters(expected: Record<string, unknown>, actual?: Record<string, unknown>) {
  return !!actual && Object.keys(actual).length === Object.keys(expected).length && Object.entries(expected).every(([key, value]) =>
    Object.hasOwn(actual, key) && JSON.stringify(actual[key]) === JSON.stringify(value));
}
