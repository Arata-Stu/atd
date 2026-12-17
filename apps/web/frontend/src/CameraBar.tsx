import type { ReactNode } from 'react';
import type { Job } from './types';

export const modes = {stereo_calib:'Stereo', stereo_rgb_calib:'Stereo + RGB', gyro:'ジャイロ'};
export type Target = keyof typeof modes;
export type CameraProps = {jobs: Job[]; onJob: () => void; onDirty: (dirty: boolean) => void};
export type CameraSwitch = {live: boolean; setLive: (live: boolean) => void; setMode: (mode: Target) => void};
type Props = CameraSwitch & {
  mode: Target; locked: boolean; running?: boolean; clear: () => boolean; children: ReactNode;
};

export function CameraBar({mode, live, setMode, setLive, locked, running, clear, children}: Props) {
  return <div className="cam-bar">
    <div><small>REALSENSE D455</small><h2>カメラ校正</h2></div>
    <div className="cam-tabs">{[true, false].map(v =>
      <button key={String(v)} disabled={locked} className={v===live?'on':''} aria-pressed={v===live}
        onClick={() => {if (v!==live && clear()) setLive(v)}}>{v?'Live':'rosbag'}</button>)}</div>
    <select aria-label="校正対象" disabled={locked || running} value={mode}
      onChange={e => {if (clear()) setMode(e.target.value as Target)}}>
      {Object.entries(modes).map(([k, label]) => <option key={k} value={k}>{label}</option>)}
    </select>
    {children}
  </div>;
}
