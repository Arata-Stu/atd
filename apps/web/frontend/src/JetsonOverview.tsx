import { useEffect, useState } from 'react';
import { autoReadout, autoStates } from './auto_drive_view';
import type { AutoObservation } from './auto_drive_view';
import { recordingDuration, recordingPhaseText } from './recording_status';
import type { RecordingPhase } from './recording_status';
import { JetsonLoadPlots } from './JetsonLoadPlots';
import type { JetsonLoadHistory } from './JetsonLoadPlots';

interface Timed { remaining_s: number }
export interface JetsonOverviewSample {
  joy: (Timed & { connected: boolean; configuring: boolean }) | null;
  recording: (Timed & { state: RecordingPhase; elapsed_s: number | null }) | null;
  drive: (Timed & { source: 'propo' | 'dualsense' | 'host' | 'standby' | 'fault' | 'unknown' }) | null;
  load: JetsonLoadHistory | null;
}

const SOURCE = { autonomous:'自動', joy:'DualSense', propo:'プロポ', standby:'待機',
  host:'HOST・操作元未確認', fault:'基板異常', unknown:'未確認' };

export function JetsonOverview({data, auto, enabled, connected, requestStart}: {
  data?: JetsonOverviewSample | null; auto?: AutoObservation | null; enabled: boolean; connected: boolean;
  requestStart?: number;
}) {
  const [, refresh] = useState(0);
  useEffect(() => {
    if (!enabled || !connected) return;
    const timer = setInterval(() => refresh(value => value + 1), 100);
    return () => clearInterval(timer);
  }, [enabled, connected]);

  const elapsed = enabled && connected && requestStart !== undefined
    ? Math.max(0, (performance.now() - requestStart) / 1000) : Infinity;
  const fresh = <T extends Timed>(sample?: T | null) => sample && elapsed < sample.remaining_s ? sample : null;
  const joy = fresh(data?.joy), recording = fresh(data?.recording);
  const mode = (estimateAge: number) => {
    const active = autoReadout(auto, estimateAge);
    const manual = data?.drive && estimateAge < data.drive.remaining_s ? data.drive : null;
    const source = active.board ? active.source : manual?.source === 'dualsense' ? 'joy' : manual?.source ?? 'unknown';
    return {active, source};
  };
  const {active, source} = mode(elapsed);
  const snapshotSource = enabled && connected ? mode(0).source : 'unknown';
  const absent = !enabled ? '表示停止' : !connected ? '未接続' : '未確認';
  const modeText = source !== 'unknown' ? SOURCE[source]
    : snapshotSource !== 'unknown' ? `取得時 ${SOURCE[snapshotSource]}` : absent;
  const recordingText = recording ? recording.state === 'idle' ? '停止中' : recordingPhaseText(recording.state) : absent;

  return <div className="jetson-overview-grid"><dl className="live-status-overview" aria-label="Jetson の走行状態">
    <div className="live-status-tile" data-state={source === 'fault' ? 'error' : source === 'autonomous' ? 'active' : undefined}>
      <dt>走行モード</dt><dd>{modeText}</dd>
      {active.state && (active.state.state === 'braking' || active.state.state === 'latched_stop' || active.state.state === 'arming') &&
        <small>{autoStates[active.state.state]}</small>}
    </div>
    <div className="live-status-tile" data-state={joy?.connected ? 'active' : undefined}>
      <dt>Bluetooth コントローラ</dt><dd>{joy ? joy.connected ? '接続中' : '未接続' : absent}</dd>
      {joy?.configuring && <small>配置設定中</small>}
    </div>
    <div className="live-status-tile" data-state={recording?.state === 'recording' ? 'recording' : recording?.state === 'error' ? 'error' : undefined}>
      <dt>rosbag</dt><dd>{recordingText}</dd>
      {recording?.state === 'recording' && <small>{recordingDuration(recording.elapsed_s)}</small>}
    </div>
    </dl>
    <JetsonLoadPlots data={data?.load} elapsed={elapsed} enabled={enabled}/>
  </div>;
}
