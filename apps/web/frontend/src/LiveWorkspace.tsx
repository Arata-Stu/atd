import { useEffect, useMemo, useRef, useState } from 'react';
import { api, availabilityText } from './api';
import type { Cloud, FtgSample, LiveStatus, MapDocument, Parameter, RealSenseStatus } from './workspace_types';
import type { Point } from './types';
import { gazeboGroundTruth, mapIssue, streamId, trackingLabels, trackingPose } from './localization_view';
import type { MapReference } from './localization_view';
import { captureRoute, LINE_NAMES, livePlanIssue, usablePlan } from './planning_view';
import { ControlReadout, LiveControlConfig } from './ControlReadout';
import { controlOverlay, liveControlIssue } from './control_view';
import { PlanningMetrics } from './PlanningMetrics';
import { LiveLineEditor } from './LiveLineEditor';
import type { LineSnapshot } from './LiveLineEditor';
import { AutoDrivePanel } from './AutoDrivePanel';
import { SpeedLimitNotice } from './SpeedLimitNotice';
import { JetsonOverview } from './JetsonOverview';
import { FtgPreview } from './FtgPreview';
import { floorDeadline } from './live_timing';
import { RealSenseMonitor } from './RealSenseMonitor';
import { GazeboDrivePanel } from './GazeboDrivePanel';
import { GazeboVehicleControls } from './GazeboVehicleControls';
import type { GazeboOperatorStatus } from './GazeboVehicleControls';
import { DriveTuningDialog } from './DriveTuningDialog';
import { ParameterPresetsDialog } from './ParameterPresetsDialog';
import { tuningNodes } from './drive_tuning';
import type { TuningTarget } from './drive_tuning';
import { LiveSpeed } from './LiveSpeed';
import { CommunicationMonitor } from './CommunicationMonitor';
import { MapCanvas } from './MapCanvas';
import { ReferenceLineLegend } from './SpeedLegend';
import { CaptureMap, GazeboGroundTruthLegend, LookaheadLegend } from './CaptureMap';
import { Field, Icon, Tag } from './workspace_ui';
import { EMPTY_VELOCITY_HISTORY, updateVelocityHistory, velocitySegments } from './live_velocity';
import type { VelocitySeries } from './live_velocity';

const VO_COLOR = '#16876b', RPM_IMU_COLOR = '#286baa';

function SpeedPlot({ vo, rpmImu, label, unit, windowSeconds }: {
  vo: VelocitySeries; rpmImu: VelocitySeries; label: string; unit: string; windowSeconds?: number;
}) {
  const width = 900, height = 170, pad = 38;
  const times = [...vo, ...rpmImu].flat().map(([time]) => time);
  const first = times.length ? Math.min(...times) : 0, last = times.length ? Math.max(...times) : 1;
  const span = windowSeconds ?? Math.max(30, last - first);
  const windowStart = last - span;
  const traces = [{ segments: vo, color: VO_COLOR }, { segments: rpmImu, color: RPM_IMU_COLOR, dash: '7 4' }]
    .map(({segments, ...style}) => ({ ...style,
      segments: segments.map(segment => segment.filter(([time]) => time >= windowStart)).filter(segment => segment.length) }));
  const values = traces.flatMap(trace => trace.segments.flat().map(([, value]) => value));
  const angularExtent = Math.max(.1, ...values.map(Math.abs)) * 1.1;
  const min = unit === 'rad/s' ? -angularExtent : Math.min(0, ...values) * 1.1;
  const max = unit === 'rad/s' ? angularExtent : Math.max(1, ...values) * 1.1;
  const x = (time: number) => pad + (time - windowStart) / span * (width - pad - 16);
  const y = (value: number) => height - pad - (value - min) / (max - min) * (height - pad - 18);
  return <div className="speed-plot">
    <svg viewBox={`0 0 ${width} ${height}`} role="img" aria-label={`受信した${label}の時系列。横軸は測定時刻の秒、縦軸は${unit}。`}>
      {[0, .5, 1].map(p => {
        const value = min + p * (max - min);
        return <g key={p}><line x1={pad} y1={y(value)} x2={width - 16} y2={y(value)} stroke="#e0e6e3"/>
          <text x="2" y={y(value) + 4} fontSize="11" fill="#87958d">{value.toFixed(1)}</text></g>;
      })}
      <text x={width - 35} y={height - 6} fontSize="11" fill="#87958d">秒</text>
      <text x={pad} y={height - 6} fontSize="11" fill="#87958d">−{span.toFixed(0)}</text>
      <text x={width - 55} y={height - 6} fontSize="11" fill="#87958d">0</text>
      {traces.map(({segments, color, dash}) =>
        <g stroke={color} strokeWidth="2.5" strokeLinejoin="round" key={color}>
          {segments.map((points, i) => points.length === 1
            ? <circle key={i} cx={x(points[0][0])} cy={y(points[0][1])} r="1.2" fill={color}/>
            : <polyline key={i} points={points.map(([time, value]) => `${x(time)},${y(value)}`).join(' ')}
                fill="none" strokeDasharray={dash}/>)}
        </g>)}
    </svg>
    {!values.length && <span className="chart-empty">{label}データの受信を待っています</span>}
  </div>;
}
interface LiveProps {
  notify: (message: string, error?: boolean) => void; capture: boolean; onCapture: (capture: boolean) => void;
}
interface ParameterSnapshot { items: Parameter[]; identity: { instance_id: string } }
type JetsonMonitor = 'auto' | 'map' | 'ftg' | 'vehicle';
type ObservedMonitor = { view: Exclude<JetsonMonitor, 'auto'>; autoActive: boolean };
type DisplayedMap = Pick<NonNullable<LiveStatus['localization']>, 'map_id' | 'hdmap_sha256' | 'map_sha256'>;

export function LiveWorkspace(props: LiveProps) {
  const [target, setTarget] = useState<TuningTarget>(() => localStorage.getItem('atd.live.target') === 'gazebo' ? 'gazebo' : 'jetson');
  const [view, setView] = useState<'monitor' | 'details' | 'performance'>('monitor');
  const heading = <div className="live-view-switch">
    <h2>{props.capture ? '録画用表示' : 'ライブ観測'}</h2>
    {!props.capture && <div className="live-view-buttons" role="group" aria-label="ライブ表示の切り替え">
      <button type="button" aria-pressed={view === 'monitor'} onClick={() => setView('monitor')}>走行モニター</button>
      <button type="button" aria-pressed={view === 'performance'} onClick={() => setView('performance')}>通信・性能</button>
      <button type="button" aria-pressed={view === 'details'} onClick={() => setView('details')}>詳細・設定</button>
    </div>}
  </div>;
  // 統計を見る間は走行画面の高頻度ポーリングや地図の読込を停止する。
  if (!props.capture && view === 'performance') return <CommunicationMonitor heading={heading} initialTarget={target}/>;
  return <LiveSession key={target} {...props} heading={heading} details={!props.capture && view === 'details'} target={target} selectTarget={next => {
    localStorage.setItem('atd.live.target', next);
    setTarget(next);
  }}/>;
}

function LiveSession({notify, capture, onCapture, target, selectTarget, heading, details}: LiveProps & {
  target: TuningTarget; selectTarget: (next: TuningTarget) => void;
  heading: React.ReactNode; details: boolean;
}) {
  const gazebo = target === 'gazebo';
  const source = gazebo ? 'Gazebo' : 'Jetson';
  const [jetsonMonitor, setJetsonMonitor] = useState<JetsonMonitor>('auto');
  const [observedMonitor, setObservedMonitor] = useState<ObservedMonitor | null>(null);
  const compact = !gazebo && !capture && !details;
  const [status, setStatus] = useState<LiveStatus | null>(null), [error, setError] = useState(''), [enabled, setEnabled] = useState(true);
  const [operatorStatus, setOperatorStatus] = useState<GazeboOperatorStatus | null>(null);
  const [requestTiming, setRequestTiming] = useState<{startedAt: number; receivedAtMs: number; roundTripMs: number} | null>(null);
  const [maps, setMaps] = useState<MapDocument[]>([]), [mapId, setMapId] = useState(''), [baseReference, setReference] = useState<MapReference | null>(null), [cloud, setCloud] = useState<Cloud | null>(null);
  const [node, setNode] = useState(''), [parameters, setParameters] = useState<Parameter[]>([]), [drafts, setDrafts] = useState<Record<string, string>>({}), [busy, setBusy] = useState(false);
  const [parameterInstance, setParameterInstance] = useState('');
  const [tuningInstance, setTuningInstance] = useState('');
  const [presetInstance, setPresetInstance] = useState('');
  const presetBridge = gazebo ? operatorStatus?.instance :
    enabled && status?.connected && status.identity?.environment === target ? status.identity.instance_id : '';
  const presetNodes = gazebo ? (operatorStatus ? [tuningNodes.gazebo] : []) : status?.parameter_nodes ?? [];
  const hasDriveNode = gazebo ? !!operatorStatus :
    status?.identity?.environment === target && !!status.parameter_nodes?.includes(tuningNodes[target]);
  const liveInstance = gazebo ? operatorStatus?.instance :
    enabled && status?.connected && hasDriveNode ? status.identity?.instance_id : '';
  const [velocityHistory, setVelocityHistory] = useState(EMPTY_VELOCITY_HISTORY);
  const [rpmImuHistory, setRpmImuHistory] = useState(EMPTY_VELOCITY_HISTORY);
  const [rpmImuExpired, setRpmImuExpired] = useState(true);
  const [plotMetric, setPlotMetric] = useState<'linear' | 'angular'>('linear');
  const [expired, setExpired] = useState(false), [planExpired, setPlanExpired] = useState(false);
  const [controlExpired, setControlExpired] = useState(false), [speedExpired, setSpeedExpired] = useState(false);
  const [gtExpired, setGtExpired] = useState(true);
  const [camera, setCamera] = useState<RealSenseStatus | null>(null);
  const [cameraExpired, setCameraExpired] = useState(true);
  const [ftgDepth, setFtgDepth] = useState<FtgSample | null>(null);
  const [ftgFrame, setFtgFrame] = useState<FtgSample | null>(null);
  const [ftgDriveExpired, setFtgDriveExpired] = useState(true);
  const [ftgExpired, setFtgExpired] = useState(true);
  const [floorExpired, setFloorExpired] = useState(true);
  const [mapError, setMapError] = useState(''), [mapReload, setMapReload] = useState(0);
  const [instanceId, setInstanceId] = useState('');
  const [displayedMap, setDisplayedMap] = useState<DisplayedMap | null>(null);
  const [parameterNodes, setParameterNodes] = useState<string[]>([]);
  const observedInstance = useRef('');
  const selectedId = (details && mapId) || displayedMap?.map_id || '';
  const [editingLine, setEditingLine] = useState(false);
  const [snapshot, setSnapshot] = useState<LineSnapshot | null>(null);
  const [lineError, setLineError] = useState('');
  const [lineRead, setLineRead] = useState(0);
  const session = status?.auto_drive?.session_id;
  const revision = status?.planning?.line_revision;
  const runningLine = status?.planning?.line;
  const lineInstance = !gazebo && liveInstance && session ? liveInstance : '';
  useEffect(() => {
    if (!lineInstance || revision === undefined || !runningLine) return;
    let cancelled = false;
    setLineError('');
    api<LineSnapshot>('live/line', {action:'read',instance_id:lineInstance}).then(result => {
      if (!cancelled) setSnapshot(result);
    }).catch(e => { if (!cancelled) setLineError((e as Error).message); });
    return () => { cancelled = true; };
  }, [lineInstance, session, revision, runningLine, lineRead]);
  const synced = !!snapshot && snapshot.session === session && snapshot.revision === revision && snapshot.line === runningLine;
  const overlay = snapshot?.session === session ? snapshot?.overlay : null;
  const editedReference = useMemo(() => {
    if (!overlay || !baseReference) return baseReference;
    const document = baseReference.document;
    return {...baseReference, document:{...document, lines:{...document.lines, ...overlay.lines}}};
  }, [baseReference, overlay]);
  const reference = !gazebo && (revision || overlay) && !synced ? null : editedReference;
  const doc = reference?.document.id === selectedId ? reference.document : null;
  const deployment = displayedMap?.hdmap_sha256;
  const visualMap = displayedMap?.map_sha256;
  const [trail, setTrail] = useState<Point[]>([]);
  const poseStream = useRef('');
  const lastPose = useRef(0);
  const [hz, setHz] = useState(10);
  const [actualHz, setActualHz] = useState(0);
  const rate = useRef(hz);
  rate.current = hz;
  const gazeboVelocityStream = useRef('');
  useEffect(() => {
    if (!details) return;
    let cancelled = false;
    api<{ items: MapDocument[] }>('maps').then(x => { if (!cancelled) setMaps(x.items); })
      .catch(e => { if (!cancelled) notify(e.message, true); });
    return () => { cancelled = true; };
  }, [notify, details]);
  useEffect(() => {
    if (!enabled && !gazebo) return; let cancelled = false; let timer: ReturnType<typeof setTimeout>, expiry: ReturnType<typeof setTimeout>, planExpiry: ReturnType<typeof setTimeout> | undefined, controlExpiry: ReturnType<typeof setTimeout> | undefined, speedExpiry: ReturnType<typeof setTimeout> | undefined;
    let ftgDriveExpiry: ReturnType<typeof setTimeout> | undefined;
    let floorExpiry: ReturnType<typeof setTimeout> | undefined;
    let floor: ReturnType<typeof floorDeadline> | undefined;
    let gtExpiry: ReturnType<typeof setTimeout> | undefined, cameraExpiry: ReturnType<typeof setTimeout> | undefined, ftgExpiry: ReturnType<typeof setTimeout> | undefined, rpmImuExpiry: ReturnType<typeof setTimeout> | undefined;
    let since = performance.now(), replies = 0;
    async function poll() {
      let delay = 750;
      try {
        const start = performance.now();
        const value = await api<LiveStatus>('live/status?target=' + target);
        if (cancelled) return;
        const elapsed = performance.now() - start;
        if (gazebo) {
          const instance = value.connected && value.identity?.environment === 'gazebo' &&
            value.parameter_nodes?.includes(tuningNodes.gazebo) && value.identity.instance_id;
          setOperatorStatus(instance ? {instance, data: value.gazebo, pollStart: start} : null);
          if (!enabled) {
            // Keep vehicle commands and their acknowledgement live while plots are frozen.
            timer = setTimeout(poll, 250);
            return;
          }
        }
        setRequestTiming({startedAt: start, receivedAtMs: Date.now(), roundTripMs: elapsed});
        setStatus(value); setError('');
        const instance = value.connected ? value.identity?.instance_id : undefined;
        if (instance && instance !== observedInstance.current) {
          observedInstance.current = instance;
          setInstanceId(instance);
          setDisplayedMap(null);
          setParameterNodes([]);
          setVelocityHistory(EMPTY_VELOCITY_HISTORY);
          setRpmImuHistory(EMPTY_VELOCITY_HISTORY);
          clearTimeout(cameraExpiry);
          setCamera(null);
          setCameraExpired(true);
          setFtgDepth(null);
          setFtgFrame(null);
          floor = undefined;
        }
        const map = value.connected && (value.localization ?? (gazebo && value.identity?.environment === 'gazebo'
          ? value.gazebo?.ground_truth : null));
        if (map) {
          const {map_id, hdmap_sha256, map_sha256} = map;
          setDisplayedMap(previous => previous?.map_id === map_id && previous.hdmap_sha256 === hdmap_sha256 &&
            previous.map_sha256 === map_sha256 ? previous : {map_id, hdmap_sha256, map_sha256});
        }
        if (value.connected && value.parameter_nodes?.length) setParameterNodes(value.parameter_nodes);
        if (value.gazebo) delay = 100;
        else if (value.auto_drive?.publishers === 1 || value.localization) delay = 1000 / rate.current;
        else if (value.ftg?.available) delay = 250;
        clearTimeout(expiry); clearTimeout(planExpiry); clearTimeout(controlExpiry); clearTimeout(speedExpiry);
        const expireAfter = (seconds: number | undefined, set: (expired: boolean) => void) => {
          const ms = (seconds ?? 0) * 1000 - elapsed;
          const fresh = Number.isFinite(ms) && ms > 0;
          set(!fresh);
          if (fresh) {
            delay = Math.min(delay, Math.max(50, ms / 2));
            return setTimeout(() => set(true), ms);
          }
        };
        planExpiry = expireAfter(value.planning?.remaining_s, setPlanExpired);
        controlExpiry = expireAfter(value.control?.remaining_s, setControlExpired);
        speedExpiry = expireAfter(value.speed_control?.remaining_s, setSpeedExpired);
        clearTimeout(gtExpiry);
        if (value.gazebo) gtExpiry = expireAfter(value.gazebo.ground_truth?.remaining_s, setGtExpired);
        // A status poll may omit diagnostics before the last received sample expires.
        if (!gazebo && value.connected && value.realsense?.streams.length) {
          clearTimeout(cameraExpiry);
          setCamera(value.realsense);
          cameraExpiry = expireAfter(value.realsense.remaining_s, setCameraExpired);
        }
        if (!gazebo) {
          const sample = value.connected && value.ftg?.available ? value.ftg.current : null;
          clearTimeout(floorExpiry);
          if (!value.connected || !value.ftg?.available || (sample && !sample.depth_enabled)) floor = undefined;
          if (sample?.depth) {
            floor = floorDeadline(floor, sample.depth.stamp_s, performance.now(), sample.remaining_s, elapsed);
          }
          const floorMs = (floor?.until ?? 0) - performance.now();
          setFloorExpired(!(floorMs > 0));
          if (floorMs > 0) floorExpiry = setTimeout(() => setFloorExpired(true), floorMs);
          // 入力待ちや欠測では、描画済みの障害物と経路を最後の観測として保持する。
          if (sample?.depth) {
            setFtgDepth(prev => prev?.stamp_s === sample.stamp_s && prev.state === sample.state ? prev : sample);
          } else if (sample && !sample.depth_enabled) {
            setFtgDepth(null);
          }
          if (sample && sample.state !== 'waiting_input') {
            setFtgFrame(previous => previous?.stamp_s === sample.stamp_s && previous.state === sample.state ? previous : sample);
          }
          clearTimeout(ftgExpiry); clearTimeout(ftgDriveExpiry);
          ftgExpiry = expireAfter(sample?.remaining_s, setFtgExpired);
          ftgDriveExpiry = expireAfter(value.ftg?.drive?.remaining_s, setFtgDriveExpired);
        }
        clearTimeout(rpmImuExpiry);
        if (!gazebo) {
          const rpmImu = value.connected && value.rpm_imu_velocity && !value.rpm_imu_velocity.stale ? value.rpm_imu_velocity : null;
          rpmImuExpiry = expireAfter(rpmImu?.remaining_s, expired => {
            setRpmImuExpired(expired);
            if (expired) setRpmImuHistory(previous => updateVelocityHistory(previous));
          });
          if (rpmImuExpiry !== undefined && rpmImu) {
            setRpmImuHistory(previous => updateVelocityHistory(previous, rpmImu, rpmImu.stream_id));
          }
        }
        const loc = value.localization;
        if (!gazebo && (loc || value.auto_drive?.publishers === 1)) {
          const now = performance.now();
          delay = Math.max(0, 1000 / rate.current - (now - start));
          replies++;
          if (now - since >= 1500) {
            setActualHz(1000 * replies / (now - since));
            replies = 0; since = now;
          }
        }
        const remaining = loc ? loc.remaining_s * 1000 - (performance.now() - start) : 2500;
        const timely = Number.isFinite(remaining) && remaining > 0;
        setExpired(!timely);
        const pose = timely ? trackingPose(value) : null;
        const stream = pose ? streamId(value) : '';
        if (stream !== poseStream.current) { poseStream.current = stream; lastPose.current = 0; setTrail([]); }
        if (timely) expiry = setTimeout(() => {
          setExpired(true); setTrail([]); poseStream.current = '';
          setVelocityHistory(previous => updateVelocityHistory(previous));
        }, remaining);
        if (pose && loc) {
          const batch = loc.trail ?? [[loc.stamp, pose.x, pose.y]];
          const reset = loc.stamp < lastPose.current || (loc.trail && batch[0]?.[0] > lastPose.current);
          const after = reset ? 0 : lastPose.current;
          lastPose.current = loc.stamp;
          setTrail(previous => {
            const points: Point[] = reset ? [] : previous.slice();
            for (const [t, x, y] of batch) {
              if (t <= after || t > loc.stamp || ![t,x,y].every(Number.isFinite)) continue;
              const last = points.at(-1);
              if (!last || Math.hypot(last[0]-x, last[1]-y) >= .005) points.push([x,y]);
            }
            return points.slice(-6000);
          });
        }
        const velocity = value.connected && timely && (!loc || stream) ? value.velocity : null;
        const velocityStream = loc ? stream : `${value.identity?.instance_id ?? ''}:${velocity?.frame ?? ''}`;
        const resetGazeboHistory = gazebo && gazeboVelocityStream.current !== velocityStream;
        if (resetGazeboHistory) gazeboVelocityStream.current = velocityStream;
        setVelocityHistory(previous => updateVelocityHistory(resetGazeboHistory ? EMPTY_VELOCITY_HISTORY : previous,
          velocity, velocityStream));
      } catch (e) {
        if (!cancelled) {
          if (gazebo) setOperatorStatus(null);
          if (enabled) {
            setError((e as Error).message); setStatus(null); setTrail([]); poseStream.current = '';
            setVelocityHistory(previous => updateVelocityHistory(previous));
            setRpmImuHistory(previous => updateVelocityHistory(previous));
          }
        }
      }
      if (!cancelled) timer = setTimeout(poll, delay);
    }
    void poll(); return () => { cancelled = true; clearTimeout(timer); clearTimeout(expiry); clearTimeout(planExpiry); clearTimeout(controlExpiry); clearTimeout(speedExpiry); clearTimeout(gtExpiry); clearTimeout(cameraExpiry); clearTimeout(ftgExpiry); clearTimeout(ftgDriveExpiry); clearTimeout(floorExpiry); clearTimeout(rpmImuExpiry); };
  }, [enabled, target, gazebo]);
  useEffect(() => {
    let cancelled = false;
    setReference(null); setMapError('');
    if (!selectedId) return;
    const path = 'maps/' + encodeURIComponent(selectedId);
    api<MapReference>(path + '/live-reference')
      .then(map => { if (!cancelled) setReference(map); })
      .catch(e => { if (!cancelled) setMapError(e.message); });
    return () => { cancelled = true; };
  }, [selectedId, deployment, visualMap, mapReload]);
  useEffect(() => {
    let cancelled = false;
    setCloud(null);
    if (!details || !selectedId) return;
    api<Cloud>('maps/' + encodeURIComponent(selectedId) + '/cloud')
      .then(points => { if (!cancelled) setCloud(points); })
      .catch(() => { /* The Raceline overlay can also be used without a point cloud. */ });
    return () => { cancelled = true; };
  }, [selectedId, deployment, visualMap, mapReload, details]);
  function showParameters(snapshot: ParameterSnapshot) {
    setParameterInstance(snapshot.identity.instance_id);
    const items = gazebo ? snapshot.items.filter(p => p.name !== 'operator_paused') : snapshot.items;
    setParameters(items);
    setDrafts(Object.fromEntries(items.map(p => [p.name, typeof p.value === 'string' ? p.value : JSON.stringify(p.value)])));
  }
  async function loadParameters() {
    if (!node) return; setBusy(true);
    try {
      showParameters(await api<ParameterSnapshot>('live/parameters?target=' + target + '&node=' + encodeURIComponent(node)));
    }
    catch (e) { notify((e as Error).message, true); } finally { setBusy(false); }
  }
  const allowApply = enabled && status?.connected && status.parameter_nodes?.includes(node) &&
    parameterInstance === status.identity?.instance_id;
  async function applyParameter(parameter: Parameter) {
    if (!allowApply) return;
    setBusy(true);
    try {
      const text = drafts[parameter.name];
      const value = typeof parameter.value === 'string' ? text : JSON.parse(text);
      const result = await api<ParameterSnapshot & {applied: boolean}>('live/parameters?target=' + target,
        {node, instance_id:parameterInstance, values:{[parameter.name]:value}});
      if (result.identity.instance_id !== parameterInstance) {
        setParameters([]); setParameterInstance('');
        throw new Error('接続先が切り替わりました。現在値を再取得してください。');
      }
      showParameters(result);
      if (result.applied !== true) throw new Error(`${parameter.name} の読戻し値と指定値が一致しません`);
      notify(`${parameter.name} を ${source} に適用しました`);
    } catch (e) { notify((e as Error).message, true); }
    finally { setBusy(false); }
  }
  const loc = status?.localization;
  const current = enabled && status?.connected && !expired && (!loc || (!loc.stale && loc.state === 'tracking'));
  const freshPose = current && status?.pose && !status.pose.stale ? status.pose : null;
  const issue = loc && doc && reference ? mapIssue(loc, reference) : '';
  const mapPose = loc && doc && !issue && freshPose?.frame === 'map' ? freshPose : null;
  const freshVelocity = current && status?.velocity && !status.velocity.stale ? status.velocity : null;
  const freshRpmImu = !gazebo && enabled && status?.connected && !rpmImuExpired &&
    status.rpm_imu_velocity && !status.rpm_imu_velocity.stale ? status.rpm_imu_velocity : null;
  const tracking = !enabled ? '表示停止' : !status?.connected ? '未接続' : !loc ? '未受信'
    : expired || loc.stale ? '更新途絶' : trackingLabels[loc.state];
  const plan = status?.planning;
  const route = captureRoute(status, expired || planExpired);
  const selectedLine = gazebo || hasDriveNode ? route.line : plan?.line && LINE_NAMES[plan.line] ? plan.line : null;
  const planningIssue = !enabled ? '表示を一時停止しています。' : issue || route.issue || livePlanIssue(status, expired || planExpired);
  const planFrame = !planningIssue && doc && usablePlan(plan) ? plan : null;
  const control = status?.control;
  const controlIssue = planFrame ? liveControlIssue(status, controlExpired) : '有効な走行計画を待っています。';
  const controlFrame = !controlIssue ? control : null;
  const displayedLine = selectedLine ?? (gazebo || hasDriveNode ? null : 'raceline');
  const mapControl = route.plan && displayedLine && route.line === displayedLine &&
    (doc?.lines[displayedLine]?.points?.length ?? 0) >= 2 ? controlFrame : null;
  const autoActive = (status?.auto_drive?.publishers ?? 0) > 0;
  const nextMonitor = !gazebo && enabled && status?.connected
    ? autoActive || status.localization ? 'map' : status.ftg?.available ? 'ftg' : 'vehicle'
    : null;
  useEffect(() => {
    if (!nextMonitor || (observedMonitor?.view === nextMonitor && observedMonitor.autoActive === autoActive)) return;
    const next: ObservedMonitor = {view: nextMonitor, autoActive};
    if (!observedMonitor) { setObservedMonitor(next); return; }
    // Keep the current layout until a changed publisher set persists across polls.
    const timer = setTimeout(() => setObservedMonitor(next), 1500);
    return () => clearTimeout(timer);
  }, [nextMonitor, autoActive, observedMonitor]);
  const monitor = jetsonMonitor !== 'auto' ? jetsonMonitor : observedMonitor?.view ?? 'vehicle';
  const connectionMessage = status?.history_issue || snapshot?.history_issue || (enabled && (error || (status && !status.connected))
    ? error || status?.message || availabilityText(status?.availability) ||
      (gazebo ? 'Notebook で atd gazebo closed-loop --web を起動してください。' : '右上の「Jetson 接続設定」を確認してください。')
    : '');
  const groundTruth = gazebo ? gazeboGroundTruth(status, doc ? reference : null, !enabled || gtExpired) : undefined;
  const captureMap = <CaptureMap status={status} reference={doc ? reference : null} trail={trail} groundTruth={groundTruth}
    enabled={enabled} expired={expired} planExpired={planExpired} controlExpired={controlExpired}
    error={mapError} reload={() => setMapReload(n => n + 1)}/>;
  const rpmImuSeries = velocitySegments(rpmImuHistory, 'linear_mps');
  const metric = plotMetric === 'linear' ? 'linear_mps' : 'angular_rps';
  const unit = plotMetric === 'linear' ? 'm/s' : 'rad/s';
  const rpmImuValue = freshRpmImu?.[metric];
  const velocityPlot = <div className="live-velocity-history">
    <div className="card-heading"><div className="button-row">
      <h3>走行データの時系列</h3>
      <select className="plot-selector" aria-label="時系列に表示する値" value={plotMetric}
        onChange={e => setPlotMetric(e.target.value as 'linear' | 'angular')}>
        <option value="linear">車速 [m/s]</option><option value="angular">角速度 [rad/s]</option>
      </select></div>
      <button className="button quiet small" onClick={() => {
        setVelocityHistory(EMPTY_VELOCITY_HISTORY); setRpmImuHistory(EMPTY_VELOCITY_HISTORY);
      }}>履歴をクリア</button>
    </div>
    {!gazebo && <div className="planning-legend" aria-label="時系列の凡例">
      <span><i style={{borderColor: VO_COLOR}}/>{!loc && freshVelocity ? '車速入力' : 'VSLAM'}</span>
      <span><i style={{borderColor: RPM_IMU_COLOR, borderTopStyle: 'dashed'}}/>RPM＋ジャイロ EKF
        {typeof rpmImuValue === 'number' && Number.isFinite(rpmImuValue) && ` ${rpmImuValue.toFixed(2)} ${unit}`}</span>
    </div>}
    <SpeedPlot vo={velocitySegments(velocityHistory, metric)}
      rpmImu={plotMetric === 'linear' ? rpmImuSeries : velocitySegments(rpmImuHistory, metric)}
      label={plotMetric === 'linear' ? '車速' : '角速度'} unit={unit} windowSeconds={gazebo ? undefined : 30}/>
  </div>;
  function togglePolling() {
    if (!enabled) {
      setStatus(null);
      setCameraExpired(true);
    }
    lastPose.current = 0; setTrail([]);
    setVelocityHistory(previous => updateVelocityHistory(previous));
    setRpmImuHistory(previous => updateVelocityHistory(previous));
    setEnabled(!enabled);
  }
  return <div className={capture ? 'live-capture live-overview' : 'content-page live-page' + (details ? '' : ' live-overview') + (compact ? ' live-jetson-monitor' : '')}>
    <div className="page-intro live-toolbar">{heading}<div className="button-row">
      <label>観測先 <select aria-label="ライブ観測の接続先" value={target} disabled={busy}
        onChange={event => selectTarget(event.target.value as TuningTarget)}>
        <option value="jetson">Jetson（SSH）</option><option value="gazebo">Gazebo（Notebook）</option>
      </select></label>
      {!gazebo && !details && !capture && <label>表示内容 <select aria-label="Jetsonのライブ表示内容" value={jetsonMonitor}
        onChange={event => setJetsonMonitor(event.target.value as JetsonMonitor)}>
        <option value="auto">自動選択</option><option value="map">地図走行</option><option value="ftg">FTG</option>
        <option value="vehicle">車両状態</option>
      </select></label>}
      <span className={'connection-indicator live-connection ' + (enabled && status?.connected ? 'online' : '')}><i/>
        {!enabled ? '表示を一時停止' : status?.connected ? '観測接続中' : '未接続'}</span>
      {gazebo && <GazeboVehicleControls key={operatorStatus?.instance ?? ''} status={operatorStatus}/>}
      {!capture && <button className="button" disabled={!presetBridge || !presetNodes.length}
        onClick={() => setPresetInstance(presetBridge || '')}>パラメータプリセット</button>}
      {!gazebo && !details && monitor === 'map' && <label title="応答を受け取ってから次の要求を送ります。実測は直近の受信頻度です。">
        更新 <select value={hz} onChange={e => setHz(Number(e.target.value))}>
          {[2,5,10,20,30].map(n => <option key={n} value={n}>{n} Hz</option>)}
        </select> {enabled && status?.connected && actualHz > 0 && <small>実測 {actualHz.toFixed(1)} Hz</small>}
      </label>}
      {!capture && lineInstance && <button className="button" title={lineError || '走行ラインの形状・速度を調整'}
        onClick={() => {
          if (!synced || !reference || !loc || mapIssue(loc, reference)) {
            notify(lineError || '走行中の地図とライン版を照合しています。', true); setLineRead(n => n+1);
          } else setEditingLine(true);
        }}>ライン編集</button>}
      {!capture && <button className="button" disabled={!liveInstance} onClick={() => setTuningInstance(liveInstance || '')}>
        <Icon name="settings" size={15}/>走行設定</button>}
      <button className="button live-poll-toggle" onClick={togglePolling}>{enabled ? '表示を一時停止' : '表示を再開'}</button>
      <button className="button" onClick={() => onCapture(!capture)}>{capture ? '通常表示に戻る' : '録画用表示'}</button>
    </div></div>
    <div className="live-connection-note" role="status" title={connectionMessage || undefined}>{connectionMessage}</div>
    {!gazebo && enabled && status?.connected && status.identity?.environment === 'jetson' && status.auto_drive && requestTiming &&
      <SpeedLimitNotice data={status.auto_drive} requestStart={requestTiming.startedAt}/>}
    {!gazebo && !details && <JetsonOverview data={status?.jetson_overview} auto={status?.auto_drive}
      connected={!!status?.connected} enabled={enabled} requestStart={requestTiming?.startedAt}/>}
    {!gazebo && details && <RealSenseMonitor data={camera} expired={cameraExpired || !status?.connected} enabled={enabled}/>}
    {!details && gazebo && <GazeboDrivePanel data={status?.gazebo} enabled={enabled} captureMap={captureMap}/>}
    {!details && !gazebo && monitor === 'ftg' && <FtgPreview instance={capture ? undefined : presetBridge} data={status?.ftg} connected={!!status?.connected}
      depthFrame={ftgDepth} floorExpired={floorExpired} driveExpired={ftgDriveExpired} frame={ftgFrame} expired={ftgExpired} enabled={enabled}/>}
    {!details && !gazebo && monitor === 'vehicle' && <section className="content-card live-vehicle-only">{velocityPlot}</section>}
    {!details && !gazebo && monitor === 'map' && <AutoDrivePanel data={status?.auto_drive} connected={!!status?.connected} enabled={enabled}
      requestStartedAt={requestTiming?.startedAt ?? 0} capture={capture} receivedAtMs={requestTiming?.receivedAtMs}
      roundTripMs={requestTiming?.roundTripMs} compact={compact} showAutoTelemetry={!!observedMonitor?.autoActive}
      captureMap={captureMap} fallbackPlot={velocityPlot} rpmImuSeries={rpmImuSeries}/>}
    {details && <>
    <div className="telemetry-grid"><div className="metric-card"><span>車速</span><strong>{freshVelocity ? freshVelocity.linear_mps.toFixed(2) : '—'}<small>m/s</small></strong><span className="metric-caption">{freshVelocity ? `受信 ${freshVelocity.age_s?.toFixed(1) ?? '—'} 秒前` : '新しい速度データなし'}</span></div><div className="metric-card"><span>自己位置 X / Y</span><strong className="coordinate-value">{freshPose ? `${freshPose.x.toFixed(2)} / ${freshPose.y.toFixed(2)}` : '— / —'}<small>m</small></strong><span className="metric-caption">{freshPose?.frame || '座標系未受信'}</span></div><div className="metric-card"><span>姿勢角</span><strong>{freshPose ? (freshPose.yaw * 180 / Math.PI).toFixed(1) : '—'}<small>°</small></strong><span className="metric-caption">{freshPose ? `${freshPose.frame} 座標系のYaw` : '座標系未受信'}</span></div><div className="metric-card"><span>自己位置の追跡状態</span><strong aria-live="polite">{tracking}</strong><span className="metric-caption">{loc ? loc.map_id : '地図 ID 未受信'}</span></div></div>
    <div className="live-columns"><section className="content-card live-map"><div className="card-heading"><h3>{selectedLine ? LINE_NAMES[selectedLine] + ' の前方軌道' : '走行ラインと自己位置'}</h3><select aria-label="表示する地図" value={mapId} onChange={e => setMapId(e.target.value)}><option value="">{source} の地図を表示{loc?.map_id ? ' · ' + loc.map_id : ''}</option>{maps.map(map => <option value={map.id} key={map.id}>{map.title || map.id}</option>)}</select></div><div className="live-planning" aria-label="ライブ走行計画"><PlanningMetrics frame={planFrame}
          reason={planningIssue || (!doc ? 'Notebook の地図と照合しています。' : '')}/>
        {!gazebo && <ControlReadout frame={controlFrame} issue={controlIssue}>
          {controlFrame?.config && <LiveControlConfig config={controlFrame.config}/>}
        </ControlReadout>}</div>
      <MapCanvas doc={doc} groundTruth={groundTruth} controlTarget={controlOverlay(mapControl, mapControl?.vehicle_pose)} cloud={doc ? cloud : null} referenceLine={displayedLine} forwardPath={planFrame?.trajectory}
        pose={planFrame?.vehicle_pose || mapPose} trail={mapPose ? trail : []}/>
      <div className="planning-legend">
        {displayedLine && <ReferenceLineLegend raceline={displayedLine === 'raceline' ? doc?.lines.raceline : undefined}>
          <span><i/>{LINE_NAMES[displayedLine]}</span>
        </ReferenceLineLegend>}
        <span><i className="plan-path"/>前方軌道</span><LookaheadLegend distance={mapControl?.actual_lookahead_m}/>
        <span><i className="plan-trail"/>{gazebo ? '推定軌跡・姿勢' : '実走軌跡'}</span>
        {gazebo ? <GazeboGroundTruthLegend truth={groundTruth ?? null}/> : <span>矢印は車両の向き</span>}
      </div>
      {(issue || mapError) && <div className="inline-note" role="status"><span>{mapError ? `Notebook の地図「${selectedId}」を確認してください。${mapError}` : issue}</span>
        <button className="button small" onClick={() => setMapReload(n => n + 1)}>地図を再読込</button></div>}
      {doc && displayedLine && !doc.lines[displayedLine]?.points?.length && <p className="inline-note">この地図には {LINE_NAMES[displayedLine]} が保存されていません。</p>}
      {loc && tracking !== '追跡中' && <p className="small-note">{expired ? '新しい状態の受信を待っています。' : loc.reason}</p>}</section>
    <section className="content-card parameter-card"><div className="card-heading"><h3>パラメータ調整</h3><Icon name="settings" size={18}/></div><div className="parameter-body"><Field label="対象ノード"><select value={node} disabled={busy} onChange={e => { setNode(e.target.value); setParameters([]); setParameterInstance(''); }}><option value="">ノードを選択</option>{node && !parameterNodes.includes(node) && <option value={node} disabled>{node}</option>}{parameterNodes.map(name => <option key={name} value={name}>{name}</option>)}</select></Field><button className="button full" disabled={!node || busy || !enabled || !status?.connected || !status.parameter_nodes?.includes(node)} onClick={() => void loadParameters()}><Icon name="refresh" size={15}/>現在値を取得</button>{!parameters.length && <p className="small-note">変更を許可されたパラメータだけを操作できます。値は明示的に適用します。</p>}<div className="parameter-list">{parameters.map(parameter => <div className="parameter-item" key={parameter.name}><div><strong>{parameter.name}</strong>{(parameter.read_only || !parameter.allowed) && <Tag>{parameter.read_only ? '読取専用' : '変更対象外'}</Tag>}</div>{parameter.description && <p>{parameter.description}</p>}<div className="parameter-input"><input aria-label={parameter.name} disabled={!allowApply || parameter.read_only || !parameter.allowed || busy} value={drafts[parameter.name] ?? ''} onChange={e => setDrafts({ ...drafts, [parameter.name]: e.target.value })}/><button className="button small" disabled={!allowApply || parameter.read_only || !parameter.allowed || busy || drafts[parameter.name] === (typeof parameter.value === 'string' ? parameter.value : JSON.stringify(parameter.value))} onClick={() => void applyParameter(parameter)}>適用</button></div></div>)}</div></div></section></div>
    {!gazebo && !observedMonitor?.autoActive && <LiveSpeed status={status} instanceId={instanceId}
      expired={speedExpired || expired || planExpired} enabled={enabled} canSave={enabled && !autoActive}/>}
    <section className="content-card">{velocityPlot}</section>
    </>}
    {editingLine && snapshot && baseReference && !gazebo && <LiveLineEditor
      key={snapshot.session + snapshot.revision + snapshot.line} instance={lineInstance}
      snapshot={snapshot} reference={editedReference ?? baseReference} trail={trail} pose={trackingPose(status)}
      cap={status?.auto_drive?.current?.max_speed_mps}
      verified={synced && !!lineInstance && !!loc && !!reference && !mapIssue(loc,reference) && !!planFrame && !!current}
      onChange={setSnapshot} onClose={() => setEditingLine(false)}/>}
    {tuningInstance && <DriveTuningDialog target={target} instanceId={tuningInstance} connected={liveInstance === tuningInstance}
      planLine={enabled ? route.plan?.line ?? null : null} onClose={() => setTuningInstance('')}/>}
    {presetInstance && <ParameterPresetsDialog target={target} instance={presetInstance} connected={presetBridge === presetInstance}
      nodes={presetNodes} onClose={() => setPresetInstance('')}/>}
  </div>;
}
