import type { JetsonOverviewSample } from './JetsonOverview';
import type { AutoObservation } from './auto_drive_view';
import type { LiveControl } from './control_view';
import type { LivePlan } from './planning_view';
import type { LiveSpeed } from './speed_view';
import type { LineKind } from './types';
export type { Cloud, MapDocument, Parameter } from './types';
export interface LiveVelocity {
  linear_mps: number; angular_rps: number; frame: string; stamp: unknown; age_s?: number; stale: boolean;
}
export interface LiveStatus {
  history_issue?: string;
  connected: boolean; identity?: { hostname?: string; instance_id?: string; environment?: string }; message?: string;
  pose?: { x: number; y: number; z: number; yaw: number; frame: string; stamp: unknown; age_s?: number; stale: boolean } | null;
  velocity?: LiveVelocity | null;
  rpm_imu_velocity?: (LiveVelocity & {stream_id: string; remaining_s: number}) | null;
  localization?: Localization | null; planning?: LivePlan | null; control?: LiveControl | null; speed_control?: LiveSpeed | null;
  auto_drive?: AutoObservation | null;
  ftg?: {available: boolean; current: FtgSample | null; loss?: FtgEvent | null;
    drive_available?: boolean; drive?: {message: string; remaining_s: number; stop_s: number;
      stop_reason: string; decision: FtgEvent | null; decision_missing?: boolean} | null} | null;
  realsense?: RealSenseStatus | null;
  jetson_overview?: JetsonOverviewSample | null;
  gazebo?: {
    now_s: number; current: GazeboDriveSample | null; history: GazeboDriveSample[];
    ground_truth?: GazeboGroundTruth | null; pause_supported?: boolean;
    vehicle_hold?: {held: boolean; speed_mps: number; stamp_s: number; remaining_s: number} | null;
  };
  topics?: unknown[]; parameter_nodes?: string[]; availability?: unknown;
}

export type FtgLimit = 'obstacle' | 'missing' | 'outside' | 'occluded' | 'horizon';
export type FtgHole = 'edge'|'empty'|'adjacent'|'sparse'|'range'|'spread'|'inconsistent'|'coverage'|'gap';
export interface FtgDepthFilter {
  missing_probes?: [arc:number, cause:FtgHole, upper:0|1, u:number, v:number, first:number, second:number][];
  vertical?: {eye_m?:number; half_height_m?:number; bands:number; supported:number; near:number; sparse:number; gaps:number; valid:number; samples:number};
  missing:number; recovered:number; foreground:number; valid3:number; valid5:number;
  floor_removed:number; floor_added:number;
  floor?: {height_m:number; delta_m:number; forward:number; left:number; rms_m:number; support:number};
}
export interface FtgDiagnostics {
  depth_filter?: FtgDepthFilter;
  issue: string; required_m: number; passed: number; total?: number;
  rejected: (['horizon'] | [Exclude<FtgLimit, 'horizon'>, number, number, number])[];
}
export interface FtgEvent {
  state: 'waiting_input' | 'blocked'; stamp_s: number; clearance_m: number; diagnostics: FtgDiagnostics;
}
export interface FtgSample {
  tuning?: number[];
  body?: [width:number, front:number, rear:number];
  gap?: [x:number, right:number, left:number];
  comparison?: {tuning:number[]; passed:number; speed:number; clearance:number; trajectory:[number,number][]};
  depth_enabled?: boolean;
  depth?: import('./ftg_depth').DepthFrame | null;
  diagnostics?: FtgDiagnostics | null;
  frame: string; stamp_s: number; remaining_s: number;
  state: 'waiting_input' | 'blocked' | 'tracking_gap';
  input_speed_mps: number; target_speed_mps: number; steering_rad: number; clearance_m: number;
  grid: {rows: number; columns: number; cell_m: number; x_min_m: number; y_min_m: number};
  occupied: number[]; trajectory: [number, number][]; center_target: [number, number] | null;
}

type EmitterCounts = Record<'on'|'off'|'unknown'|'mismatch'|'incomplete'|'gaps'|'late'|'checks'|'repeats'|'stereo'|'depth'|
  'missing_id'|'unknown_left'|'unknown_right'|'unknown_depth', number>;
export interface EmitterReport {
  history: string; last: number | null; counts: EmitterCounts;
  window: null | (EmitterCounts & {stereo_hz: number; depth_hz: number;
    on_ir: number | null; off_ir: number | null; on_valid: number | null; off_valid: number | null});
}
export interface RealSenseStatus {
  remaining_s: number;
  streams: {
    stream: string; level: number; expected_hz: number; received_hz: number | null;
    device_counter_frames: number; missing_counter_slots: number;
    device_timestamp_frames: number; device_timestamp_gaps: number;
    gpu_pointer_checks: number | null; gpu_mapped_frames: number | null;
    emitter?: EmitterReport | null;
  }[];
}

export interface GazeboGroundTruth {
  frame: string; stamp_s: number; remaining_s: number; x: number; y: number; yaw: number;
  map_id: string; map_sha256: string; hdmap_sha256: string;
  footprint: {vehicle_length: number; vehicle_width: number; rear_axle_to_rear: number; margin: number};
}

export interface GazeboDriveSample {
  stamp_s: number; state: 'waiting' | 'waiting_observation' | 'driving' | 'paused' | 'stopped';
  reason: string; map_id: string; line: LineKind;
  target_mps: number | null; estimated_mps: number | null;
  planned_mps?: number;
  steering_rad: number | null; throttle: number | null;
}

export type TrackingState = 'waiting_hint' | 'localizing' | 'tracking' | 'lost' | 'stale';
export interface Localization {
  trail?: [number, number, number][];
  map_id: string; map_sha256: string; hdmap_sha256: string; session_id: string; epoch: number;
  state: TrackingState; reason: string; stamp: number; stale: boolean; age_s: number; remaining_s: number;
}
