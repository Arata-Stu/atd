import { useMemo, useState } from 'react';
import { api } from './api';
import { MapCanvas } from './MapCanvas';
import { SpeedLegend } from './SpeedLegend';
import { speedScale } from './raceline_speed';
import { NumberInput } from './NumberInput';
import { Modal, Field } from './ui';
import { restoredSettings } from './map_workflow';
import { LINE_NAMES, LINE_CHOICES } from './planning_view';
import type { MapReference } from './localization_view';
import type { EditTarget, Line, LineKind, MapDocument, Point } from './types';
import './live_line.css';

export interface LineSnapshot {
  history_issue?: string; session: string; revision: string; line: LineKind; kind: LineKind | null;
  overlay: {lines: Record<string, Line>} | null; can_rollback: boolean;
}
interface Section {start: number; end: number; speed: number}
interface Props {
  reference: MapReference; instance: string; snapshot: LineSnapshot; verified: boolean;
  pose: {x: number; y: number; yaw: number} | null; trail: Point[]; cap?: number;
  onChange: (value: LineSnapshot) => void; onClose: () => void;
}
const limits = {max_speed: '上限 m/s', lateral_accel: '横加速度 m/s²', accel: '加速 m/s²', decel: '減速 m/s²'};

function editableDocument(doc: MapDocument, kind: LineKind) {
  const edits = doc.lines[kind]?.edits as Partial<Pick<MapDocument,'custom'|'left'|'right'>> | undefined;
  return {...doc, ...edits};
}

export function LiveLineEditor({reference, instance, snapshot, verified, pose, trail, cap, onChange, onClose}: Props) {
  const doc = reference.document;
  const [kind, setKind] = useState(snapshot.line);
  const [settings, setSettings] = useState(() => restoredSettings(doc, kind));
  const [draft, setDraft] = useState(() => editableDocument(doc, snapshot.line));
  const [speedOnly, setSpeedOnly] = useState(true);
  const [side, setSide] = useState<EditTarget>('left');
  const [sections, setSections] = useState<Section[]>(() => (doc.lines[kind]?.sections as Section[]) ?? []);
  const [preview, setPreview] = useState<{token:string; candidate:Line} | null>(null);
  const [notice, setNotice] = useState('');
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');
  const target = kind === 'custom' ? 'custom' : side;
  const edit = !speedOnly && kind !== 'raceline' && !busy;
  const candidate = preview?.candidate;
  const speeds = candidate?.speeds;
  const active = doc.lines[snapshot.line];
  const canvasDoc = useMemo(() => ({...draft,lines:candidate ? {[kind]:candidate} : {}}), [draft,candidate,kind]);
  function invalidate() { setPreview(null); setError(''); setNotice(''); }
  async function run(action: 'preview'|'apply'|'rollback'|'read') {
    setBusy(true); setError(''); setNotice('');
    const base = {action, instance_id:instance, session:snapshot.session, expected:snapshot.revision,
      previous_line:snapshot.line, map_id:doc.id, map_sha256:reference.map_sha256, hdmap_sha256:reference.hdmap_sha256};
    try {
      if (action === 'preview') {
        setPreview(null);
        setPreview(await api('live/line', {...base, kind, settings, sections, speed_only:speedOnly,
          left:draft.left, right:draft.right, custom:draft.custom}));
      } else {
        const result = await api<LineSnapshot>('live/line', {...base, token:preview?.token});
        onChange(result); setPreview(null);
        setNotice(action === 'read' ? 'Jetson の設定を再取得しました。' : 'Jetson の設定を読み戻しました。');
      }
    } catch (e) { setError((e as Error).message); }
    finally { setBusy(false); }
  }
  return <Modal title="走行ライン編集" subtitle={doc.id + ' · 起動地図は変更しません。再起動で保存版に戻ります。'} onClose={() => !busy && onClose()}>
    <p className="small-note" role="status">{snapshot.history_issue ||
      (snapshot.revision ? 'Notebook に保存済み · 地図の「実験履歴」で比較・採用できます。' :
        '走行への反映時に Notebook の実験履歴へ自動保存します。')}</p>
    <div className="live-line-grid">
      <div>
        <div className="button-row"><strong>{LINE_NAMES[snapshot.line]}</strong>
          <span>{snapshot.revision ? '版 ' + snapshot.revision.slice(0,8) : '起動時の地図'}</span>
          <span>{verified ? '計画と一致' : '計画の確認待ち'}</span>
          {cap != null && <span>走行上限 {cap} m/s</span>}</div>
        <div className="map-canvas-stage">
          <MapCanvas doc={canvasDoc} speedLine={kind} target={target}
            visible={{custom:edit && target === 'custom'}} mode={edit ? 'add' : 'pan'} autoFit
            mappingTrajectory={active?.points} pose={pose} trail={trail}
            onChange={edit ? (key,points) => { invalidate(); setDraft({...draft,[key]:points}); } : undefined}/>
        </div>
        <p>茶色の破線は現在のライン、緑の軌跡は実走履歴です。候補は生成後に重ねて表示します。</p>
        {edit && <p>点をドラッグして移動、クリックで末尾に追加、選択後 Delete で削除します。</p>}
        {speeds && <div className="button-row"><strong>候補　{speeds.length} 点</strong>
          <SpeedLegend label={LINE_NAMES[kind]} scale={speedScale(speeds,speeds.length)}/></div>}
        {speeds && cap != null && Math.max(...speeds) > cap && <p>走行時は速度上限 {cap} m/s が優先されます。</p>}
        {snapshot.kind && snapshot.kind !== kind && <p className="line-error">反映すると {LINE_NAMES[snapshot.kind]} の一時編集は保存版に戻ります。</p>}
        <p role="status" className={error ? 'line-error' : ''}>{busy ? '処理中…' : error || notice}</p>
      </div>
      <fieldset disabled={busy}>
        <Field label="編集するライン"><select value={kind} onChange={e => {
          const next = e.target.value as LineKind;
          invalidate(); setKind(next); setSettings(restoredSettings(doc,next)); setDraft(editableDocument(doc,next));
          setSpeedOnly(!!doc.lines[next]); setSections((doc.lines[next]?.sections as Section[]) ?? []);
        }}>{LINE_CHOICES.map(k => <option key={k} value={k}>{LINE_NAMES[k]}</option>)}</select></Field>
        <Field label="変更内容"><select value={speedOnly ? 'speed':'shape'} onChange={e => {
          invalidate(); setSpeedOnly(e.target.value === 'speed'); setSections([]);
        }}><option value="speed" disabled={!doc.lines[kind]}>形状を維持して速度を再計算</option>
          <option value="shape">形状と速度を再生成</option></select></Field>
        {!speedOnly && kind === 'centerline' && <Field label="編集する境界"><select value={side}
          onChange={e => setSide(e.target.value as EditTarget)}><option value="left">左</option><option value="right">右</option></select></Field>}
        {!speedOnly && kind === 'raceline' && <Field label="保存済み Centerline から最適化"><select value={settings.optimizer}
          onChange={e => {invalidate(); setSettings({...settings,optimizer:e.target.value as typeof settings.optimizer});}}>
          <option value="mincurv">最小曲率</option><option value="mincurv_iqp">反復最小曲率</option></select></Field>}
        {!speedOnly && kind === 'custom' && <button className="button" disabled={!active} onClick={() => {
          invalidate(); setDraft({...draft,custom:active.points});
        }}>現在のラインを編集点にコピー</button>}
        <div className="field-grid">{(Object.keys(limits) as (keyof typeof limits)[]).map(k =>
          <Field key={k} label={limits[k]}><NumberInput value={settings[k]} min={.1} step={.1}
            readOnly={kind === 'raceline' && k in (doc.raceline_calibration?.limits ?? {})}
            onValueChange={n => {invalidate();setSettings({...settings,[k]:n});}}/></Field>)}</div>
        <button className="button" onClick={() => { invalidate(); setSections([...sections,{start:0,end:1,speed:1}]); }}>＋ 区間上限</button>
        {sections.length > 0 && <p>始点からの距離　開始 m / 終了 m / 上限 m/s</p>}
        {sections.map((section,i) => <div className="line-section" key={i}>
          {(['start','end','speed'] as const).map(k => <NumberInput key={k} aria-label={k} value={section[k]} step={.1}
            onValueChange={n => {invalidate();setSections(sections.map((s,j) => i===j ? {...s,[k]:n} : s));}}/>)}
          <button className="button" aria-label="区間を削除" onClick={() => {invalidate();setSections(sections.filter((_,j)=>j!==i));}}>×</button>
        </div>)}
        <button className="button full" onClick={() => run('preview')}>候補を生成</button>
      </fieldset>
    </div>
    <footer className="modal-actions button-row">
      <button className="button" disabled={busy} onClick={() => run('read')}>再取得</button>
      <button className="button" disabled={busy || !verified || !snapshot.can_rollback} onClick={() => run('rollback')}>直前の版に戻す</button>
      <button className="button primary" disabled={busy || !verified || !preview} onClick={() => run('apply')}>{LINE_NAMES[kind]} を走行に反映</button>
    </footer>
  </Modal>;
}
