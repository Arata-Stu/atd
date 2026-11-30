import { useEffect, useState } from 'react';
import { api } from './api';
import { Field, Tag } from './workspace_ui';

type Calibration = {
  pico_serial: string;
  pulses: number;
  distance_m: number;
  rpm_pulses_per_meter: number;
};
type Measurement = {
  id: string;
  pico_serial: string;
  start_edges: number;
  end_edges: number | null;
  pulses: number | null;
};
type RpmCounter = { edges: number; rpm_seen: boolean | null; same_session: boolean | null };
type CalibrationState = {
  identity: { instance_id: string };
  saved: Calibration | null;
  measurement: Measurement | null;
  current?: RpmCounter | null;
  path: string;
};
const endpoint = 'vehicle/rpm-calibration';
const formatScale = (scale: number) => Number(scale.toPrecision(8)).toLocaleString('ja-JP', { maximumSignificantDigits: 8 });

export function RpmCalibrationPanel() {
  const [state, setState] = useState<CalibrationState | null>(null);
  const [current, setCurrent] = useState<RpmCounter | null>(null);
  const [distance, setDistance] = useState('');
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');
  const [notice, setNotice] = useState('');

  useEffect(() => {
    const request = new AbortController();
    api<CalibrationState>(endpoint, undefined, 'GET', request.signal).then(result => {
      if (request.signal.aborted) return;
      setState(result);
      setCurrent(result.current ?? null);
    }).catch(err => {
      if (!request.signal.aborted) setError(err.message);
    });
    return () => request.abort();
  }, []);

  const sample = state?.measurement;
  const measuring = !!sample && sample.end_edges === null;
  useEffect(() => {
    if (!measuring || busy) return;
    const request = new AbortController();
    let timer: ReturnType<typeof setTimeout>;
    async function poll() {
      try {
        const result = await api<CalibrationState>(endpoint, undefined, 'GET', request.signal);
        if (!request.signal.aborted) {
          const sameMeasurement = result.identity.instance_id === state?.identity.instance_id
            && result.measurement?.id === sample?.id;
          setCurrent(result.current && !sameMeasurement ? {...result.current, same_session: false} : result.current ?? null);
        }
      } catch {
        if (!request.signal.aborted) setCurrent(null);
      }
      if (!request.signal.aborted) timer = setTimeout(poll, 750);
    }
    timer = setTimeout(poll, 750);
    return () => { request.abort(); clearTimeout(timer); };
  }, [measuring, busy, sample?.id, state?.identity.instance_id]);
  useEffect(() => {
    if (!current || !measuring) return;
    const timer = setTimeout(() => setCurrent(null), 3000);
    return () => clearTimeout(timer);
  }, [current, measuring]);
  const pulses = sample?.pulses ?? null;
  const metres = Number(distance);
  const scale = pulses === null || metres <= 0 || !Number.isFinite(metres) ? null : pulses / metres;
  const valid = scale !== null && Number.isFinite(scale) && scale > 0;

  async function run(action: 'read' | 'start' | 'finish' | 'save') {
    setBusy(true);
    setError('');
    setNotice('');
    try {
      if (action === 'read') {
        const result = await api<CalibrationState>(endpoint);
        if (state?.measurement?.id !== result.measurement?.id) setDistance('');
        setState(result);
        setCurrent(result.current ?? null);
      } else if (state) {
        const result = await api<CalibrationState>(endpoint, {
          action, instance_id: state.identity.instance_id,
          ...(action === 'start' ? {} : { measurement_id: sample?.id }),
          ...(action === 'save' ? { distance_m: metres } : {}),
        });
        setState(result);
        setCurrent(result.current ?? null);
        if (action === 'start') setDistance('');
        if (action === 'save') setNotice('Jetson に保存しました。次回の localization / autonomous 起動時に読み込みます。');
      }
    } catch (err) {
      setError(err instanceof Error ? err.message : String(err));
    } finally {
      setBusy(false);
    }
  }

  return <section className="content-card">
    <div className="card-heading"><h3>RPM センサーの距離校正</h3><Tag>{state?.saved ? '校正値あり' : state ? '未校正' : '接続未確認'}</Tag></div>
    <div className="vehicle-form-body">
      <p className="small-note">出発前に開始カウントを取り、低速で直進します。走行中は Pico の累積カウントが増えることを確認します。停車後に終了カウントを取り、後輪軸が実際に進んだ距離を入力します。</p>
      {state?.saved && <p><strong>保存値 {formatScale(state.saved.rpm_pulses_per_meter)} パルス/m</strong> · Pico {state.saved.pico_serial}</p>}
      <div className="vehicle-status-grid rpm-count-grid">
        <div><span>開始カウント</span><strong>{sample?.start_edges ?? '—'}</strong></div>
        <div><span>{measuring ? 'Pico の累積カウント' : '最終確認時の累積カウント'}</span><strong>{current?.edges ?? '—'}</strong>
          {current?.rpm_seen === false && <small>今回の起動では RPM エッジ未検出</small>}
        </div>
        <div><span>終了カウント</span><strong>{sample?.end_edges ?? '—'}</strong></div>
        <div><span>増加パルス数</span><strong>{pulses ?? '—'}</strong></div>
      </div>
      {measuring && current?.same_session === false && <p className="small-note">Pico の接続が変わりました。開始カウントから取り直してください。</p>}
      <div className="button-row wrapping">
        <button className="button" disabled={!state || busy} onClick={() => void run('start')}>{sample ? '開始カウントを取り直す' : '開始カウントを取得'}</button>
        <button className="button" disabled={!sample || sample.end_edges !== null || busy} onClick={() => void run('finish')}>終了カウントを取得</button>
        <button className="button" disabled={busy} onClick={() => void run('read')}>Jetsonから再取得</button>
      </div>
      <Field label="実測距離 (m)">
        <input type="number" min="0" step="any" value={distance} disabled={pulses === null || busy}
          onChange={event => setDistance(event.target.value)} />
      </Field>
      <div className="button-row wrapping">
        <output aria-live="polite">{valid ? formatScale(scale) + ' パルス/m' : '— パルス/m'}</output>
        <button className="button primary" disabled={!valid || busy} onClick={() => void run('save')}>RPM校正値を保存</button>
      </div>
      {error && <p className="inline-note" role="alert">{error}</p>}
      {notice && <p className="small-note" role="status">{notice}</p>}
    </div>
  </section>;
}
