import { useEffect, useState } from 'react';
import { api, bytes } from './api';
import type { Summary } from './gyro_session';
import type { Bag } from './types';
import { Field, Icon, Modal } from './ui';

type Request = {
  bag: string; id: string; extract_landmarks: boolean;
  gyro_z?: { calibration_id: string } | { stationary_start: true };
};
type Props = { bags: Bag[]; busy: boolean; onClose: () => void; onStart: (request: Request) => void };
const defaults = {
  left_image: '/camera/camera/infra1/image_rect_raw', right_image: '/camera/camera/infra2/image_rect_raw',
  left_info: '/camera/camera/infra1/camera_info', right_info: '/camera/camera/infra2/camera_info',
  base_frame: 'base_link', left_frame: 'camera_infra1_optical_frame', right_frame: 'camera_infra2_optical_frame',
};

function description(item: Summary) {
  const source = item.source === 'Live' ? 'Live' : 'rosbag';
  const when = new Date(Number(item.start_ns) / 1e6).toLocaleString('ja-JP', {hour12: false});
  const temp = item.stats.asic_c == null ? '温度なし' : item.stats.asic_c.toFixed(1) + ' °C';
  return [source, when, temp, item.stats.mean[2].toFixed(7) + ' rad/s'].join(' · ');
}

export function MapBuildModal({ bags, busy, onClose, onStart }: Props) {
  const [bag, setBag] = useState(''), [id, setId] = useState('');
  const [inputs, setInputs] = useState(defaults);
  const [extract, setExtract] = useState(true), [gyro, setGyro] = useState(true);
  const [stationary, setStationary] = useState(false), [key, setKey] = useState('');
  const [candidates, setCandidates] = useState<Summary[]>([]);
  const [issue, setIssue] = useState('');
  useEffect(() => {
    const controller = new AbortController();
    api<Summary[]>('camera-calibration/gyro/results', undefined, 'GET', controller.signal)
      .then(setCandidates).catch(e => { if (!controller.signal.aborted) setIssue(e.message); });
    return () => controller.abort();
  }, []);
  const calibration = candidates.find(item => item.id === key);
  const ready = !busy && !!bag && !!id && (!gyro || (key ? !!calibration : stationary));
  return <Modal title="rosbag から地図を作成" subtitle="ステレオ画像から平面拘束付きの cuVSLAM 地図を作成します。" onClose={onClose}>
    <form onSubmit={e => {
      e.preventDefault();
      if (!ready) return;
      const request = { bag, id, extract_landmarks: extract };
      onStart(gyro ? { ...request, gyro_z: key ? { calibration_id: key } : { stationary_start: true } }
        : { ...request, ...inputs });
    }}>
      <Field label="記録データ">
        <select required value={bag} onChange={e => {
          setBag(e.target.value); setStationary(false); setKey('');
        }}>
          <option value="">rosbagを選択</option>
          {bags.map(item => <option key={item.id} value={item.id}>{item.id} · {bytes(item.bytes)}</option>)}
        </select>
      </Field>
      <Field label="新しい地図ID">
        <input required maxLength={96} pattern="[A-Za-z0-9][A-Za-z0-9_.\-]*" value={id}
          onChange={e => setId(e.target.value)} placeholder="practice_course"/>
      </Field>
      <Field label="姿勢推定" hint={gyro ? 'D455 標準の左右 IR と車体 Z 軸の角速度を使用します。' : 'NVIDIA 標準のオフライン地図作成を使用します。'}>
        <select value={gyro ? 'gyro_z' : 'visual'} onChange={e => {
          setGyro(e.target.value === 'gyro_z'); setStationary(false);
        }}>
          <option value="gyro_z">6DoF ＋ Gyro Z</option>
          <option value="visual">6DoF 画像のみ</option>
        </select>
      </Field>
      {gyro ? <>
        <Field label="ジャイロのバイアス補正" hint={calibration
          ? [calibration.source, calibration.serial ? 'S/N ' + calibration.serial : '個体番号なし'].join(' · ')
          : '走行中から始まる記録では「カメラ校正 → ジャイロ」で保存した校正値を選んでください。'}>
          <select value={key} onChange={e => { setKey(e.target.value); setStationary(false); }}>
            <option value="">この記録の冒頭1秒から推定</option>
            {candidates.map(item => <option key={item.id} value={item.id}>{description(item)}</option>)}
          </select>
        </Field>
        {issue && <p className="inline-note">保存済みの校正を取得できません。{issue}</p>}
        {!key && <label className="check-row"><input type="checkbox" disabled={!bag} checked={stationary}
          onChange={e => setStationary(e.target.checked)}/>記録の冒頭1秒は車体が静止していました</label>}
      </> : <details>
        <summary>画像トピック・frameの詳細</summary>
        <div className="field-grid">{Object.entries(inputs).map(([name, value]) =>
          <Field key={name} label={name}><input value={value}
            onChange={e => setInputs({ ...inputs, [name]: e.target.value })}/></Field>)}</div>
      </details>}
      <label className="check-row"><input type="checkbox" checked={extract}
        onChange={e => setExtract(e.target.checked)}/>編集用の特徴点も抽出する（再生は1回）</label>
      {!bags.length && <p className="inline-note">bagがありません。「データ転送」からJetsonの記録を受信してください。</p>}
      <div className="modal-actions"><button className="button primary" disabled={!ready}>
        <Icon name="play" size={16}/>cuVSLAM地図作成を開始</button></div>
    </form>
  </Modal>;
}
