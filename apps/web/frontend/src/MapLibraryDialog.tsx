import { useState } from 'react';
import { Field, Modal } from './workspace_ui';

export type MapScope = 'hdmap' | 'map';
export interface GazeboMapEntry { id: string; gazebo_manifest_sha256: string }

interface Props {
  doc: { id: string; revision?: number };
  action: 'duplicate' | 'delete';
  busy: boolean;
  onClose: () => void;
  onSubmit: (scope: MapScope, destination: string) => void;
}

export default function MapLibraryDialog({ doc, action, busy, onClose, onSubmit }: Props) {
  const duplicate = action === 'duplicate';
  const hasHdmap = doc.revision !== undefined;
  const [scope, setScope] = useState<MapScope>('map');
  const [destination, setDestination] = useState(doc.id.slice(0, 91) + '-copy');
  const subtitle = `対象地図　${doc.id}（${hasHdmap ? 'rev ' + doc.revision : 'Gazebo 保存地図'}）`;
  const cancel = <button type="button" className="button" disabled={busy} onClick={onClose}>キャンセル</button>;
  if (!duplicate) return <Modal title="地図の削除" subtitle={subtitle} onClose={() => !busy && onClose()}>
    <p className="inline-note">{hasHdmap
      ? '地図全体には cuVSLAM・VGL 地図、点群、HDMap、書き出し履歴が含まれます。'
      : 'Notebook に保存された Gazebo の cuVSLAM 地図と mapping.json を含むフォルダー全体を削除します。'}</p>
    {hasHdmap && <p className="inline-note">HDMap 編集内容を削除すると、境界・Custom 点・生成ライン・採用した校正制限・書き出し履歴が消去されます。地図と背景点群は引き続き使えます。</p>}
    <div className="modal-actions button-row" style={{flexWrap: 'wrap'}}>
      {cancel}
      {hasHdmap && <button type="button" className="button danger" disabled={busy} onClick={() => onSubmit('hdmap', '')}>HDMap 編集内容を削除</button>}
      <button type="button" className="button danger" disabled={busy} onClick={() => onSubmit('map', '')}>地図全体を削除</button>
    </div>
  </Modal>;

  const target = scope === 'map' ? '地図全体' : 'HDMap編集内容';
  const description = scope === 'map' ? '地図フォルダー内の全資産を新しいIDにコピーします。' : '境界・走行ライン・校正制限と表示用点群を、新しい手動編集用HDMapにコピーします。';
  return <Modal title="地図を複製" subtitle={subtitle} onClose={() => !busy && onClose()}>
    <form onSubmit={e => { e.preventDefault(); onSubmit(scope, destination); }}>
      {hasHdmap && <Field label="複製する範囲"><select value={scope} onChange={e => setScope(e.target.value as MapScope)} disabled={busy}>
        <option value="hdmap">HDMap編集内容</option><option value="map">地図全体</option>
      </select></Field>}
      <p className="inline-note">{hasHdmap ? description : 'Notebook に保存された Gazebo の cuVSLAM 地図と mapping.json を含むフォルダー全体を複製します。'}</p>
      <Field label="複製先の地図ID" hint="新しいIDを指定してください。"><input required maxLength={96} pattern="[A-Za-z0-9][A-Za-z0-9_.\-]*" value={destination} disabled={busy} onChange={e => setDestination(e.target.value)}/></Field>
      <div className="modal-actions">
        {cancel}
        <button className="button primary" disabled={busy || !destination || destination === doc.id}>{target}を複製</button>
      </div>
    </form>
  </Modal>;
}
