import assert from 'node:assert/strict';
import test from 'node:test';
import { captureCloudNotes, completionUpdate, depthOptions, editingIssue, generationIssue, preparationJobs, restoredSettings } from '../src/map_workflow.ts';

const blank = { id: 'course', title: 'course', revision: 2, frame: 'map', closed: true, left: [], right: [], custom: [], lines: {}, source: {} };
const cloud = { points: [[0, 0, 0]], frame: 'map', source_count: 1, truncated: false };
test('preparation marks only the selected map’s stage while sharing the offline mapping lock', () => {
  const vgl = { id: 'vgl', action: 'vgl', status: 'running', resources: ['map:course', 'offline-mapping'] };
  assert.deepEqual(preparationJobs([vgl], 'course'), { offlineJob: vgl, stageJob: vgl });
  for (const mapId of ['other', null]) {
    assert.deepEqual(preparationJobs([vgl], mapId), { offlineJob: vgl, stageJob: undefined });
  }
  const calibration = { ...vgl, action: 'calibration' };
  assert.deepEqual(preparationJobs([calibration], 'course'), { offlineJob: calibration, stageJob: undefined });
  const build = { ...vgl, action: 'map_build', status: 'starting' };
  assert.deepEqual(preparationJobs([build], null), { offlineJob: build, stageJob: build });
});
test('an orphaned process still blocks preparation and a failed or finished job releases the lock', () => {
  const job = { id: 'capture', action: 'capture', status: 'orphaned', resources: ['map:course', 'offline-mapping'] };
  const oldJobs = ['failed', 'interrupted', 'cancelled', 'succeeded'].map(status => ({ ...job, status }));
  assert.deepEqual(preparationJobs(oldJobs, 'course'), { offlineJob: undefined, stageJob: undefined });
  assert.deepEqual(preparationJobs([...oldJobs, job], 'course'), { offlineJob: job, stageJob: job });
});
test('NVIDIA pointcloud is required while a manual HDMap remains editable', () => {
  assert.equal(editingIssue(blank, null), '');
  assert.match(editingIssue({ ...blank, source: { kind: 'nvidia_offline', pointcloud_status: 'pending' } }, null), /点群/);
  assert.equal(editingIssue({ ...blank, source: { kind: 'nvidia_offline', pointcloud_status: 'ready' } }, cloud), '');
  assert.match(editingIssue({ ...blank, source: { kind: 'nvidia_offline', pointcloud_status: 'ready' } }, { ...cloud, frame: 'odom' }), /確認できません/);
});
test('Race cannot silently fall back without a saved region centerline', () => {
  assert.match(generationIssue(blank, 'raceline', null), /Centerline/);
  assert.match(generationIssue({ ...blank, closed: false }, 'centerline', null), /閉路/);
  assert.equal(generationIssue({ ...blank, closed: false }, 'custom', null), '');
  assert.match(generationIssue({ ...blank, lines: { centerline: { points: [[0, 0], [1, 1], [0, 1]], method: 'paired' } } }, 'raceline', null), /領域方式/);
  assert.equal(generationIssue({ ...blank, lines: { centerline: { points: [[0, 0], [1, 1], [0, 1]], method: 'region_equal_distance_v1' } } }, 'raceline', null), '');
});
test('Completion refreshes the selected map but preserves unsaved editing', () => {
  const job = { id: 'capture', status: 'succeeded', result: { map: 'course' } };
  assert.deepEqual(completionUpdate(job, 'running', undefined, 'course', false), { mapId: 'course', action: 'refresh' });
  assert.deepEqual(completionUpdate(job, 'running', undefined, 'course', true), { mapId: 'course', action: 'defer' });
  assert.equal(completionUpdate(job, undefined, undefined, 'course', false), null);
});
test('A fast job is opened only while its original selection is unchanged', () => {
  const job = { id: 'build', status: 'succeeded' };
  const tracked = { mapId: 'new-course', selectionId: 'course' };
  assert.deepEqual(completionUpdate(job, undefined, tracked, 'course', false), { mapId: 'new-course', action: 'open' });
  assert.deepEqual(completionUpdate(job, undefined, tracked, 'other', false), { mapId: 'new-course', action: 'catalog' });
  assert.deepEqual(completionUpdate(job, undefined, tracked, 'course', true), { mapId: 'new-course', action: 'catalog' });
  assert.deepEqual(completionUpdate(job, undefined, { ...tracked, catalogOnly: true }, 'course', false),
    { mapId: 'new-course', action: 'catalog' });
});
test('Restored settings retain the two allowed optimizers and fixed region method', () => {
  assert.equal(restoredSettings({ ...blank, lines: { raceline: { points: [], settings: { optimizer: 'local', centerline_method: 'paired' } } } }, 'raceline').optimizer, 'mincurv');
  assert.equal(restoredSettings({ ...blank, lines: { raceline: { points: [], settings: { optimizer: 'mincurv_iqp' } } } }, 'raceline').optimizer, 'mincurv_iqp');
  assert.equal(restoredSettings(blank, 'centerline').centerline_method, 'region');
});
test('only Raceline restores adopted fields, including before its first generation', () => {
  const selection = { run_id: 'drive', limits: { curvature_limit: .81, accel: .56 } };
  const map = { ...blank, raceline_calibration: selection, lines: {
    raceline: { settings: { accel: 1.5, decel: .4, optimizer: 'mincurv_iqp' } },
    centerline: { settings: { accel: .7 } },
  } };
  assert.equal(restoredSettings(map, 'raceline').curvature_limit, .81);
  assert.equal(restoredSettings(map, 'raceline').accel, .56);
  assert.equal(restoredSettings(map, 'raceline').decel, .4);
  assert.equal(restoredSettings(map, 'raceline').optimizer, 'mincurv_iqp');
  assert.equal(restoredSettings({ ...map, lines: {} }, 'raceline').accel, .56);
  assert.equal(restoredSettings(map, 'centerline').accel, .7);
  assert.equal(restoredSettings(map, 'custom').accel, restoredSettings(blank, 'custom').accel);
});
test('Visualization pointcloud reports its scope and only a valid out-of-tolerance tail age', () => {
  const notes = captureCloudNotes({ point_scope: 'last_nonempty_visualization_cloud_not_guaranteed_full_map', cloud_within_tail_tolerance: false, cloud_tail_age_s: 2.346 });
  assert.equal(notes.scope, '可視化点群（全地図の網羅性は未確認）');
  assert.equal(notes.tail, '入力末尾より2.35秒前の点群');
  assert.equal(captureCloudNotes({ cloud_within_tail_tolerance: true, cloud_tail_age_s: 2.346 }).tail, null);
  for (const value of [undefined, null, [], {}, { cloud_within_tail_tolerance: false, cloud_tail_age_s: '2.34' }, { cloud_within_tail_tolerance: false, cloud_tail_age_s: Infinity }, { cloud_within_tail_tolerance: false, cloud_tail_age_s: -1 }]) assert.equal(captureCloudNotes(value).tail, null);
});

test('direct landmarks work independently of VGL and never imply replay verification', () => {
  const job = { action: 'landmarks', status: 'running', resources: ['map:course', 'offline-mapping'] };
  assert.equal(preparationJobs([job], 'course').stageJob, job);
  assert.equal(preparationJobs([job], 'other').stageJob, undefined);
  const provenance = { method: 'map_extractor', localized_in_existing_map: false };
  assert.match(captureCloudNotes(provenance).scope, /再ローカライズは行っていません/);
  assert.equal(captureCloudNotes(provenance).tail, null);
  const doc = { ...blank, source: { kind: 'nvidia_offline', pointcloud_status: 'ready', pointcloud_method: 'map_extractor' } };
  assert.equal(editingIssue(doc, { ...cloud, provenance }), '');
  assert.notEqual(editingIssue(doc, null), '');
});

test('D455 creation and downloads use the same selection, independent of FoundationStereo', () => {
  for (const selection of ['cuvslam', 'motion_10cm_5deg', 'motion_5cm_2deg', 'all']) {
    assert.deepEqual(depthOptions('realsense', selection), {depth_source: 'realsense', depth_selection: selection});
    assert.deepEqual(depthOptions('foundationstereo', selection), {depth_source: 'foundationstereo'});
  }
});
