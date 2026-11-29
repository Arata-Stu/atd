"""Call the native ROS collector and assemble the offline snapshot artifact."""
import json
import os
from pathlib import Path
import subprocess
import time
from types import SimpleNamespace

from .capture_state import LocalizationGate, validate_final_samples
from .frames import FinalFrames


class CaptureCollector:
    def __init__(self, hint_topic):
        from ament_index_python.packages import get_package_prefix

        executable = Path(get_package_prefix('atd_mapping')) / 'lib/atd_mapping/capture_collector'
        self.process = subprocess.Popen(
            [str(executable), '--ros-args', '-p', f'hint_topic:={hint_topic}'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
            env={**os.environ, 'RCUTILS_LOGGING_USE_STDOUT': '0'})

    def request(self, op, **values):
        try:
            self.process.stdin.write(json.dumps(dict(op=op, **values)) + '\n')
            self.process.stdin.flush()
            answer = self.process.stdout.readline()
        except BrokenPipeError as error:
            raise ValueError('C++ capture collector が終了しました') from error
        if not answer:
            raise ValueError(f'C++ capture collector から応答がありません（終了コード {self.process.poll()}）')
        reply = json.loads(answer)
        if 'error' in reply:
            raise ValueError(reply['error'])
        return reply['value']

    def spin_once(self, timeout_sec):
        self.request('spin', timeout_ms=round(timeout_sec * 1000))

    def get_node_names(self):
        return self.request('nodes')

    def count_subscribers(self, topic):
        return self.request('subscribers', topic=topic)

    def get_publishers_info_by_topic(self, topic):
        return [SimpleNamespace(**publisher) for publisher in self.request('publishers', topic=topic)]

    def service_is_ready(self):
        return self.request('service_ready')

    def pin_tf_source(self, gid):
        self.request('pin_tf', gid=gid)

    @property
    def last_update(self):
        return time.monotonic() - self.request('summary')['quiet_s']

    def check_final_inputs(self, expected, tolerance, hint_required):
        return self.validate(self.request('summary'), expected, tolerance, hint_required)

    @staticmethod
    def validate(state, expected, tolerance, hint_required):
        gate = LocalizationGate()
        gate.stamp = state['diagnostic_stamp']
        gate.since = state['since']
        gate.localized = gate.since is not None
        gate.last_success_stamp = state['last_success']
        gate.map_status, gate.vo_status = state['map_status'], state['vo_status']
        return validate_final_samples(
            gate, expected, tolerance, state['cloud_stamp'], state['path_stamp'], state['tf_stamp'],
            hint_required=hint_required, hint_stamp=state['hint']['stamp_ns'] if state['hint'] else None)

    def final_snapshot(self, expected, tolerance, provenance):
        state = self.request('summary')
        hint_required = provenance.get('initial_localization') == 'vgl_pose_hint'
        tail = self.validate(state, expected, tolerance, hint_required)
        if hint_required:
            provenance['vgl_pose_hint'] = state['hint']
        sample = self.request('snapshot')
        frames = FinalFrames()
        frames.transforms = sample['frames']
        raw, raw_path = sample['raw_points'], sample['raw_path']
        cloud_frame, path_frame = sample['cloud_frame'], sample['path_frame']
        points, tf = frames.convert(raw, cloud_frame)
        trajectory, path_tf = frames.convert(raw_path, path_frame)
        cloud_age_s = tail['cloud_tail_age_s']
        if state['cloud_stamp'] < expected - tolerance:
            print(f'点群の更新時刻は入力末尾より{cloud_age_s:.3f}秒前です。'
                  '最終localize成功区間の最新非空点群を採用します（全地図の網羅性は未保証）', flush=True)
        provenance.update(
            localized_in_existing_map=True, localized_since_ns=str(state['since']),
            final_diagnostic_stamp_ns=str(state['diagnostic_stamp']), expected_final_image_stamp_ns=str(expected),
            cloud_tail_age_s=cloud_age_s, cloud_within_tail_tolerance=tail['cloud_within_tail_tolerance'],
            point_scope='last_nonempty_visualization_cloud_not_guaranteed_full_map',
            source_point_count=sample['source_point_count'], finite_point_count=len(raw),
            trajectory_point_count=len(trajectory), cloud_frame=cloud_frame, cloud_stamp_ns=str(state['cloud_stamp']),
            transform_policy='latest_timestamp_at_end', applied_transform=tf, final_transforms=frames.transforms,
            path_frame=path_frame, path_stamp_ns=str(state['path_stamp']), path_transform=path_tf,
        )
        return dict(schema='atd.snapshot.v1', frame='map', points=points, trajectory=trajectory,
                    raw_points=raw, raw_path=raw_path, provenance=provenance)

    def close(self):
        try:
            self.process.stdin.close()
        finally:
            try:
                self.process.wait(timeout=1.)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=1.)
            finally:
                self.process.stdout.close()
