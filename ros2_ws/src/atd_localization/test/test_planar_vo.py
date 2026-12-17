"""3 / 6 DoF VO の評価処理を ROS・CUDA なしで確認する。"""
from dataclasses import replace
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from atd_localization import planar_vo as vo


def _frame(stamp, x, y=0., yaw=0.):
    return vo.Frame(stamp, 'ok', (x, y, yaw), 2., None, False)


class PlanarVoTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.bag = self.root / '7f-mapping' / 'stereo bag'
        self.bag.mkdir(parents=True)
        (self.bag / 'metadata.yaml').touch()

    def test_session_with_a_single_bag_and_menu(self):
        with patch.object(vo, 'BAGS', self.root):
            self.assertEqual(vo._bag_directory(self.bag), self.bag)
            self.assertEqual(vo._bag_directory(Path('7f-mapping')), self.bag)
            with patch.object(vo.sys.stdin, 'isatty', return_value=True), \
                    patch('atd_localization.replay.choose', side_effect=lambda label, items: items[0]):
                self.assertEqual(vo._bag_directory(None), self.bag)
            with patch.object(vo.sys.stdin, 'isatty', return_value=False), self.assertRaisesRegex(ValueError, '--bag'):
                vo._bag_directory(None)
            other = self.bag.with_name('second')
            other.mkdir()
            (other / 'metadata.yaml').touch()
            with self.assertRaises(ValueError):
                vo._bag_directory(self.bag.parent)

    def test_cli_both_modes_with_csv_and_tum(self):
        executable = self.root / 'fake tracker'
        executable.write_text("""#!/usr/bin/env python3
from pathlib import Path
import sys
def arg(key):
    return sys.argv[sys.argv.index(key) + 1]
assert Path(arg('--bag')).name == 'stereo bag'
assert float(arg('--gyro-sigma-rad')) == .01
gyro = arg('--mode') == 'gyro'
with open(arg('--output'), 'x') as f:
    print('stamp_ns,status,x,y,yaw,track_ms,gyro_delta_rad,gyro_used', file=f)
    print('900000000,initializing,,,,10,,0', file=f)
    print('1000000000,ok,10,2,0,1,,0', file=f)
    print('1100000000,ok,11,2,0,3,' + ('.01,1' if gyro else ',0'), file=f)
    print('1200000000,ok,12.2,2,0,2,,0', file=f)
print(arg('--mode'))
""", encoding='utf-8')
        executable.chmod(0o755)
        reference = self.root / 'gt.tum'
        reference.write_text('1.0 0 0 0 0 0 0 1\n1.2 2 0 0 0 0 0 1\n', encoding='utf-8')
        output = self.root / 'test run'
        args = ['--executable', str(executable), '--bag', str(self.bag.parent),
                '--reference-tum', str(reference), '--output', str(output)]
        self.assertEqual(vo.main(args), 0)
        summary = json.loads((output / 'summary.json').read_text(encoding='utf-8'))
        self.assertEqual(summary['outcome'], 'completed')
        self.assertEqual(summary['dof'], 3)
        self.assertEqual(summary['gyro_axes'], 'z')
        self.assertNotIn('path_length_3d_m', summary['modes']['visual'])
        self.assertEqual(summary['modes']['visual']['gyro_used'], 0)
        gyro = summary['modes']['gyro']
        self.assertEqual(gyro['gyro_available'], 1)
        self.assertEqual(gyro['gyro_coverage'], 1 / 3)
        self.assertEqual(gyro['track_ms']['p50'], 2.5)
        self.assertEqual(gyro['coverage'], .75)
        self.assertAlmostEqual(gyro['path_length_m'], 2.2)
        self.assertAlmostEqual(gyro['endpoint_xy_m'], 2.2)
        self.assertAlmostEqual(gyro['throughput_hz'] * gyro['wall_elapsed_s'], 4)
        result = summary['comparison']['reference']
        self.assertEqual(result['matched'], 3)
        self.assertEqual(result['anchors'], 1)
        self.assertAlmostEqual(result['drift']['gyro']['xy_pct'], 10.)
        self.assertAlmostEqual(result['errors']['visual']['xy_m']['rmse'], .2 / math.sqrt(2))
        self.assertEqual((output / 'gyro.log').read_text(), 'gyro\n')
        self.assertNotEqual(vo.main(args), 0)  # 既存結果の上書きを拒否する

    def test_cli_6dof_keeps_projected_metrics_and_reports_height_and_tilt(self):
        executable = self.root / 'tracker'
        executable.write_text("""#!/usr/bin/env python3
import sys
def arg(key):
    return sys.argv[sys.argv.index(key) + 1]
assert arg('--dof') == '6' and float(arg('--bias-rad-s')) == -.004
assert not {'--gyro-axes', '--bias-x-rad-s', '--bias-y-rad-s'}.intersection(sys.argv)
assert '--ground-constraint' not in sys.argv and '--raw-output' not in sys.argv
gyro = arg('--mode') == 'gyro'
with open(arg('--output'), 'x') as f:
    print('stamp_ns,status,x,y,yaw,track_ms,gyro_delta_rad,gyro_used,z,qx,qy,qz,qw', file=f)
    print('1,initializing,,,,5,,0,,,,,', file=f)
    print('2,ok,0,0,0,1,,0,1,0,0,0,1', file=f)
    print('3,ok,3,0,0,1,' + ('.01,1' if gyro else ',0') +
          ',-3,.2548870022,-.1677312595,.0449434555,.9512512426', file=f)
""", encoding='utf-8')
        executable.chmod(0o755)
        output = self.root / 'six'
        self.assertEqual(vo.main(['--executable', str(executable), '--bag', str(self.bag),
                                  '--output', str(output), '--dof', '6', '--bias-rad-s=-.004']), 0)
        result = json.loads((output / 'summary.json').read_text())
        self.assertEqual(result['dof'], 6)
        self.assertFalse(result['ground_constraint'])
        self.assertNotIn('raw_modes', result)
        self.assertEqual(result['comparison']['common_ok'], 2)
        for mode in ('visual', 'gyro'):
            stats = result['modes'][mode]
            self.assertEqual(stats['path_length_m'], 3.)
            self.assertEqual(stats['path_length_3d_m'], 5.)
            self.assertEqual(stats['endpoint_z_m'], -4.)
            self.assertEqual(stats['max_abs_z_m'], 4.)
            self.assertAlmostEqual(stats['endpoint_roll_deg'], 30.)
            self.assertAlmostEqual(stats['endpoint_pitch_deg'], -20.)
            self.assertAlmostEqual(stats['max_abs_pitch_deg'], 20.)

    def test_cli_ground_constraint_checks_raw_and_summarizes_both_outputs(self):
        with patch.object(vo, '_bag_directory') as bag:
            self.assertEqual(vo.main(['--ground-constraint']), 2)
            bag.assert_not_called()

        def tracker(command, **kwargs):
            mode = command[command.index('--mode') + 1]
            self.assertEqual(command[command.index('--ground-constraint') + 1], 'true')
            raw_path = Path(command[command.index('--raw-output') + 1])
            self.assertEqual(raw_path, output / f'{mode}_raw.csv')
            start = (','.join(vo.COLUMNS + vo.SPATIAL_COLUMNS) + '\n1,initializing,,,,5,,0,,,,,\n'
                     '2,ok,0,0,0,2,,0,0,0,0,0,1\n')
            gyro = '.01,1' if mode == 'gyro' else ',0'
            Path(command[command.index('--output') + 1]).write_text(
                start + f'3,ok,3,0,0,1,{gyro},0,0,0,0,1\n')
            raw_path.write_text(start + f'3,ok,4,0,0,1,{gyro},3,0,0,0,{qw}\n')
            return vo.subprocess.CompletedProcess(command, 0)

        for qw in (1, 0):
            output = self.root / f'ground {qw}'
            args = ['--executable', vo.sys.executable, '--bag', str(self.bag), '--output', str(output),
                    '--dof', '6', '--ground-constraint']
            with patch.object(vo.subprocess, 'run', side_effect=tracker):
                self.assertEqual(vo.main(args), 0 if qw else 1)
            result = json.loads((output / 'summary.json').read_text())
            self.assertTrue(result['ground_constraint'])
            if not qw:
                self.assertEqual(result['outcome'], 'incomplete')
                self.assertIn('visual_raw.csv', result['issues'][0])
                continue
            self.assertEqual(result['outcome'], 'completed')
            for mode in ('visual', 'gyro'):
                self.assertEqual(result['modes'][mode]['path_length_3d_m'], 3.)
                self.assertEqual(result['raw_modes'][mode]['path_length_3d_m'], 5.)
                self.assertEqual(result['raw_modes'][mode]['endpoint_z_m'], 3.)

    def test_ground_constraint_rejects_inconsistent_frames_or_nonplanar_poses(self):
        before = replace(_frame(1, 3), z_roll_pitch=(2., .03, .04), gyro_delta_rad=.01, gyro_used=True)
        after = replace(before, z_roll_pitch=(1e-4, -1e-4, 0.))
        vo._validate_ground_constraint('gyro', [before], [after])
        with self.assertRaisesRegex(ValueError, 'フレーム数'):
            vo._validate_ground_constraint('gyro', [before], [])
        for field, value in [('stamp', 2), ('status', 'lost'), ('track_ms', 0.), ('gyro_delta_rad', .02),
                             ('gyro_used', False)]:
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, field):
                vo._validate_ground_constraint('gyro', [before], [replace(after, **{field: value})])
        for extra in ((-.001, 0., 0.), (0., .001, 0.), (0., 0., -.001)):
            with self.subTest(extra=extra), self.assertRaisesRegex(ValueError, '許容範囲外'):
                vo._validate_ground_constraint('gyro', [before], [replace(after, z_roll_pitch=extra)])

    def test_cli_6dof_xyz_applies_all_biases_only_to_gyro(self):
        executable = self.root / 'tracker'
        executable.write_text("""#!/usr/bin/env python3
import sys
def arg(key):
    return sys.argv[sys.argv.index(key) + 1]
gyro = arg('--mode') == 'gyro'
if gyro:
    assert arg('--dof') == '6' and arg('--gyro-axes') == 'xyz'
    assert float(arg('--bias-x-rad-s')) == -.001 and float(arg('--bias-y-rad-s')) == .002
    assert float(arg('--bias-rad-s')) == -.004
else:
    assert not {'--gyro-axes', '--bias-x-rad-s', '--bias-y-rad-s'}.intersection(sys.argv)
with open(arg('--output'), 'x') as f:
    print('stamp_ns,status,x,y,yaw,track_ms,gyro_delta_rad,gyro_used,z,qx,qy,qz,qw', file=f)
    print('1,ok,0,0,0,1,,0,0,0,0,0,1', file=f)
    print('2,ok,1,0,0,1,' + ('.01,1' if gyro else ',0') + ',0,0,0,0,1', file=f)
""", encoding='utf-8')
        executable.chmod(0o755)
        for mode in ('gyro', 'both'):
            output = self.root / mode
            args = ['--executable', str(executable), '--bag', str(self.bag), '--output', str(output),
                    '--dof', '6', '--mode', mode, '--gyro-axes', 'xyz', '--bias-rad-s=-.004',
                    '--bias-x-rad-s=-.001', '--bias-y-rad-s=.002']
            self.assertEqual(vo.main(args), 0)
            result = json.loads((output / 'summary.json').read_text())
            self.assertEqual(result['gyro_axes'], 'xyz')
            self.assertEqual(result['bias_x_rad_s'], -.001)
            self.assertEqual(result['bias_y_rad_s'], .002)
            self.assertEqual(result['bias_rad_s'], -.004)
            self.assertEqual(result['modes']['gyro']['gyro_used'], 1)
            self.assertEqual('visual' in result['modes'], mode == 'both')

    def test_cli_rejects_incompatible_axes_and_biases_before_replay(self):
        for args in (['--gyro-axes', 'xyz'], ['--gyro-axes', 'xyz', '--dof', '6', '--mode', 'visual'],
                     ['--dof', '6', '--bias-x-rad-s=.1'], ['--bias-y-rad-s=.2']):
            with self.subTest(args=args), patch.object(vo, '_bag_directory') as bag:
                self.assertEqual(vo.main(args), 2)
                bag.assert_not_called()

    def test_6dof_rejects_missing_or_invalid_spatial_columns(self):
        path = self.root / 'invalid.csv'
        path.write_text(','.join(vo.COLUMNS) + '\n1,ok,0,0,0,1,,0\n')
        with self.assertRaisesRegex(ValueError, '必要な列'):
            vo._read_frames(path, 'visual', 6)
        header = ','.join(vo.COLUMNS + vo.SPATIAL_COLUMNS) + '\n'
        for row in ('1,ok,0,0,0,1,,0,nan,0,0,0,1', '1,ok,0,0,0,1,,0,0,0,0,0,0',
                    '1,ok,0,0,1,1,,0,0,0,0,0,1', '1,lost,,,,1,,0,0,0,0,0,1'):
            path.write_text(header + row + '\n')
            with self.subTest(row=row), self.assertRaises(ValueError):
                vo._read_frames(path, 'visual', 6)

    def test_6dof_skips_tracking_gaps_in_all_metrics(self):
        def spatial(stamp, z, roll):
            return replace(_frame(stamp, 0), z_roll_pitch=(z, math.radians(roll), 0.))

        frames = [spatial(1, 0., 179), spatial(2, 1., -179), replace(_frame(3, 0), status='lost', pose=None),
                  spatial(4, 100., 0), spatial(5, 100.5, 1)]
        stats = vo._summary(frames, 1.)
        self.assertEqual(stats['path_length_3d_m'], 1.5)
        self.assertEqual(stats['max_abs_z_m'], 1.)
        self.assertAlmostEqual(stats['max_abs_roll_deg'], 2.)
        self.assertIsNone(stats['endpoint_z_m'])
        self.assertIsNone(stats['endpoint_roll_deg'])

    def test_no_displacement_across_tracking_loss_or_missing_reference(self):
        frames = [_frame(1, 0), _frame(2, 1), replace(_frame(3, 0), status='lost', pose=None),
                  _frame(4, 100), _frame(5, 101), _frame(6, 102)]
        summary = vo._summary(frames, 2.)
        self.assertEqual(summary['tracked_segments'], 2)
        self.assertEqual(summary['path_length_m'], 3.)
        self.assertIsNone(summary['endpoint_xy_m'])
        self.assertEqual(summary['throughput_hz'], 3.)
        reference = ([1, 2, 3, 4, 6], [(x, 0., 0.) for x in (0, 1, 2, 3, 5)])
        result = vo.compare({'visual': frames}, reference, 1)
        self.assertEqual(result['reference']['anchors'], 3)
        self.assertEqual(result['reference']['rpe']['visual']['pairs'], 1)
        self.assertEqual(result['reference']['distance_m'], 1.)
        self.assertEqual(result['reference']['drift']['visual']['xy_pct'], 0.)
        self.assertIsNone(result['visual_gyro_difference'])

    def test_yaw_wrap_and_adjacent_rpe(self):
        frames = [_frame(1, 0, yaw=math.radians(179)), _frame(2, 0, yaw=math.radians(-179)),
                  _frame(3, 0, yaw=math.radians(-178))]
        stats = vo._summary(frames, 1.)
        self.assertAlmostEqual(stats['endpoint_yaw_deg'], 3.)
        reference = ([1, 2, 3], [(0., 0., 0.)] * 3)
        result = vo.compare({'gyro': frames}, reference, 1)['reference']
        self.assertIsNone(result['drift']['gyro'])
        self.assertAlmostEqual(result['rpe']['gyro']['yaw_deg']['mean'], 1.5)
        self.assertAlmostEqual(result['errors']['gyro']['yaw_deg']['mean'], 2.5)

    def test_reject_mismatched_inputs_and_invalid_gyro(self):
        tracks = {'visual': [_frame(1, 1)], 'gyro': [_frame(2, 1)]}
        with self.assertRaisesRegex(ValueError, '時刻'):
            vo.compare(tracks, None, 1)
        tracks['gyro'].append(_frame(3, 1))
        with self.assertRaisesRegex(ValueError, 'フレーム数'):
            vo.compare(tracks, None, 1)
        path = self.root / 'invalid.csv'
        for mode, delta in [('visual', '.1'), ('gyro', '')]:
            path.write_text(','.join(vo.COLUMNS) + f'\n1,ok,0,0,0,1,{delta},1\n')
            with self.assertRaisesRegex(ValueError, 'ジャイロ'):
                vo._read_frames(path, mode)
