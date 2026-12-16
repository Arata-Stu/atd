import csv
from dataclasses import replace
import json
import math
from pathlib import Path
import subprocess

import pytest
import yaml

from atd_localization import ndt_map_report, ndt_replay


def _samples(directory, backend, second_stamp=1_100_000_000, *, attempted=True):
    manifest = {'backend': backend, 'wall_elapsed_s': 1.25, 'published_frames': 2,
                'received_frames': 2, 'map_upload_bytes': 192 if backend != 'pcl' else 0,
                'depth_same_object_frames': 2, 'depth_same_payload_frames': 2,
                'replay_mode': 'paced_lockstep'}
    (directory / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
    columns = (*ndt_replay.FRAME_FIELDS, *ndt_replay.TIMINGS, *ndt_replay.QUALITY, 'download_bytes')
    with (directory / 'samples.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        if not attempted:
            for frame_index, stamp in enumerate((1_000_000_000, second_stamp)):
                writer.writerow({'frame_index': frame_index, 'stamp_ns': stamp,
                                 'bag_receive_ns': stamp + 10_000_000, 'status': 'missing_odom'})
            return
        writer.writerow({'frame_index': 0, 'stamp_ns': 1_000_000_000, 'bag_receive_ns': 1_010_000_000,
                         'status': 'accepted', 'common_gate': 'accepted',
                         'x': 0 if backend == 'pcl' else .1, 'y': 0, 'z': 0,
                         'qx': 0, 'qy': 0, 'qz': 0, 'qw': 1, 'solve_ms': 14 if backend == 'pcl' else 7,
                         'publish_to_result_ms': 25, 'inlier_fraction': .8, 'geometry_ratio': .03,
                         'upload_bytes': 32 if backend != 'pcl' else 0,
                         'download_bytes': 64 if backend != 'pcl' else 0})
        writer.writerow({'frame_index': 1, 'stamp_ns': second_stamp, 'bag_receive_ns': 1_110_000_000,
                         'status': 'not_converged' if backend == 'pcl' else 'degenerate_geometry',
                         'common_gate': 'accepted' if backend == 'pcl' else 'degenerate_geometry',
                         'solve_ms': 18 if backend == 'pcl' else 8,
                         'publish_to_result_ms': 28, 'inlier_fraction': .75,
                         'upload_bytes': 32 if backend != 'pcl' else 0,
                         'download_bytes': 64 if backend != 'pcl' else 0})


def _run_args(tmp_path):
    bag, pcd, output = (tmp_path / name for name in ('検証 bag', 'track map.pcd', 'new run'))
    bag.mkdir()
    (bag / 'metadata.yaml').write_text('bag metadata', encoding='utf-8')
    pcd.write_text('PCD test fixture', encoding='utf-8')
    reference = tmp_path / 'reference.tum'
    reference.write_text('1.000000000 0 0 0 0 0 0 1\n1.100000000 0 0 0 0 0 0 1\n', encoding='utf-8')
    return ([str(bag), str(pcd), '--initial-pose', '0', '0', '-0.2', '--initial-z', '.05',
             '--output', str(output), '--reference-tum', str(reference)], output)


@pytest.mark.parametrize(('depth_args', 'selection', 'expected'), [
    ([], '6 m', 6.),
    ([], '距離を入力', 4.5),
    (['--max-depth', '7'], None, 7.),
])
def test_ndt_tui_displays_map_range_and_selects_the_independent_input_range(
        tmp_path, monkeypatch, depth_args, selection, expected):
    from atd_localization import replay

    bag = tmp_path / 'bag'
    bag.mkdir()
    (bag / 'metadata.yaml').touch()
    maps = tmp_path / 'maps'
    legacy = maps / 'track/dense_pointcloud/pointcloud_map.pcd'
    variant = maps / 'track/dense_pointcloud_ranges/12m/pointcloud_map.pcd'
    for path in (legacy, variant):
        path.parent.mkdir(parents=True)
        path.touch()
    (variant.parent / 'metadata.json').write_text('{"integration_distance_m":12}')
    prompts = []

    def choose(label, choices, *, preserve_order=False):
        prompts.append(label)
        labels = list(choices)
        if label == 'PCD 地図':
            assert any(label.endswith('統合距離 記録なし') for label in labels)
            return next(label for label in labels if label.endswith('統合距離 12 m'))
        assert preserve_order and labels[0] == '4 m（既定）'
        assert '12 m' in labels
        return selection

    monkeypatch.setattr(ndt_replay, 'MAPS', maps)
    monkeypatch.setattr(ndt_replay.sys.stdin, 'isatty', lambda: True)
    monkeypatch.setattr(replay, 'choose', choose)
    monkeypatch.setattr('builtins.input', lambda _: '4.5')
    args = ndt_replay._parser().parse_args([str(bag), '--backend', 'cuda',
                                           '--initial-pose', '0', '0', '0', *depth_args])
    ndt_replay._inputs(args)
    assert args.pcd == variant
    assert ndt_replay._common_parameters(args)['max_depth'] == expected
    assert len(prompts) == (1 if depth_args else 2)


def test_localization_map_uses_the_prior_for_acceptance_and_rejection(tmp_path):
    _samples(tmp_path, 'pcl')
    path = tmp_path / 'samples.csv'
    header, first, second = path.read_text().splitlines()
    path.write_text(f'{header},prior_x,prior_y\n{first},.2,.2\n{second},.3,.4\n')
    frames = ndt_replay.read_samples(path)
    accepted, rejected = frames.values()
    assert rejected.prior_xy == (.3, .4)
    frames[accepted.identity] = replace(accepted, pose=(20., 3., 0.))
    cells, unassigned = ndt_map_report.collect_cells(frames, .5)
    assert not unassigned
    assert list(cells) == [(0, 0)]
    assert cells[0, 0].fraction == .5
    svg, table = ndt_map_report.write_map_report(tmp_path, [(0., 0.), (2., 1.)],
                                                {'pcl': (cells, unassigned)}, .5)
    assert '採用 1/2' in svg.read_text()
    with table.open() as stream:
        row, = csv.DictReader(stream)
    assert row['accepted_fraction'] == '0.5'
    assert row['geometry_missing'] == '1'
    assert json.loads(row['status_counts']) == {'accepted': 1, 'not_converged': 1}


def test_vslam_evaluation_does_not_interpolate_across_tracking_loss(tmp_path):
    start, right, recovered = 1_000_000_000, 1_100_000_000, 1_200_000_000
    trajectory = tmp_path / 'trajectory.csv'
    trajectory.write_text('stamp_ns,epoch,x_m,y_m,qx,qy,qz,qw\n'
                          f'{start},1,0,0,0,0,0,1\n{right},1,1,0,0,0,0,1\n'
                          f'{recovered},2,2,0,0,0,0,1\n')
    visual = ndt_replay.read_vslam_intervals(trajectory, [
        dict(epoch=1, samples=2, first_stamp_ns=start, last_stamp_ns=right),
        dict(epoch=2, samples=1, first_stamp_ns=recovered, last_stamp_ns=recovered),
    ])
    stamps = (start, 1_050_000_000, 1_150_000_000, recovered)
    frames = {}
    for i, stamp in enumerate(stamps):
        identity = i, stamp, stamp
        frames[identity] = ndt_replay.Frame(
            identity, 'accepted' if i == 0 else 'degenerate_geometry', '', None, {}, {}, 0, 0,
            fused_pose=(0., 0., 0.) if i < 3 else None, correction_stamp=start if i < 3 else None)
    reference = ([start, recovered], [(0., 0., 0.), (0., 0., 0.)])
    result = ndt_replay.compare_vslam(tmp_path, frames, visual, reference, 200_000_000)
    assert result['cuvslam_available_frames'] == 3
    assert result['ekf_ndt_available_frames'] == 3
    assert result['difference']['pairs'] == 2
    assert result['difference']['xy_m']['max'] == .5
    assert result['difference_by_correction']['ndt_update']['pairs'] == 1
    assert result['difference_by_correction']['ekf_propagated']['pairs'] == 1
    assert result['independent_reference_on_common_frames']['cuvslam']['pairs'] == 2
    assert result['independent_reference_on_common_frames']['ekf_ndt']['xy_m']['max'] == 0.
    with (tmp_path / result['csv']).open() as stream:
        rows = list(csv.DictReader(stream))
    assert rows[2]['cuvslam_x_m'] == ''
    assert rows[3]['ekf_ndt_x_m'] == ''


@pytest.mark.parametrize('dense_folder', ['dense_pointcloud', 'dense_pointcloud_ranges/8m', 'dense_pointcloud_realsense/4m'])
def test_replay_enables_ekf_feedback_when_comparing_vslam(tmp_path, monkeypatch, dense_folder):
    from atd_localization import assets

    argv, output = _run_args(tmp_path)
    folder = tmp_path / 'maps' / 'course_a' / dense_folder
    folder.mkdir(parents=True)
    pcd = folder / 'pointcloud_map.pcd'
    pcd.write_text('PCD fixture')
    (folder / 'metadata.json').write_text('{"frame":"map"}')
    bag = Path(argv[0])
    argv[1] = str(pcd)
    visual_run = tmp_path / 'vslam'
    visual_run.mkdir()
    report = dict(schema='atd.localization.validation.v1', backend='cuvslam', map_correction_source='cuvslam',
                  frame='map', body_frame='base_link', trajectory='trajectory.csv', map_id='course_a',
                  map_sha256='a' * 64, metadata_sha256=ndt_replay._digest(bag / 'metadata.yaml'),
                  tracking_intervals=[dict(epoch=1, samples=2, first_stamp_ns=1_000_000_000,
                                           last_stamp_ns=1_100_000_000)])
    (visual_run / 'report.json').write_text(json.dumps(report))
    (visual_run / 'trajectory.csv').write_text('stamp_ns,epoch,x_m,y_m,qx,qy,qz,qw\n'
                                               '1000000000,1,0,0,0,0,0,1\n1100000000,1,1,0,0,0,0,1\n')
    monkeypatch.setattr(assets, 'map_metadata', lambda *_: {'map_sha256': 'a' * 64})

    def replay(command, **kwargs):
        assert 'ekf_ndt_feedback:=true' in command
        assert command[3] == 'ndt_bag_replay'
        directory = output / 'pcl'
        _samples(directory, 'pcl')
        manifest = directory / 'manifest.json'
        payload = json.loads(manifest.read_text())
        payload['prior_mode'] = 'accepted_ndt_updates_map_from_ekf_odom'
        manifest.write_text(json.dumps(payload))
        samples = directory / 'samples.csv'
        header, first, second = samples.read_text().splitlines()
        samples.write_text(f'{header},fused_x,fused_y,fused_yaw_rad,last_ndt_correction_stamp_ns\n'
                           f'{first},0,0,0,1000000000\n{second},.8,0,0,1000000000\n')
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(ndt_replay.subprocess, 'run', replay)
    assert ndt_replay.main([*argv, '--vslam-run', str(visual_run), '--visualization', 'off']) == 0
    saved = json.loads((output / 'summary.json').read_text())
    assert saved['vslam_source']['map_id'] == 'course_a'
    evaluation = saved['backends']['pcl']['vslam_evaluation']
    assert evaluation['difference']['pairs'] == 2
    assert evaluation['difference']['xy_m']['max'] == pytest.approx(.2)
    with pytest.raises(ValueError, match='bag metadata'):
        ndt_replay.load_vslam_run(visual_run, pcd, 'wrong bag')


def test_map_report_reuses_old_odom_prior_without_replaying_the_bag(tmp_path, monkeypatch):
    start = 1_000_000_000
    (tmp_path / 'cuda').mkdir()
    _samples(tmp_path / 'cuda', 'cuda')
    pcd = tmp_path / 'map.pcd'
    pcd.write_bytes(b'PCD fixture')
    prior = tmp_path / 'odom_prior.json'
    q = math.sqrt(.5)
    prior.write_text(json.dumps([[start, 5, 0, 0, 0, q, 0, q],
                                 [start + 200_000_000, 5, 0, 2, 0, q, 0, q]]))
    (tmp_path / 'summary.json').write_text(json.dumps({
        'schema': 'atd-ndt-replay-v1',
        'map_sha256': ndt_replay._digest(pcd),
        'odom_prior_sha256': ndt_replay._digest(prior),
        'settings': {'map_path': str(pcd), 'max_odom_gap_s': .25, 'initial_x': 2.25,
                     'initial_y': .25, 'initial_yaw': 0.},
        'backends': {'cuda': {'outcome': 'completed', 'manifest': {'initial_anchor_stamp_ns': start}}},
    }))

    def project(command, **kwargs):
        assert command == ['ros2', 'run', 'atd_localization', 'ndt_map_xy', str(pcd)]
        return subprocess.CompletedProcess(command, 0, stdout='0,0\n3,4\n')

    monkeypatch.setattr(ndt_replay.subprocess, 'run', project)
    assert ndt_replay.main(['--map-report', str(tmp_path)]) == 0
    with (tmp_path / 'localization_cells.csv').open() as stream:
        first, second = list(csv.DictReader(stream))
    # The old anchor is pitched 90 degrees. Odom +Z is map -X.
    assert (first['min_x_m'], first['accepted']) == ('1.0', '0')
    assert (second['min_x_m'], second['accepted']) == ('2.0', '1')
    prior.write_text('[]')
    assert ndt_replay.main(['--map-report', str(tmp_path)]) == 2


@pytest.mark.parametrize(('backend_args', 'gpu_name', 'gpu_executable'), [
    ([], 'cundt', 'ndt_bag_replay_cundt'),
    (['--backend', 'pcl-cuda'], 'cuda', 'ndt_bag_replay_cuda'),
])
def test_compare_runs_same_settings_count_rates_and_preserve_old_output(
    tmp_path, monkeypatch, backend_args, gpu_name, gpu_executable,
):
    argv, output = _run_args(tmp_path)
    argv.extend(backend_args)
    source = tmp_path / 'odom_poses.tum'
    source.write_text('1796803407.123456789 0 0 0.1 0 0 0 1\n'
                      '1796803407.143456789 0.2 0 0.2 0 0 0 1\n')
    argv.extend(('--odom-tum', str(source)))
    calls = []

    def replay(command, *, env, stdout, stderr):
        assert command[:3] == ['ros2', 'run', 'atd_localization']
        assert command[4] == '--ros-args'
        assert env['ROS_DOMAIN_ID'] == '96'
        assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
        assert env['ROS_STATIC_PEERS'] == ''
        assert stderr == subprocess.STDOUT
        parameters = {key: json.loads(value) for key, value in
                      (item.split(':=', 1) for item in command[6::2])}
        backend = parameters.pop('backend')
        assert command[3] == ('ndt_bag_replay' if backend == 'pcl' else gpu_executable)
        directory = Path(parameters.pop('output_dir'))
        assert not list(directory.iterdir())
        calls.append((backend, parameters))
        _samples(directory, backend)
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(ndt_replay.subprocess, 'run', replay)
    monkeypatch.delenv('ATD_CUNDT_LIBRARY', raising=False)
    monkeypatch.delenv('DISPLAY', raising=False)
    monkeypatch.delenv('WAYLAND_DISPLAY', raising=False)
    assert ndt_replay.main(argv) == 0
    assert [name for name, _ in calls] == ['pcl', gpu_name]
    assert calls[0][1] == calls[1][1]
    assert calls[0][1]['initial_z'] == .05
    assert calls[0][1]['map_path'] == argv[1]
    prior = Path(calls[0][1]['odom_poses_path'])
    assert json.loads(prior.read_text()) == [
        [1796803407123456789, 0, 0, .1, 0, 0, 0, 1],
        [1796803407143456789, .2, 0, .2, 0, 0, 0, 1],
    ]
    assert calls[0][1]['visualization'] is True
    assert calls[0][1]['visualization_wait_for_subscribers'] is False
    report = json.loads((output / 'summary.json').read_text())
    assert report['outcome'] == 'completed'
    assert report['settings']['max_depth'] == 4.
    assert report['odom_tum'] == str(source)
    assert report['odom_prior_sha256'] == ndt_replay._digest(prior)
    assert report['visualization']['rviz'] == 'unavailable'
    assert report['backends']['pcl']['hz']['accepted_wall'] == .8
    assert report['backends']['pcl']['hz']['depth_stamp'] == 10
    assert report['backends']['pcl']['status_counts'] == {'accepted': 1, 'not_converged': 1}
    assert report['backends']['pcl']['common_gate_counts'] == {'accepted': 2}
    assert report['backends']['pcl']['latency_ms']['solve_ms']['p95'] == pytest.approx(17.8)
    assert report['backends']['pcl']['quality']['geometry_ratio']['p50'] == pytest.approx(.03)
    assert report['backends'][gpu_name]['scan_upload_bytes'] == 64
    assert report['backends'][gpu_name]['download_bytes'] == 128
    assert report['comparison']['both_accepted'] == 1
    assert report['comparison']['both_rejected_on_common_frames'] == 1
    assert report['comparison']['common_gate_pass_on_common_frames'] == {
        'both': 1, 'pcl_only': 1, f'{gpu_name}_only': 0, 'neither': 0,
    }
    assert report['comparison']['latency_ms_on_common_frames']['solve_ms'][f'{gpu_name}_minus_pcl']['p50'] == -8.5
    assert report['comparison']['pose_difference']['xy_m']['rmse'] == pytest.approx(.1)
    assert report['comparison']['reference_on_both_accepted']['pcl']['xy_m']['rmse'] == 0.
    assert report['comparison']['reference_on_both_accepted'][gpu_name]['xy_m']['rmse'] == pytest.approx(.1)
    assert ndt_replay.main(argv) == 2
    assert len(calls) == 2


def test_prior_cannot_also_be_its_own_reference(tmp_path):
    argv, output = _run_args(tmp_path)
    reference = argv[argv.index('--reference-tum') + 1]
    assert ndt_replay.main([*argv, '--odom-tum', reference]) == 2
    assert not output.exists()


def test_cuda_only_runs_without_vendor_library(tmp_path, monkeypatch):
    argv, output = _run_args(tmp_path)

    def replay(command, *, env, stdout, stderr):
        assert command[3] == 'ndt_bag_replay_cuda'
        assert 'backend:="cuda"' in command
        assert all(not item.startswith('cundt_library:=') for item in command)
        _samples(output / 'cuda', 'cuda')
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(ndt_replay.subprocess, 'run', replay)
    monkeypatch.setenv('ATD_CUNDT_LIBRARY', str(tmp_path / 'unused.so'))
    assert ndt_replay.main([*argv, '--backend', 'cuda', '--visualization', 'off']) == 0
    report = json.loads((output / 'summary.json').read_text())
    assert set(report['backends']) == {'cuda'}
    assert report['comparison'] is None


@pytest.mark.parametrize('axis', ['max_depth', 'resolution', 'map_path'])
def test_experiment_reuses_run_and_changes_only_one_setting(tmp_path, monkeypatch, axis):
    argv, baseline = _run_args(tmp_path)
    variant = tmp_path / 'other' / 'pointcloud_map.pcd'
    variant.parent.mkdir()
    variant.write_text('other PCD')
    for path, distance in ((Path(argv[1]), 10), (variant, 4)):
        (path.parent / 'metadata.json').write_text(json.dumps({
            'frame': 'map', 'frames_meta_sha256': 'same keyframes',
            'integration_distance_m': distance, 'voxel_size_m': .05,
        }))
    calls = []

    def replay(command, **kwargs):
        config = {key: json.loads(value) for key, value in
                  (item.split(':=', 1) for item in command[6::2])}
        output = Path(config.pop('output_dir'))
        assert not config['visualization']
        calls.append(config)
        _samples(output, config['backend'])
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(ndt_replay.subprocess, 'run', replay)
    argv.extend(('--backend', 'cuda', '--visualization', 'off', '--duration', '20'))
    assert ndt_replay.main(argv) == 0
    root = tmp_path / 'experiment'
    flags, expected = {
        'max_depth': (['--sweep-max-depth', '4', '6'], [4., 6.]),
        'resolution': (['--sweep-resolution', '.25', '.35'], [.25, .35]),
        'map_path': (['--sweep-maps', str(variant)], [argv[1], str(variant)]),
    }[axis]
    assert ndt_replay.main(['--from-run', str(baseline), '--output', str(root), *flags]) == 0
    assert [call[axis] for call in calls[1:]] == expected
    assert all({key: value for key, value in call.items() if key != axis} ==
               {key: value for key, value in calls[0].items() if key != axis} for call in calls[1:])
    with (root / 'experiment.csv').open() as stream:
        first, second = list(csv.DictReader(stream))
    assert first['same_frames_as_first'] == second['same_frames_as_first'] == 'True'
    assert first['max_correction_gap_s'] == '0.1'
    assert second['accepted_fraction_of_published'] == '0.5'
    assert second['map_integration_m'] == ('4' if axis == 'map_path' else '10')
    assert (root / second['summary']).is_file()


def test_experiment_reports_different_frame_sets(tmp_path, monkeypatch):
    argv, output = _run_args(tmp_path)

    def replay(command, **kwargs):
        config = {key: json.loads(value) for key, value in
                  (item.split(':=', 1) for item in command[6::2])}
        shift = 0 if config['max_depth'] == 4. else 1_000
        _samples(Path(config['output_dir']), 'cuda', second_stamp=1_100_000_000 + shift)
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(ndt_replay.subprocess, 'run', replay)
    assert ndt_replay.main([*argv, '--sweep-max-depth', '4', '6']) == 1
    with (output / 'experiment.csv').open() as stream:
        first, second = list(csv.DictReader(stream))
    assert first['same_frames_as_first'] == 'True'
    assert second['same_frames_as_first'] == 'False'


def test_missing_cuda_executable_shows_build_command(tmp_path, monkeypatch, capsys):
    argv, output = _run_args(tmp_path)

    def replay(command, *, env, stdout, stderr):
        assert command[3] == 'ndt_bag_replay_cuda'
        stdout.write('No executable found\n')
        return subprocess.CompletedProcess(command, 1)

    monkeypatch.setattr(ndt_replay.subprocess, 'run', replay)
    assert ndt_replay.main([*argv, '--backend', 'cuda', '--visualization', 'off']) == 1
    report = json.loads((output / 'summary.json').read_text())['backends']['cuda']
    assert report['log_tail'] == ['No executable found']
    assert 'ndt_bag_replay_cuda' in report['error']
    assert '-DATD_ENABLE_CUDA_NDT=ON' in report['error']
    assert report['error'] in capsys.readouterr().err


def test_unavailable_gpu_is_reported_without_falling_back(tmp_path, monkeypatch, capsys):
    argv, output = _run_args(tmp_path)

    def replay(command, *, env, stdout, stderr):
        assert 'visualization:=false' in command
        assert 'visualization_wait_for_subscribers:=false' in command
        name = json.loads(next(item for item in command if item.startswith('backend:=')).split(':=', 1)[1])
        if name == 'pcl':
            _samples(output / name, name)
            return subprocess.CompletedProcess(command, 0)
        stdout.write('old output ' * 600 + '\n' + 'diagnostic\n' * 8 + 'cuNDT unavailable\n')
        return subprocess.CompletedProcess(command, 3)

    monkeypatch.setattr(ndt_replay.subprocess, 'run', replay)
    assert ndt_replay.main([*argv, '--visualization', 'off']) == 1
    report = json.loads((output / 'summary.json').read_text())
    assert report['outcome'] == 'incomplete'
    assert report['visualization'] == {'enabled': False, 'rviz': 'disabled'}
    assert not (output / 'rviz.log').exists()
    assert report['comparison'] is None
    assert report['backends']['pcl']['outcome'] == 'completed'
    assert report['backends']['cundt']['exit_code'] == 3
    assert report['backends']['cundt']['log_tail'] == ['diagnostic'] * 5 + ['cuNDT unavailable']
    stderr = capsys.readouterr().err
    assert '[cundt] cuNDT unavailable' in stderr
    assert 'old output' not in stderr
    assert (output / 'cundt.log').read_text().endswith('cuNDT unavailable\n')


def test_pairing_rejects_a_mismatched_input_stamp_and_checks_heading_wrap(tmp_path):
    pcl, gpu = tmp_path / 'pcl', tmp_path / 'cundt'
    pcl.mkdir()
    gpu.mkdir()
    _samples(pcl, 'pcl')
    _samples(gpu, 'cundt', second_stamp=1_100_000_001)
    comparison = ndt_replay.compare(ndt_replay.read_samples(pcl / 'samples.csv'),
                                    ndt_replay.read_samples(gpu / 'samples.csv'))
    assert comparison['input_frames_match'] is False
    assert comparison['common_frames'] == 1
    assert comparison['pcl_only_frames'] == 1
    assert comparison['cundt_only_frames'] == 1
    assert comparison['latency_ms_on_common_frames']['solve_ms']['cundt_minus_pcl']['count'] == 1
    track = [1, 3], [(0., 0., math.pi - .1), (0., 0., -math.pi + .1)]
    assert abs(ndt_replay._reference_pose(track, 2, 2)[2]) == pytest.approx(math.pi)
    assert ndt_replay._reference_pose(track, 2, 1) is None
    assert ndt_replay._reference_pose(track, 4, 2) is None


def test_replay_without_any_solve_is_incomplete(tmp_path, monkeypatch):
    argv, output = _run_args(tmp_path)

    def replay(command, *, env, stdout, stderr):
        _samples(output / 'pcl', 'pcl', attempted=False)
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(ndt_replay.subprocess, 'run', replay)
    assert ndt_replay.main([*argv, '--backend', 'pcl']) == 1
    report = json.loads((output / 'summary.json').read_text())
    assert report['outcome'] == 'incomplete'
    assert report['backends']['pcl']['counts']['attempted'] == 0
    assert report['backends']['pcl']['status_counts'] == {'missing_odom': 2}


def test_rviz_starts_once_in_the_backend_domain_and_closes_after_results(tmp_path, monkeypatch):
    from atd_mapping import capture_snapshot

    argv, output = _run_args(tmp_path)
    events = []

    class Viewer:
        def poll(self):
            return None

        def wait(self):
            assert (output / 'summary.json').is_file()
            events.append('wait')

    viewer = Viewer()

    def start(domain, *, config_name, use_sim_time, environment, log):
        assert domain == 131 and environment['ROS_DOMAIN_ID'] == '131'
        assert environment['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
        assert config_name == 'ndt_replay.rviz' and not use_sim_time
        log.write('viewer started\n')
        events.append('start')
        return viewer

    def replay(command, *, env, stdout, stderr):
        assert env['ROS_DOMAIN_ID'] == '131'
        assert 'visualization:=true' in command
        assert 'visualization_wait_for_subscribers:=true' in command
        name = json.loads(next(item for item in command if item.startswith('backend:=')).split(':=', 1)[1])
        events.append(name)
        _samples(output / name, name)
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(ndt_replay, 'start_rviz', start)
    monkeypatch.setattr(ndt_replay.subprocess, 'run', replay)
    monkeypatch.setattr(ndt_replay.sys.stdin, 'isatty', lambda: True)
    monkeypatch.setattr(capture_snapshot, 'stop', lambda rviz: events.append(('stop', rviz)))
    assert ndt_replay.main([*argv, '--domain', '131']) == 0
    assert events == ['start', 'pcl', 'cundt', 'wait', ('stop', viewer)]
    report = json.loads((output / 'summary.json').read_text())
    assert report['visualization'] == {'enabled': True, 'rviz': 'started', 'log': 'rviz.log'}


def test_ndt_rviz_preset_uses_map_and_distinct_latest_clouds():
    config = Path(__file__).resolve().parents[1] / 'config/ndt_replay.rviz'
    manager = yaml.safe_load(config.read_text())['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    clouds = {display['Topic']['Value']: display for display in manager['Displays'] if 'Topic' in display}
    assert set(clouds) == {f'/atd/ndt_replay/{name}' for name in ('map', 'scan_prior', 'scan_aligned', 'scan_rejected')}
    assert len({cloud['Color'] for cloud in clouds.values()}) == len(clouds)
    for display in clouds.values():
        assert display['Enabled'] and display['Class'] == 'rviz_default_plugins/PointCloud2'
        assert display['Topic']['Reliability Policy'] == 'Reliable'
        assert display['Topic']['Durability Policy'] == 'Transient Local'
        assert display['Topic']['Depth'] == 1 and display['Decay Time'] == 0
