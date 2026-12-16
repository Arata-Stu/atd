from types import SimpleNamespace
import unittest

try:
    import cv2
    import numpy as np
    from atd_sensors import calibrate as cal
except ModuleNotFoundError as error:
    if error.name not in ('cv2', 'numpy'):
        raise
    raise unittest.SkipTest('Notebook の OpenCV が必要です') from error


def frame(image):
    return SimpleNamespace(width=image.shape[1], height=image.shape[0], data=image.tobytes(),
                           step=image.strides[0], encoding='mono8' if image.ndim == 2 else 'rgb8')


def synthetic():
    pattern = np.kron(np.indices((7, 10)).sum(0) % 2, np.ones((60, 60), np.uint8)).astype(np.uint8) * 255
    src = np.float32([[0, 0], [600, 0], [600, 420], [0, 420]])
    points = np.c_[(src - [300, 210]) * .025 / 60, np.zeros(4)]
    rng = np.random.default_rng(40)
    for i in range(22):
        stamp = 10**9 + i * 300_000_000
        rotation = rng.uniform([-.48, -.48, -.3], [.48, .48, .3])
        center = rng.uniform([-.035, -.075, .52], [.12, .075, .80])
        for eye, dx, size, skew in [('infra1', 0., (640, 480), 0), ('infra2', -.095, (640, 480), 300_000),
                                     ('color', -.04, (800, 600), 5_000_000)]:
            w, h = size
            k = np.array([[.8*w, 0, w/2], [0, .8*w, h/2], [0, 0, 1.]])
            dst = cv2.projectPoints(points, rotation, center + [dx, 0, 0], k, None)[0]
            image = cv2.warpPerspective(pattern, cv2.getPerspectiveTransform(src, dst.astype(np.float32)),
                                        size, borderValue=255)
            if eye == 'color':
                image = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)
            yield eye, stamp + skew, frame(image)


class CalibrationTest(unittest.TestCase):
    def test_both_modes(self):
        for mode, eyes in cal.MODES.items():
            with self.subTest(mode=mode):
                views, stamps, sizes, _ = cal.collect((m for m in synthetic() if m[0] in eyes), eyes, 12)
                self.assertGreaterEqual(len(views), 12)
                self.assertEqual(set(stamps[0]), set(eyes))
                result = cal.solve(views, sizes, 25)
                self.assertEqual(set(result['cameras']), set(eyes))
                self.assertLess(result['ir_vertical_error_px']['p95'], 1.)
                for eye, distance in [('infra2', .095), ('color', .04)]:
                    if eye in eyes:
                        pair = result['pairs'][eye + '_from_infra1']
                        self.assertAlmostEqual(pair['t_m'][0], -distance, delta=.003)
                        self.assertLess(pair['rms_px'], 1.)

    def test_no_rgb_fallback_or_reuse(self):
        eyes = cal.MODES['stereo_rgb_calib']
        for rgb in (None, 15_000_000):
            msgs = [(eye, t + (rgb or 0) if eye == 'color' else t, None)
                    for t in [10**9, 2*10**9] for eye in eyes if rgb or eye != 'color']
            self.assertFalse(list(cal.samples(msgs, eyes, 12)))
        with self.assertRaises(ValueError):
            cal.collect([], eyes, 12)

    def test_skip_duplicate_board(self):
        group = list(next(iter(cal.samples(synthetic(), cal.MODES['stereo_rgb_calib'], 12))).items())
        messages = ((eye, stamp+i*10**9, msg) for i in range(15) for eye, (stamp, msg) in group)
        with self.assertRaisesRegex(ValueError, '採用 1 組'):
            cal.collect(messages, cal.MODES['stereo_rgb_calib'], 12)

    def test_workbench_compares_same_board_and_preserves_reference(self):
        from atd_sensors.camera_workbench import fit
        eyes = cal.MODES['stereo_rgb_calib']
        views, _, sizes, _ = cal.collect(synthetic(), eyes, 12)
        frames = [{'points': {k: p.reshape(-1, 2).tolist() for k, p in v.items()}} for v in views]
        info = {}
        sdk = {'cameras': {}}
        for eye, (w, h) in sizes.items():
            k = [.8*w, 0, w/2, 0, .8*w, h/2, 0, 0, 1]
            info[eye] = dict(P=np.c_[np.reshape(k, (3, 3)), [0., 0., 0.]].ravel().tolist(),
                             K=k, model='plumb_bob', D=[0.]*5, size=[w, h])
            dx = {'infra1': 0., 'infra2': -.095, 'color': -.04}[eye]
            sdk['cameras'][eye] = {'R': np.eye(3).tolist(), 't_m': [dx, 0, 0]}
        data = dict(info=info, sdk=sdk, frames=frames, square=25, mode='stereo_rgb_calib')
        result = fit(data)
        self.assertLess(result['scores']['original']['rms']['infra2'], 1)
        self.assertLess(result['scores']['candidate']['rms']['color'], 1)
        self.assertEqual(len(result['scores']['candidate']['poses']), len(views))
        self.assertEqual(result['models']['original']['pairs']['infra2_from_infra1']['baseline_m'], .095)
        data['compare'] = dict(past=result['candidate'])
        again = fit(data)
        self.assertEqual(again['scores']['past'], result['scores']['candidate'])
