from pathlib import Path
import runpy
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/tools/compare_stereo_recording.py'
summarize = runpy.run_path(str(SCRIPT))['summarize']


class StereoRecordingComparisonTest(unittest.TestCase):
    def test_counts_between_shared_diagnostic_boundaries(self):
        samples = [
            (10, {'infra1': ('d455', 50, 20), 'infra2': ('d455', 50, 19)}),
            (20, {'infra1': ('d455', 54, 24), 'infra2': ('d455', 54, 22)}),
        ]
        received = {'infra1': [21, 11, 13, 15, 20, 10], 'infra2': [12, 14]}
        saved = {'infra1': [10, 11, 13, 15, 20, 21], 'infra2': [14]}
        report = summarize(samples, received, saved)
        self.assertEqual(report['infra1'], dict(
            sdk_callbacks=4, ros_published=4, recorder_received=4, mcap_saved=4,
            sdk_to_publish=0, publish_to_recorder=0, publish_to_recorder_loss_pct=0.0, recorder_to_mcap=0))
        self.assertEqual(report['infra2'], dict(
            sdk_callbacks=4, ros_published=3, recorder_received=2, mcap_saved=1,
            sdk_to_publish=1, publish_to_recorder=1, publish_to_recorder_loss_pct=33.333, recorder_to_mcap=1))

    def test_rejects_reset_even_if_final_count_has_recovered(self):
        samples = [
            (10, {'infra1': ('d455', 2, 2), 'infra2': ('d455', 2, 2)}),
            (20, {'infra1': ('d455', 3, 3), 'infra2': ('d455', 1, 1)}),
            (30, {'infra1': ('d455', 4, 4), 'infra2': ('d455', 4, 4)}),
        ]
        empty = {'infra1': [], 'infra2': []}
        with self.assertRaisesRegex(ValueError, 'infra2.*リセット'):
            summarize(samples, empty, empty)
