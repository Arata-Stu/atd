import contextlib
import io
import json
from pathlib import Path
import runpy
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/tools/d455_cuda_benchmark.py'
BENCHMARK = runpy.run_path(str(SCRIPT))


def sample(frame, copy_ms, mapped_ms, available):
    return dict(
        frame_numbers=frame, copy=None if copy_ms is None else dict(complete_ms=copy_ms, kernel_ms=0.1),
        mapped=None if mapped_ms is None else dict(complete_ms=mapped_ms, kernel_ms=0.11),
        mapped_available=available, copy_first=frame[0] % 2 == 0,
    )


def report(samples, path='compare'):
    return dict(schema_version=1, path=path, requested_pairs=len(samples),
                arrival_span_seconds=0.1, payload_bytes_per_pair=614400,
                copy_verified=True, mapped_verified=any(s['mapped'] is not None for s in samples),
                samples=samples)


class D455CudaBenchmarkTest(unittest.TestCase):
    def test_paired_delta_compares_identical_frames_and_keeps_negative_results(self):
        summary = BENCHMARK['summarize'](report([
            sample([10, 20], 0.4, 0.1, [True, True]),
            sample([11, 21], 0.3, 0.5, [True, True]),
        ]))
        self.assertEqual(summary['status'], 'complete')
        self.assertEqual(summary['paired']['copy_minus_mapped_complete_ms'], dict(p50=-0.2, p95=0.3, p99=0.3))
        self.assertEqual(summary['paired']['delta_when_copy_first_ms']['p50'], 0.3)
        self.assertEqual(summary['paired']['delta_when_mapped_first_ms']['p50'], -0.2)
        self.assertEqual(summary['paired']['first_on_pair']['copy']['complete_ms']['p50'], 0.4)
        self.assertEqual(summary['paired']['first_on_pair']['mapped']['complete_ms']['p50'], 0.5)
        self.assertEqual(summary['explicit_upload_bytes_per_pair'], dict(copy=614400, mapped=0))

    def test_partial_mapping_excludes_unpaired_copy_timings_and_preserves_gaps(self):
        summary = BENCHMARK['summarize'](report([
            sample([10, 20], 0.4, 0.2, [True, True]),
            sample([13, 20], 8.0, None, [True, False]),
        ]))
        self.assertEqual(summary['status'], 'partial_mapping')
        self.assertEqual(summary['mapped_frames'], dict(infra1=2, infra2=1))
        self.assertEqual(summary['paired_samples'], 1)
        self.assertEqual(summary['copy_all']['complete_ms']['p95'], 8.0)
        self.assertEqual(summary['paired']['copy']['complete_ms']['p95'], 0.4)
        self.assertEqual(summary['sdk_frame_number_gaps']['infra1']['skipped'], 2)
        self.assertEqual(summary['sdk_frame_number_gaps']['infra2']['non_increasing'], 1)

    def test_saved_no_mapping_report_returns_distinct_status(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'samples.json'
            source.write_text(json.dumps(report([
                sample([10, 20], 0.4, None, [True, False]),
                sample([11, 21], 0.5, None, [False, True]),
            ])))
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                self.assertEqual(BENCHMARK['main'](['summarize', str(source)]), 2)
        summary = json.loads(output.getvalue())
        self.assertEqual(summary['status'], 'no_mapping')
        self.assertIsNone(summary['explicit_upload_bytes_per_pair']['mapped'])

    def test_copy_only_and_unverified_mapped_results(self):
        summarize = BENCHMARK['summarize']
        copied = report([sample([10, 20], 0.4, None, None), sample([11, 21], 0.5, None, None)], 'copy')
        self.assertEqual(summarize(copied)['status'], 'copy_only')
        unverified = report([
            sample([10, 20], 0.4, 0.1, [True, True]),
            sample([11, 21], 0.3, 0.5, [True, True]),
        ])
        with self.assertRaisesRegex(ValueError, '直参照経路'):
            summarize(dict(unverified, mapped_verified=False))

    def test_interleaved_summarizes_each_path_without_pairing_different_frames(self):
        rows = [
            sample([10, 20], 0.4, None, None),
            sample([11, 21], None, 0.2, [True, True]),
            sample([12, 22], None, 0.5, [True, True]),
            sample([13, 23], 0.6, None, None),
        ]
        summary = BENCHMARK['summarize'](report(rows, 'interleaved'))
        self.assertEqual(summary['status'], 'complete')
        self.assertEqual(summary['paired_samples'], 0)
        self.assertNotIn('paired', summary)
        self.assertEqual(summary['copy_all']['complete_ms']['p95'], 0.6)
        comparison = summary['interleaved']
        self.assertEqual(comparison['copy_samples'], 2)
        self.assertEqual(comparison['mapped_attempts'], 2)
        self.assertEqual(comparison['mapped_samples'], 2)
        self.assertEqual(comparison['mapped']['complete_ms']['p95'], 0.5)
        self.assertEqual(summary['mapped_frames'], dict(infra1=2, infra2=2))

        rows[2] = sample([12, 22], None, None, [True, False])
        partial = BENCHMARK['summarize'](report(rows, 'interleaved'))
        self.assertEqual(partial['status'], 'partial_mapping')
        self.assertEqual(partial['interleaved']['mapped_samples'], 1)
        self.assertEqual(partial['mapped_frames'], dict(infra1=2, infra2=1))
        rows[2] = sample([12, 22], 0.4, 0.5, [True, True])
        with self.assertRaisesRegex(ValueError, '計測順'):
            BENCHMARK['summarize'](report(rows, 'interleaved'))
