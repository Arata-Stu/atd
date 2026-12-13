import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from receiver_profile import build_options


class ReceiverTest(unittest.TestCase):
    profile = dict(schema='atd.receiver.v1', steering=[140, 1002, 1840],
                   throttle=[154, 1006, 1860], servo_neutral_us=1516)

    def test_independent_axes(self):
        self.assertEqual(build_options(self.profile), [
            '-DJPBB_SERVO_NEUTRAL_US=1516', '-DJPBB_STEERING_RAW=140,1002,1840',
            '-DJPBB_THROTTLE_RAW=154,1006,1860'])

    def test_invalid(self):
        for change in [dict(throttle=[1, 1, 3]), dict(steering=[True, 2, 3]),
                       dict(steering=[1, 2, 2048]), dict(servo_neutral_us=2001),
                       dict(schema='v2'), dict(esc_us=1510), dict(steering=['1', 2, 3])]:
            with self.assertRaises(ValueError):
                build_options({**self.profile, **change})


if __name__ == '__main__':
    unittest.main()
