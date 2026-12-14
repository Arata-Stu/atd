import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from atd_localization.replay_player import TypedBagInput
from atd_localization.bag_source import require_offline_tools


class OfflineToolsTests(unittest.TestCase):
    def test_current_install_mode_takes_precedence_over_leftover_binaries(self):
        with TemporaryDirectory() as folder:
            share = Path(folder) / 'share/atd_localization'
            share.mkdir(parents=True)
            binary = Path(folder) / 'lib/atd_localization/ndt_bag_replay'
            binary.parent.mkdir(parents=True)
            binary.touch()
            module = NS(get_package_share_directory=lambda name: str(share))
            with patch.dict(sys.modules, {'ament_index_python.packages': module}):
                require_offline_tools()  # package built before the option existed
                (share / 'offline_tools').write_text('0')
                with self.assertRaisesRegex(SystemExit, 'ATD_BUILD_OFFLINE_TOOLS=ON'):
                    require_offline_tools()
                (share / 'offline_tools').write_text('1')
                require_offline_tools()


class TypedBagInputTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.client = self.node.create_client.return_value
        self.spin = Mock()
        modules = patch.dict(sys.modules, {
            'rclpy': NS(spin_once=self.spin),
            'rclpy.qos': NS(DurabilityPolicy=NS(TRANSIENT_LOCAL=1), QoSProfile=Mock()),
            'std_msgs.msg': NS(Bool=object), 'std_srvs.srv': NS(Trigger=NS(Request=object)),
        })
        modules.start()
        self.addCleanup(modules.stop)
        self.input = TypedBagInput(self.node)
        self.addCleanup(self.input.close)

    def test_resuming_requires_local_readers_but_eof_counts_survive_reader_disconnect(self):
        response = self.client.call_async.return_value.result
        response.side_effect = [
            NS(success=False, message='{"left_intra_readers":0}'),
            NS(success=True, message='{"left_intra_readers":2}'),
            NS(success=False, message='{"left_published":91,"left_intra_readers":0}'),
        ]
        self.assertEqual(self.input.wait_for_connections(None, 10)['left_intra_readers'], 2)
        self.spin.assert_called_once()
        self.assertEqual(self.input.counts(None, 10)['left_published'], 91)

    def test_reports_a_failed_eof(self):
        notify = self.node.create_subscription.call_args.args[2]
        self.assertFalse(self.input.finished)
        notify(NS(data=True))
        self.assertTrue(self.input.finished)
        notify(NS(data=False))
        with self.assertRaisesRegex(RuntimeError, 'bag 再生に失敗'):
            _ = self.input.finished
