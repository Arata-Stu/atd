"""センサー購読も DDS ランタイムも使わず、CLI との境界と停止処理を確認する。"""

import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from atd_bringup import monitor_transport as mt


def document(**changes):
    pair = dict(writer_node='/d455', reader_node='/recorder', transport='SHM', warnings=[],
                measured={}, reasons=['same-host-guid'])
    pair.update(changes)
    return dict(schema_version=1, topics=[dict(topic='/image', is_ros_topic=True, pairs=[pair])])


class TransportTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        environment = patch.dict(os.environ, {'ATD_MONITORING_DISCOVERY': '0', 'FASTDDS_STATISTICS': ''})
        environment.start()
        self.addCleanup(environment.stop)

    def test_endpoint_statistics_and_prediction(self):
        predicted = mt.parse_document(document())['edges'][0]
        self.assertEqual(predicted['evidence'], 'Predicted')
        self.assertIsNone(predicted['latency_ms'])
        self.assertIsNone(predicted['lost_packets'])
        self.assertIsNone(predicted['hz'])
        doc = document(measured=dict(transports=['UDPv4'], latency_s={'mean': 0.00125},
                                     packets=4, delivered_per_s=89.9, delivered_per_s_lower_bound=True,
                                     reliability=dict(lost_packets=2, resent_datas=4)),
                       warnings=['measured-transport-mismatch'])
        doc['stats'] = dict(samples_lost=2)
        frame = mt.parse_document(doc)
        self.assertTrue(frame['diagnostics'])
        measured = frame['edges'][0]
        self.assertEqual(measured['evidence'], 'Measured')
        self.assertEqual(measured['transport'], 'UDPv4')
        self.assertEqual(measured['latency_ms'], 1.25)
        self.assertTrue(measured['hz_lower_bound'])
        self.assertEqual(measured['lost_packets'], 2)
        self.assertEqual(measured['resent_datas'], 4)
        self.assertIn('measured-transport-mismatch', measured['reason'])

    def test_domain_of_evidence(self):
        doc = document(reasons=['intra-process'], measured={'delivered': False})
        edge = mt.parse_document(doc)['edges'][0]
        self.assertEqual((edge['transport'], edge['evidence']), ('DDS IPC', 'Predicted'))
        doc = document(transport='DATA_SHARING', reasons=['datasharing-ambiguous-mixed-readers'],
                       measured=dict(transports=['UDPv4'], packets=1))
        edge = mt.parse_document(doc)['edges'][0]
        self.assertEqual((edge['transport'], edge['evidence']), ('DATA_SHARING', 'Predicted'))
        doc['topics'][0]['pairs'][0]['reasons'] = ['datasharing-confirmed-no-data-submessages']
        self.assertEqual(mt.parse_document(doc)['edges'][0]['evidence'], 'Measured')
        doc['schema_version'] = 99
        with self.assertRaises(ValueError):
            mt.parse_document(doc)

    @patch('shutil.which', return_value='/usr/local/bin/transport_viz')
    def test_stats_merges_only_selected_profiles(self, _which):
        base = self.directory / 'base.xml'
        original = ('<dds xmlns="http://www.eprosima.com"><profiles>'
                    '<participant profile_name="loopback" is_default_profile="true">'
                    '<rtps><useBuiltinTransports>false</useBuiltinTransports></rtps>'
                    '</participant></profiles></dds>')
        base.write_text(original)
        source = self.directory / 'writers.xml'
        source.write_text('<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"><profiles>'
                          + ''.join(f'<data_writer profile_name="{name}"><topic/></data_writer>'
                                    for name in (*mt._COUNTERS, 'OTHER'))
                          + '</profiles></dds>')
        os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] = str(base)
        with patch.object(mt, '_STATISTICS_XML', source):
            env = mt.launch_environment('diagnostic')
            self.assertEqual(env['FASTDDS_STATISTICS'].split(';'), list(mt._COUNTERS))
            self.assertEqual(env['ATD_MONITORING_DDS_STATS'], '1')
            combined = Path(env['FASTDDS_DEFAULT_PROFILES_FILE'])
            self.addCleanup(combined.unlink, missing_ok=True)
            self.assertEqual(base.read_text(), original)
            text = combined.read_text()
            self.assertIn('profile_name="loopback"', text)
            self.assertIn('<useBuiltinTransports>false', text)
            self.assertNotIn('ns0:', text)
            self.assertNotIn('OTHER', text)
            for writer in ET.fromstring(text).findall('./{*}profiles/{*}data_writer'):
                self.assertIn(writer.get('profile_name'), mt._COUNTERS)
            source.write_text('<bad>')
            fallback = mt.launch_environment('diagnostic')
            self.assertEqual(fallback['FASTDDS_STATISTICS'], '')
            self.assertNotIn('FASTDDS_DEFAULT_PROFILES_FILE', fallback)
            self.assertIn('ATD_MONITORING_ERROR', fallback)

    def test_light_opt_in_and_missing_diagnostic(self):
        for mode in ('off', 'light'):
            monitor = mt.TransportMonitor(mode, self.directory)
            with patch('subprocess.Popen') as child:
                monitor.start()
                self.assertEqual(monitor.snapshot(), dict(edges=[], diagnostics=[]))
                child.assert_not_called()
            self.assertFalse(mt.launch_environment(mode)['FASTDDS_STATISTICS'])
        with patch('shutil.which', return_value=None):
            self.assertFalse(mt.launch_environment('diagnostic')['FASTDDS_STATISTICS'])
            monitor = mt.TransportMonitor('diagnostic', self.directory)
            monitor.start()
            self.assertIn('未導入', monitor.snapshot()['diagnostics'][0])
            monitor.close()

    def test_watch_json_lines_and_shutdown(self):
        binary = self.directory / 'transport_viz'
        binary.write_text("#!/usr/bin/env python3\nimport json, os, sys, time\n"
                          "assert 'FASTDDS_STATISTICS' not in os.environ\n"
                          "assert sys.argv[1:] == ['--watch', '--json', '--interval', '2', '--stats']\n"
                          "print('malformed')\n"
                          f"print({json.dumps(document())!r}, flush=True)\n"
                          "time.sleep(10)\n")
        binary.chmod(0o755)
        profile = self.directory / 'fastdds.xml'
        profile.write_text('<dds><profiles><participant is_default_profile="true"><rtps>'
                           '<useBuiltinTransports>false</useBuiltinTransports>'
                           '<address>127.0.0.1</address></rtps></participant></profiles></dds>')
        os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] = str(profile)
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'
        self.assertFalse(mt._local_profile())
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SYSTEM_DEFAULT'
        self.assertTrue(mt._local_profile())
        os.environ.pop('FASTDDS_STATISTICS', None)
        os.environ['ATD_MONITORING_DDS_STATS'] = '1'
        monitor = mt.TransportMonitor('diagnostic', self.directory)
        self.addCleanup(monitor.close)
        with patch('shutil.which', return_value=str(binary)):
            monitor.start()
        end = time.monotonic() + 3.
        while not monitor.snapshot()['edges'] and time.monotonic() < end:
            time.sleep(0.01)
        self.assertEqual(monitor.snapshot()['edges'][0]['topic'], '/image')
        with patch('time.monotonic', return_value=time.monotonic() + 30):
            self.assertFalse(monitor.snapshot()['edges'])
        child = monitor._process
        monitor.close()
        self.assertIsNotNone(child.poll())

    @patch('subprocess.run')
    def test_trace_owns_one_named_session(self, run):
        monitor = mt.TransportMonitor('trace', self.directory)
        monitor.start()
        monitor.close()
        commands = [call.args[0] for call in run.call_args_list]
        name = commands[0][2]
        self.assertTrue(name.startswith('atd-'))
        self.assertIn('--tracefile-count=4', commands[1])
        self.assertIn('ros2:*', commands[3])
        self.assertEqual(commands[-1], ['lttng', 'destroy', name])
        run.reset_mock()
        run.side_effect = [None, subprocess.CalledProcessError(1, 'lttng'), None]
        broken = mt.TransportMonitor('trace', self.directory)
        broken.start()
        self.assertIn('失敗', broken.snapshot()['diagnostics'][0])
        self.assertEqual(run.call_args.args[0][1], 'destroy')
