"""Run with python3 -B. No ROS, native libraries, network or PLC required."""

import ctypes as ct
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import plc_monitor as plc


class MonitorTest(unittest.TestCase):
    def setUp(self):
        # Only these six symbols exist. No other SDK operation can succeed.
        symbols = ['Cli_Create', 'Cli_Destroy', 'Cli_SetParam', 'Cli_ConnectTo',
                   'Cli_ReadArea', 'Cli_Disconnect']
        self.lib = plc.bind(Mock(spec_set=symbols))
        self.lib.Cli_Create.return_value = 0x123456789ABC
        self.lib.Cli_SetParam.return_value = 0
        self.lib.Cli_ConnectTo.return_value = 0
        self.data = {600: 1, 610: 255, 62: 0xfe}
        self.read_ns = 0

        def read(handle, area, db, offset, count, word, dst):
            self.assertEqual(handle.value, self.lib.Cli_Create.return_value)
            self.assertEqual((area, db, count, word), (0x83, 0, 1, 2))
            self.now += self.read_ns
            if self.data[offset] is None:
                return 0x100
            ct.cast(dst, ct.POINTER(ct.c_uint8))[0] = self.data[offset]
            return 0

        self.lib.Cli_ReadArea.side_effect = read
        self.node = Mock()
        self.node.get_node_names.return_value = [plc.NODE]
        self.publishers = {}
        self.node.create_publisher.side_effect = lambda _, topic, depth: (
            self.publishers.setdefault(topic, Mock()))
        self.node.count_publishers.side_effect = lambda topic: int(topic in self.publishers)

    def run_once(self, ip='192.168.1.1', wait=None):
        self.now = 0

        def advance(seconds):
            self.now += round(seconds * 1e9)
            if wait:
                return wait(seconds)
            return self.now >= 1_100_000_000

        with patch.object(plc.time, 'monotonic_ns', side_effect=lambda: self.now):
            plc.monitor(self.node, SimpleNamespace, self.lib, ip, advance)

    def assert_status(self, *values):
        self.assertEqual(self.publishers[plc.STATUS].publish.call_args_list,
                         [call(SimpleNamespace(data=value)) for value in values])

    def assert_trigger(self, *values):
        self.assertEqual(self.publishers[plc.TRIGGER].publish.call_args_list,
                         [call(SimpleNamespace(data=value)) for value in values])

    def test_project_paths_only(self):
        with patch.object(Path, 'is_file', return_value=True):
            self.assertEqual(plc.library_path(), (plc.ROOT /
                             'install/chassis_control/lib/libsnap7.so').resolve())
        with patch.object(Path, 'is_file', return_value=False):
            with self.assertRaises(FileNotFoundError):
                plc.library_path()

    def test_invalid_address_never_opens_client(self):
        for ip in ('', 'plc', '127.0.0.1', '0.0.0.0', '255.255.255.255', '224.0.0.1',
                   '192.168.1.1:102', '192.168.1.1/24', '::1'):
            with self.subTest(ip=ip), self.assertRaises(ValueError):
                self.run_once(ip)
        self.lib.Cli_Create.assert_not_called()

    def test_reads_heartbeat_and_trigger_on_same_handle_then_releases(self):
        self.run_once()
        self.assertEqual(self.node.create_publisher.call_args_list, [
            call(SimpleNamespace, '/studio/plc_status', 1),
            call(SimpleNamespace, '/studio/plc_trigger', 1)])
        self.assert_status('CONNECTED', 'DISCONNECTED')
        self.assert_trigger('0;1000000000', 'unknown')
        self.assertIs(self.lib.Cli_Create.restype, ct.c_size_t)
        self.assertEqual(self.lib.Cli_ConnectTo.call_args.args[1:], (b'192.168.1.1', 0, 1))
        self.assertEqual([c.args[1] for c in self.lib.Cli_SetParam.call_args_list], [3, 4, 5])
        self.assertEqual([c.args[3] for c in self.lib.Cli_ReadArea.call_args_list], [600, 610, 62])
        self.lib.Cli_Create.assert_called_once()
        self.lib.Cli_Disconnect.assert_called_once()
        self.lib.Cli_Destroy.assert_called_once()
        ptr = self.lib.Cli_Destroy.call_args.args[0]
        self.assertEqual(ct.cast(ptr, ct.POINTER(ct.c_size_t))[0],
                         self.lib.Cli_Create.return_value)

    def test_trigger_high_low_and_timestamp_before_read(self):
        self.read_ns = 5_000_000
        self.data[62] = 0xff

        def wait(seconds):
            if self.now >= 1_110_000_000:
                self.data[62] = 0xfe
            return self.now >= 1_210_000_000

        self.run_once(wait=wait)
        self.assert_trigger('1;1010000000', '0;1110000000', 'unknown')
        self.assert_status('CONNECTED', 'DISCONNECTED')

    def test_missing_trigger_does_not_disable_heartbeat_or_infer_level(self):
        self.data[62] = None

        def wait(seconds):
            if self.now >= 3_000_000_000:
                self.data[62] = 1
            return self.now >= 3_100_000_000

        self.run_once(wait=wait)
        self.assert_status('CONNECTED', 'CONNECTED', 'DISCONNECTED')
        self.assert_trigger(*(['unknown'] * 20), '1;3000000000', 'unknown')
        offsets = [c.args[3] for c in self.lib.Cli_ReadArea.call_args_list]
        self.assertEqual(offsets, [600, 610] + [62] * 20 + [600, 610, 62])

    def test_bad_horizontal_bits_are_a_fault(self):
        self.data[600] = 2
        with self.assertRaisesRegex(RuntimeError, 'MB600'):
            self.run_once()
        self.assert_status('FAULT')
        self.assert_trigger('unknown')
        self.lib.Cli_Destroy.assert_called_once()

    def test_failure_after_valid_sample_ends_session_without_retry(self):
        def wait(seconds):
            if self.now >= 3_000_000_000:
                self.data[610] = None
            return self.now >= 4_000_000_000

        self.data[600] = 0
        with self.assertRaisesRegex(OSError, 'MB610'):
            self.run_once(wait=wait)
        self.assert_status('CONNECTED', 'DISCONNECTED')
        self.assert_trigger(*(f'0;{t}' for t in range(10**9, 3 * 10**9, 10**8)), 'unknown')
        self.lib.Cli_ConnectTo.assert_called_once()
        self.lib.Cli_Disconnect.assert_called_once()
        self.lib.Cli_Destroy.assert_called_once()

    def test_connect_failure_never_reports_connected(self):
        self.lib.Cli_ConnectTo.return_value = -1
        with self.assertRaisesRegex(OSError, 'connect'):
            self.run_once()
        self.assert_status('DISCONNECTED')
        self.assert_trigger('unknown')
        self.lib.Cli_ReadArea.assert_not_called()
        self.lib.Cli_Destroy.assert_called_once()

    def test_existing_source_blocks_connection(self):
        for existing in ('/plc_status', '/studio/plc_status', '/chassis_command_ack',
                         '/studio/plc_trigger'):
            self.node.count_publishers.side_effect = lambda topic: int(topic == existing)
            with self.subTest(existing=existing):
                with self.assertRaisesRegex(RuntimeError, 'overlapping'):
                    self.run_once()
        self.lib.Cli_Create.assert_not_called()
        self.node.create_publisher.assert_not_called()

    def test_new_bridge_prevents_further_samples(self):
        def wait(seconds):
            if self.now >= 1_100_000_000:
                self.node.get_node_names.return_value = [plc.NODE, 's7_plc_bridge']
            return self.now >= 1_200_000_000

        with self.assertRaisesRegex(RuntimeError, 'overlapping'):
            self.run_once(wait=wait)
        self.assert_status('CONNECTED')
        self.assert_trigger('0;1000000000')
        self.assertEqual(self.lib.Cli_ReadArea.call_count, 3)
        self.lib.Cli_Destroy.assert_called_once()

    def test_duplicate_trigger_source_during_read_suppresses_sample_and_shutdown(self):
        def wait(seconds):
            if self.lib.Cli_ReadArea.call_count == 3:
                self.node.count_publishers.side_effect = lambda topic: (
                    int(topic in self.publishers) + int(topic == plc.TRIGGER))
            return self.now >= 1_100_000_000

        with self.assertRaisesRegex(RuntimeError, 'overlapping'):
            self.run_once(wait=wait)
        self.assert_status('CONNECTED')
        self.assert_trigger()
        self.lib.Cli_Disconnect.assert_called_once()
        self.lib.Cli_Destroy.assert_called_once()


if __name__ == '__main__':
    unittest.main()
