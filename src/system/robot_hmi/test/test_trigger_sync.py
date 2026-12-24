"""Offline checks of the two independent clocks. No ROS graph or PLC."""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as Msg
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from manual_bench import ManualBench
from studio_bridge import receive_trigger
from telemetry import Telemetry


class TriggerSync(unittest.TestCase):
    def setUp(self):
        self.now = 10_000_000_000
        self.cache = Telemetry('', 'base', lambda: self.now / 1e9)
        self.cache.devices = Msg(lock=threading.RLock(), owned=lambda key: self.cache.local_plc)
        self.cache.set_local_plc(True)
        self.cache.put('plc', status='CONNECTED')
        self.sources = [Msg(node_namespace='/', node_name='studio_plc_monitor')]
        self.topics = {'/studio/plc_status': 1}
        self.node = Msg(get_publishers_info_by_topic=lambda _: self.sources,
                        count_publishers=lambda name: self.topics.get(name, 0))

    def receive(self, text):
        receive_trigger(self.node, self.cache, Msg(data=text), lambda: self.now)
        return self.bit()

    def bit(self):
        row = self.cache.state()['plc_trigger']
        self.assertEqual(row['fresh'], row['trigger'] is not None)
        return row['trigger']

    def test_signal_uses_plc_clock_even_when_bench_has_reset(self):
        bench = ManualBench(lambda: self.now / 1e9)
        for action in ('begin', 'initialize', 'trigger'):
            extra = {} if action == 'begin' else dict(operator_confirmed=True)
            bench.submit(dict(action=action, target='bench', revision=bench.state()['revision'], **extra))
        self.assertTrue(bench.state()['trigger'])
        for _ in range(34):
            self.now += 100_000_000
            self.assertIs(self.receive(f'1;{self.now}'), True)
        self.assertFalse(bench.state()['trigger'])
        self.assertEqual(bench.state()['binding'], 'review')
        self.assertIs(self.bit(), True)
        self.now += 100_000_000
        self.assertIs(self.receive(f'0;{self.now}'), False)
        self.assertIsNone(self.cache.state()['binding']['phase'])

    def test_no_fallback_after_errors_or_expiry(self):
        self.cache.put('binding', mode='trigger_only', feedback_valid=True, trigger=False)
        for bad in ('unknown', '', '0', '1.0;10000000000', '1;10000000001',
                    '0;9400000000', '0;0', '2;10000000000', '1;10000000000\n'):
            self.assertIs(self.receive(f'1;{self.now}'), True)
            self.assertIsNone(self.receive(bad))
            self.assertFalse(self.cache.state()['binding']['fresh'])
        self.assertIs(self.receive(f'0;{self.now - 400_000_000}'), False)
        self.now += 151_000_000
        self.assertIsNone(self.bit())
        self.assertTrue(self.cache.state()['plc']['fresh'])

    def test_lost_or_duplicate_source_clears_cached_bit(self):
        sample = f'1;{self.now}'
        self.receive(sample)
        self.sources *= 2
        self.assertIsNone(self.receive(sample))
        self.sources.pop()
        self.sources[0].node_name = 'mock'
        self.assertIsNone(self.receive(sample))
        self.sources[0].node_name = 'studio_plc_monitor'
        self.assertIs(self.receive(sample), True)
        self.topics['/plc_status'] = 1
        self.assertIsNone(self.receive(sample))
        self.topics['/plc_status'] = 0
        self.topics['/studio/plc_status'] = 0
        self.assertIsNone(self.receive(sample))

    def test_disconnect_and_reconnect_require_a_new_read(self):
        sample = f'1;{self.now}'
        self.receive(sample)
        for status in ('DISCONNECTED', 'FAULT'):
            self.cache.put('plc', status=status)
            self.assertIsNone(self.bit())
            self.assertIsNone(self.receive(sample))
            self.cache.put('plc', status='CONNECTED')
            self.assertIsNone(self.bit())
            self.assertIs(self.receive(sample), True)
        self.cache.set_local_plc(False)
        self.assertIsNone(self.receive(sample))
        self.cache.put('binding', mode='observe', feedback_valid=True, trigger=False)
        self.assertIs(self.cache.state()['binding']['trigger'], False)
        self.cache.set_local_plc(True)
        self.assertIsNone(self.receive(sample))
        self.cache.put('plc', status='CONNECTED')
        self.assertIsNone(self.bit())
        self.assertIsNone(self.cache.state()['binding']['trigger'])
