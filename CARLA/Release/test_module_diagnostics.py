"""Runtime reporting uses monotonic arrival time, not wall-clock deltas."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace as O
from unittest.mock import Mock, patch

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'Tools/RViz'),
               str(Path(__file__).resolve().parents[1] / 'Simulator/Launchers')]
from module_inputs import TopicSample
from managed_modules import ManagedModules


class ModuleDiagnosticsTests(unittest.TestCase):
    def test_rate_and_rewind_are_independent(self):
        sample = TopicSample()
        for now, stamp in ((10., 100), (10.1, 101), (10.2, 99)):
            sample.receive(O(clock=O(sec=stamp, nanosec=0)), now)
        result = sample.report(10.3)
        self.assertEqual(result['hz'], 10.0)
        self.assertEqual(result['stamp_rewinds'], 1)
        self.assertEqual(result['age_s'], .1)

    def test_status_and_empty_path_are_reported(self):
        sample = TopicSample()
        sample.receive(O(data='{"state":"unavailable","reason":"no_inputs","valid":false}'), 2.)
        self.assertEqual(sample.report(3.)['diagnostic']['reason'], 'no_inputs')
        sample.receive(O(header=O(frame_id='map', stamp=O(sec=1, nanosec=0)), poses=[]), 4.)
        self.assertFalse(sample.report(4.)['map_path_valid'])

    def test_crash_loop_stops_retry_and_manual_disable_clears_block(self):
        entry = O(name='team', dependencies=(), command=lambda: ['test'], planner_input_topic='')
        start = Mock(side_effect=OSError('bad runtime'))
        manager = ManagedModules([entry], {}, start, Mock())
        for attempt in range(5):
            with patch('managed_modules.time.monotonic', return_value=attempt*31.):
                manager.reconcile({'team': True})
        self.assertEqual(start.call_count, 4)
        self.assertIn('Crash loop', manager.snapshot()['team']['error'])
        manager.reconcile({'team': False})
        manager.reconcile({'team': True})
        self.assertEqual(start.call_count, 5)
