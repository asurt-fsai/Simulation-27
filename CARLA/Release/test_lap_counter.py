"""Pure simulator lap geometry and freshness tests; no CARLA process needed."""
import ast
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'Simulator/Launchers'))
from lap_counter import LapCounter, read_gate, read_lap_status


def gate(**changes):
    return dict({'id': 'start-1', 'hero_id': 42, 'x': 0., 'y': 0., 'z': 1.,
                 'yaw_deg': 0., 'width_m': 4.}, **changes)


class LapTests(unittest.TestCase):
    def test_observer_does_not_render_or_modify_world(self):
        source = Path(__file__).resolve().parents[1] / 'Simulator/Launchers/lap_counter.py'
        tree = ast.parse(source.read_text())
        world_members = {node.attr for node in ast.walk(tree)
                         if isinstance(node, ast.Attribute)
                         and isinstance(node.value, ast.Name)
                         and node.value.id == 'world'}
        self.assertEqual(world_members, {'wait_for_tick'})

    def setUp(self):
        self.counter = LapCounter(gate())
        self.t = 0.
        self.pos = (0., 0.)
        self.counter.update(*self.pos, 1., 0., self.t, 0.)

    def go(self, x, y, yaw=None):
        dx, dy = x-self.pos[0], y-self.pos[1]
        length = math.hypot(dx, dy)
        steps = max(1, math.ceil(length/.5))
        direction = math.degrees(math.atan2(dy, dx)) if yaw is None else yaw
        for i in range(1, steps+1):
            self.t += .25
            self.counter.update(self.pos[0]+dx*i/steps, self.pos[1]+dy*i/steps,
                                1., direction, self.t, length/steps/.25)
        self.pos = (x, y)

    def circuit(self):
        for p in [(10,0), (10,10), (-10,10), (-10,0), (0,0)]:
            self.go(*p)

    def test_initial_and_stationary_zero(self):
        for _ in range(20): self.go(0,0)
        self.assertEqual(self.counter.count, 0)
        self.assertIsNone(self.counter.last)

    def test_two_laps_no_double_count(self):
        self.circuit()
        self.assertEqual(self.counter.count, 1)
        first = self.counter.last
        for _ in range(5): self.go(0,0)
        self.assertEqual(self.counter.count, 1)
        self.circuit()
        self.assertEqual(self.counter.count, 2)
        self.assertEqual(self.counter.best, min(first, self.counter.last))

    def test_short_reversal_does_not_count(self):
        for p in [(3,0), (-3,0), (0,0)]: self.go(*p)
        self.assertEqual(self.counter.count, 0)

    def test_reverse_and_sideways_crossings_do_not_count(self):
        for p in [(10,0), (10,10), (3,10), (3,0), (-3,0)]: self.go(*p)
        self.assertTrue(self.counter.armed)
        self.go(0,0, yaw=180)
        self.assertEqual(self.counter.count, 0)
        self.go(0,4); self.go(-4,4); self.go(4,4)
        self.assertEqual(self.counter.count, 0)

    def test_teleport_requires_reposition(self):
        self.counter.update(100., 100., 1., 0., .033, 0.)
        self.assertFalse(self.counter.status(.033)['available'])
        self.assertEqual(self.counter.count, 0)

    def test_rotated_square_has_cone_width(self):
        c = LapCounter(gate(x=5., y=7., yaw_deg=90., width_m=3.8))
        corners = c.corners()
        self.assertAlmostEqual(math.dist(corners[0], corners[1]), 3.8)
        self.assertAlmostEqual(math.dist(corners[1], corners[2]), 3.8)
        u, v = c.local(5., 9.)
        self.assertAlmostEqual(u, 2.)
        self.assertAlmostEqual(v, 0.)

    def test_stale_or_replaced_gate_is_not_valid(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            state = p/'course.json'
            session = {'log': str(p), 'state': str(state), 'hero_actor_id': 42}
            state.write_text(json.dumps({'map_ready': True, 'lap_gate': gate()}))
            status = self.counter.status(0.)
            status['updated_monotonic'] = time.monotonic()
            out = p/'lap-status.json'
            out.write_text(json.dumps(status))
            self.assertTrue(read_lap_status(session)['available'])
            state.write_text(json.dumps({'map_ready': True, 'lap_gate': gate(id='new')}))
            self.assertFalse(read_lap_status(session)['available'])
            state.write_text(json.dumps({'map_ready': True, 'lap_gate': gate()}))
            status['updated_monotonic'] -= 10
            out.write_text(json.dumps(status))
            self.assertFalse(read_lap_status(session)['available'])
            state.unlink()
            self.assertIsNone(read_gate(state))


if __name__ == '__main__':
    unittest.main()
