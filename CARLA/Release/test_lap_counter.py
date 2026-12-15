"""Pure simulator lap geometry and freshness tests; no CARLA process needed."""
import ast
import csv
import json
import math
from pathlib import Path
import sys
import os
import shutil
import tempfile
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch
from uuid import uuid4

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'Simulator/Launchers'))
import lap_counter
from lap_counter import LapCounter, RunConeHits, RunMotion, collision_config, export_lap_history, physical_cone_ids, read_gate, read_lap_status, read_reset_id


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


class ConeHitTests(unittest.TestCase):
    def setUp(self):
        self.course = dict(map_ready=True, created_at='track-1', actors=[
            dict(id=1, role_name='asurt_cone_abc_blue', type_id='static.prop.mesh'),
            dict(id=2, role_name='asurt_cone_abc_yellow', type_id='static.prop.asurtyellowcone'),
            dict(id=3, role_name='barrier', type_id='static.prop.mesh'),
            dict(id=4, role_name='asurt_cone_virtual', type_id='virtual'),
            dict(id=5, role_name='asurt_cone_wrong', type_id='vehicle.car'),
        ])
        self.hits = RunConeHits()
        self.hits.observe_clock(100)
        self.hits.configure(self.course, gate())

    def test_only_unique_owned_physical_cones(self):
        self.assertEqual(physical_cone_ids(self.course), {1, 2})
        for actor in (1, 1, 3, 4, 5, 99, 2, 2):
            self.hits.observe(actor, 101)
        self.assertEqual(self.hits.status(True), dict(
            cone_hits_available=True, distinct_cones_hit=2, hit_cone_actor_ids=[1, 2],
            collision_events_available=True, total_collision_events=6))

    def test_generation_reset_and_delayed_events(self):
        self.hits.observe(1, 101)
        self.hits.observe_clock(102)
        self.hits.configure(self.course, gate())
        self.assertEqual(self.hits.status(True)['distinct_cones_hit'], 1)
        self.hits.configure(self.course, gate(id='start-2'))
        self.hits.observe(1, 101)
        self.hits.observe(2, 102)
        self.assertEqual(self.hits.status(True)['distinct_cones_hit'], 0)
        self.hits.observe(1, 103)
        self.assertEqual(self.hits.status(True)['distinct_cones_hit'], 1)
        self.hits.configure(dict(self.course, created_at='track-2'), None)
        self.assertEqual(self.hits.status(True)['distinct_cones_hit'], 0)
        self.hits.configure(dict(self.course, map_ready=False), None)
        self.assertIsNone(self.hits.status(True)['distinct_cones_hit'])

    def test_collision_config_uses_session_topic_and_sensor_enable(self):
        self.assertEqual(collision_config({}), (True, '/sim/feedback/collision'))
        self.assertEqual(collision_config(dict(collision={'enabled': False},
                                              ros2={'namespace': 'race'})),
                         (False, '/race/feedback/collision'))
        self.assertEqual(collision_config(dict(ros2={'topics': {'feedback_collision': '/custom'}})),
                         (True, '/custom'))

    def test_unavailable_is_not_zero(self):
        self.assertIsNone(self.hits.status(False)['distinct_cones_hit'])
        fresh = RunConeHits()
        fresh.configure(self.course, None)
        self.assertIsNone(fresh.status(True)['distinct_cones_hit'])
        fresh.observe_clock(101)
        self.assertEqual(fresh.status(True)['distinct_cones_hit'], 0)

    def test_lap_timer_values(self):
        counter = LapCounter(gate())
        self.assertIsNone(counter.status(0.)['current_lap_time_s'])
        counter.update(0., 0., 1., 0., 0., 0.)
        counter.update(.5, 0., 1., 0., .25, 2.)
        self.assertEqual(counter.status(1.)['current_lap_time_s'], .75)
        self.assertIsNone(counter.status(1.)['last_lap_time_s'])

    def test_hud_metrics_are_readable_without_carla(self):
        path = Path(__file__).resolve().parents[1] / (
            'Simulator/Bridge/src/ros_apps/carla_telemetry/carla_telemetry/manual_control.py')
        tree = ast.parse(path.read_text(encoding='utf-8'))
        func = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                    and node.name == 'run_metric_lines')
        namespace = {'math': math}
        exec(compile(ast.Module(body=[func], type_ignores=[]), str(path), 'exec'), namespace)
        lines = namespace['run_metric_lines']
        self.assertEqual(lines({}), ['Laps: --', 'Current: --', 'Last: --', 'Best: --',
                                    'Cones hit: --', 'Collisions: --', 'Run: --',
                                    'Distance: --', 'Max: --', 'Avg: --'])
        self.assertEqual(lines(dict(available=True, lap_count=2, current_lap_time_s=0.,
                                    last_lap_time_s=65.123, best_lap_time_s=59.5,
                                    cone_hits_available=True, distinct_cones_hit=0,
                                    collision_events_available=True, total_collision_events=2,
                                    run_available=True, motion_complete=True, run_elapsed_s=75.,
                                    distance_m=123.4, max_speed_mps=10., avg_speed_mps=2.)),
                         ['Laps: 2', 'Current: 0:00.000', 'Last: 1:05.123',
                          'Best: 0:59.500', 'Cones hit: 0', 'Collisions: 2',
                          'Run: 1:15.000', 'Distance: 123.4 m', 'Max: 36.0 km/h', 'Avg: 7.2 km/h'])
        self.assertEqual(lines(dict(available=False, lap_count=2,
                                    cone_hits_available=True, distinct_cones_hit=3))[4], 'Cones hit: 3')


class RunMetricTests(unittest.TestCase):
    def test_motion_simulation_time_and_stationary(self):
        motion = RunMotion()
        self.assertFalse(motion.status()['run_available'])
        motion.update(0., 0., 0., 10., 0.)
        motion.update(1., 0., 0., 10.5, 2.)
        motion.update(1., 1., 0., 11., 2.)
        motion.update(1., 1., 0., 11.5, 0.)
        result = motion.status()
        self.assertEqual(result['run_elapsed_s'], 1.5)
        self.assertEqual(result['distance_m'], 2.)
        self.assertEqual(result['max_speed_mps'], 2.)
        self.assertAlmostEqual(result['avg_speed_mps'], 2./1.5)
        self.assertTrue(result['motion_complete'])

    def test_motion_discontinuity_is_partial_and_does_not_add_teleport(self):
        motion = RunMotion()
        motion.update(0., 0., 0., 0., 0.)
        motion.update(1., 0., 0., .5, 2.)
        motion.update(100., 0., 0., 1., 0.)
        motion.missing()
        motion.update(101., 0., 0., 2., 0.)
        motion.update(102., 0., 0., 2.5, 2.)
        result = motion.status()
        self.assertEqual(result['run_elapsed_s'], 2.5)
        self.assertEqual(result['distance_m'], 2.)
        self.assertEqual(result['observed_motion_time_s'], 1.)
        self.assertEqual(result['avg_speed_mps'], 2.)
        self.assertFalse(result['motion_complete'])
        motion.missing()
        self.assertEqual(motion.status(3.)['run_elapsed_s'], 3.)
        self.assertEqual(motion.status(3.)['distance_m'], 2.)

    def test_total_contacts_without_cones_and_explicit_reset(self):
        hits = RunConeHits()
        hits.observe_clock(100)
        self.assertTrue(hits.configure({}, None, 'a', 42))
        for actor, stamp in ((0, 101), (9, 101), (9, 101), (9, 102)):
            hits.observe(actor, stamp)
        result = hits.status(True)
        self.assertEqual(result['total_collision_events'], 3)
        self.assertFalse(result['cone_hits_available'])
        hits.observe_clock(102)
        self.assertFalse(hits.configure({}, None, 'a', 42))
        self.assertEqual(hits.status(True)['total_collision_events'], 3)
        self.assertTrue(hits.configure({}, None, 'b', 42))
        hits.observe(9, 102)
        self.assertEqual(hits.status(True)['total_collision_events'], 0)
        hits.observe(9, 103)
        self.assertEqual(hits.status(True)['total_collision_events'], 1)

    def test_lap_history_csv_preserves_previous_run(self):
        driver = LapTests()
        driver.setUp()
        driver.circuit()
        driver.circuit()
        history = driver.counter.status(driver.t)['lap_history']
        self.assertEqual([row['lap_number'] for row in history], [1, 2])
        self.assertAlmostEqual(history[-1]['lap_time_s'], driver.counter.last)
        self.assertGreater(history[-1]['completed_sim_time_s'], history[0]['completed_sim_time_s'])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            first = path / 'lap-history-old.csv'
            export_lap_history(first, history)
            export_lap_history(path / 'lap-history-new.csv', [])
            with first.open(newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual([row['lap_number'] for row in rows], ['1', '2'])
            self.assertAlmostEqual(float(rows[1]['lap_time_s']), driver.counter.last)

    def test_reset_marker_invalidates_stale_status_without_a_gate(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            session = {'log': tmp, 'state': str(path/'course.json'), 'hero_actor_id': 42}
            out = path/'lap-status.json'
            status = dict(available=False, run_available=True, gate_id=None, hero_id=42,
                          reset_id=None, updated_monotonic=time.monotonic())
            out.write_text(json.dumps(status))
            self.assertTrue(read_lap_status(session)['run_available'])
            reset = path/'run-reset.json'
            reset.write_text(json.dumps({'id': 'new-run'}))
            self.assertEqual(read_reset_id(reset), 'new-run')
            self.assertFalse(read_lap_status(session)['available'])
            status['reset_id'] = 'new-run'
            out.write_text(json.dumps(status))
            self.assertTrue(read_lap_status(session)['run_available'])


class ObserverIntegrationTests(unittest.TestCase):
    """Exercise the real main loop with synthetic CARLA/ROS modules only."""

    def test_main_loop_publishes_and_resets_without_ticking_or_driving(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            state = root/'course.json'
            state.write_text(json.dumps(dict(map_ready=True, created_at='course', lap_gate=gate(),
                actors=[dict(id=7, role_name='asurt_cone_fixture_blue', type_id='static.prop.mesh')])))
            (root/'session.json').write_text(json.dumps({'hero_actor_id': 42}))
            cfg = root/'bridge.yaml'
            cfg.write_text('{}')
            queue = []
            status = []
            counts = []
            paths = []
            subscriptions = {}
            world_index = 0
            clock = lambda n: NS(sec=0, nanosec=n)
            class Message:
                def __init__(self, **kwargs):
                    self.__dict__.update(kwargs)
            class Node:
                def create_publisher(self, kind, topic, qos):
                    return NS(publish=lambda msg: (status if topic.endswith('lap_status') else counts).append(msg.data))
                def create_subscription(self, kind, topic, callback, qos):
                    subscriptions[topic] = callback
                def count_publishers(self, topic):
                    return 1
                def destroy_node(self):
                    pass
                def get_logger(self):
                    return NS(warning=lambda msg: None)
            node = Node()
            def wait_for_tick(timeout):
                nonlocal world_index
                world_index += 1
                i = world_index
                if i == 4:
                    (root/'run-reset.json').write_text(json.dumps({'id': 'new-run'}))
                queue.append(('/clock', NS(clock=clock(i*100))))
                if i in (2, 3, 4, 5):
                    for other in (7, 7, 9):
                        queue.append(('/sim/feedback/collision', NS(
                            other_actor_id=other, header=NS(stamp=clock(i*100)))))
                # Existing hero snapshot, no world tick or mutation methods.
                loc = NS(x=(i-1)*.5, y=0., z=1.)
                hero = NS(get_transform=lambda: NS(location=loc, rotation=NS(yaw=0.)),
                          get_velocity=lambda: NS(length=lambda: 2.))
                return NS(timestamp=NS(elapsed_seconds=(i-1)*.25), frame=i,
                          find=lambda ident: hero if ident == 42 else None)
            def spin_once(node, timeout_sec):
                if queue:
                    topic, message = queue.pop(0)
                    subscriptions[topic](message)
            carla = NS(Client=lambda *args: NS(set_timeout=lambda timeout: None,
                                             get_world=lambda: NS(wait_for_tick=wait_for_tick)))
            ros = NS(init=lambda: None, create_node=lambda name: node, ok=lambda: world_index < 5,
                     spin_once=spin_once, try_shutdown=lambda: None)
            qos = NS(QoSProfile=lambda **kwargs: kwargs,
                     DurabilityPolicy=NS(TRANSIENT_LOCAL=1), ReliabilityPolicy=NS(BEST_EFFORT=1))
            modules = {'carla': carla, 'rclpy': ros, 'rclpy.qos': qos,
                       'yaml': NS(safe_load=lambda text: {}, YAMLError=ValueError),
                       'carla_msgs.msg': NS(CarlaCollisionEvent=Message),
                       'rosgraph_msgs.msg': NS(Clock=Message),
                       'std_msgs.msg': NS(String=Message, UInt32=Message)}
            env = dict(ASURT_CONE_STATE=str(state), ASURT_SESSION_LOG=str(root),
                       ASURT_CARLA_HOST='fixture.invalid', ASURT_CARLA_PORT='0',
                       ASURT_BRIDGE_CONFIG=str(cfg))
            with patch.dict(sys.modules, modules), patch.dict(os.environ, env):
                lap_counter.main()
            reports = [json.loads(entry) for entry in status]
            self.assertEqual(len(reports), 5)
            self.assertEqual([r['total_collision_events'] for r in reports], [0, 2, 4, 0, 2])
            self.assertEqual([r['distinct_cones_hit'] for r in reports], [0, 1, 1, 0, 1])
            self.assertEqual(reports[0]['run_id'], reports[2]['run_id'])
            self.assertNotEqual(reports[2]['run_id'], reports[3]['run_id'])
            self.assertEqual(reports[3]['run_id'], reports[4]['run_id'])
            self.assertEqual(reports[3]['reset_id'], 'new-run')
            self.assertEqual(reports[3]['distance_m'], 0.)
            self.assertEqual(reports[4]['distance_m'], .5)
            self.assertEqual(reports[4]['run_elapsed_s'], .25)
            self.assertEqual(len(list(root.glob('lap-history-*.csv'))), 2)
            self.assertEqual(json.loads((root/'lap-status.json').read_text()), reports[-1])
            self.assertEqual(counts, [0]*5)

    def test_manager_reset_contract_without_tk_or_carla(self):
        manager = Path(__file__).resolve().parents[1]/'Tools/Control Center/control_center.py'
        tree = ast.parse(manager.read_text(encoding='utf-8'))
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ControlCenter')
        fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'reset_run')
        ns = dict(Path=Path, tempfile=tempfile, json=json, uuid4=uuid4,
                  messagebox=NS(askyesno=lambda *a, **k: True))
        exec(compile(ast.Module(body=[fn], type_ignores=[]), str(manager), 'exec'), ns)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            active = dict(log=tmp, phase='ready')
            fake = NS(active_session=lambda: active, root=None,
                      info=NS(set=lambda msg: self.fail(msg)))
            ns['reset_run'](fake)
            first = read_reset_id(root/'run-reset.json')
            self.assertTrue(first)
            ns['reset_run'](fake)
            self.assertNotEqual(first, read_reset_id(root/'run-reset.json'))


    def test_manager_export_contract_and_path_containment(self):
        manager = Path(__file__).resolve().parents[1]/'Tools/Control Center/control_center.py'
        tree = ast.parse(manager.read_text(encoding='utf-8'))
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ControlCenter')
        fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'show_run_history')
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            session_dir = root/'session'
            session_dir.mkdir()
            source = session_dir/'lap-history-fixture.csv'
            export_lap_history(source, [dict(lap_number=1, lap_time_s=5.,
                                              completed_sim_time_s=6.)])
            destination = root/'export.csv'
            status = {'lap_history_csv': str(source)}
            actions = []
            ns = dict(Path=Path, json=json, shutil=shutil,
                      read_lap_status=lambda active: status,
                      filedialog=NS(asksaveasfilename=lambda **kw: str(destination)),
                      messagebox=NS(showerror=lambda *a, **kw: self.fail(str(a))))
            exec(compile(ast.Module(body=[fn], type_ignores=[]), str(manager), 'exec'), ns)
            fake = NS(active_session=lambda: {'log': str(session_dir)},
                      show_text=lambda *args: None,
                      button=lambda window, title, action: (
                          actions.append(action) or NS(pack=lambda **kw: None)))
            ns['show_run_history'](fake)
            self.assertEqual(len(actions), 1)
            actions.pop()()
            self.assertEqual(destination.read_bytes(), source.read_bytes())
            status['lap_history_csv'] = str(destination)
            ns['show_run_history'](fake)
            self.assertEqual(actions, [])


if __name__ == '__main__':
    unittest.main()
