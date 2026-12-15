"""Invisible, read-only lap observer. The bridge remains the only tick owner."""
import csv
import json
import math
import os
from pathlib import Path
import time
from uuid import uuid4


def read_course(path):
    try:
        state = json.loads(Path(path).read_text())
        return state if isinstance(state, dict) else {}
    except (OSError, ValueError, TypeError):
        return {}


def gate_from_state(state):
    gate = state.get('lap_gate') if state.get('map_ready') else None
    if (not isinstance(gate, dict) or not isinstance(gate.get('id'), str)
            or type(gate.get('hero_id')) is not int
            or not all(type(gate.get(k)) in (int, float) and math.isfinite(gate[k])
                       for k in ('x', 'y', 'z', 'yaw_deg', 'width_m'))
            or not 2.7 <= gate['width_m'] <= 15.):
        return None
    return gate


def read_gate(path):
    return gate_from_state(read_course(path))


def read_reset_id(path):
    """An atomic, session-local reset request; repeated IDs are idempotent."""
    token = read_course(path).get('id')
    return token if isinstance(token, str) and token.strip() else None


def physical_cone_ids(state):
    """Only importer-owned physical actors, never virtual FakeMAP/SLAM IDs."""
    actors = state.get('actors')
    if state.get('map_ready') is not True or not isinstance(actors, list):
        return set()
    return {a['id'] for a in actors if isinstance(a, dict)
            and type(a.get('id')) is int and a['id'] > 0
            and isinstance(a.get('role_name'), str)
            and a['role_name'].startswith('asurt_cone_')
            and isinstance(a.get('type_id'), str)
            and a['type_id'].startswith('static.prop.')}


def collision_config(config):
    """Mirror the bridge's configured collision topic and sensor enable flag."""
    ros = config.get('ros2', {})
    suffix = ros.get('topics', {}).get('feedback_collision', 'feedback/collision')
    namespace = ros.get('namespace', 'sim').strip('/')
    topic = suffix if suffix.startswith('/') else '/' + '/'.join(
        part for part in (namespace, suffix) if part)
    return config.get('collision', {}).get('enabled', True) is True, topic


class RunConeHits:
    """Track unique contacts (one actor/stamp) and unique physical cones.

    Bridge collision stamps and /clock share the same epoch. Exclude events
    stamped at/before the last observed clock at a reset. The bridge does
    not provide a contact UUID, so same-actor same-stamp reports coalesce.
    """
    def __init__(self):
        self.generation = None
        self.owned = set()
        self.hit = set()
        self.events = set()
        self.clock = None
        self.cutoff = None

    def configure(self, state, gate, reset_id=None, hero_id=None, force=False):
        owned = physical_cone_ids(state)
        gate_identity = tuple(gate.get(key) for key in (
            'id', 'hero_id', 'x', 'y', 'z', 'yaw_deg', 'width_m')) if gate else None
        generation = (state.get('created_at'), gate_identity,
                      hero_id if hero_id is not None else (gate or {}).get('hero_id'),
                      frozenset(owned), reset_id)
        if force or generation != self.generation:
            self.generation = generation
            self.owned = owned
            self.hit.clear()
            self.events.clear()
            self.cutoff = self.clock
            return True
        return False

    def observe_clock(self, stamp_ns):
        if stamp_ns <= 0:
            return
        if self.clock is not None and stamp_ns < self.clock:
            # A clock rewind makes any old contacts incomparable.
            self.hit.clear()
            self.events.clear()
            self.cutoff = stamp_ns
        self.clock = stamp_ns
        if self.cutoff is None:
            self.cutoff = stamp_ns

    def observe(self, actor_id, stamp_ns):
        if self.generation is None or self.cutoff is None or stamp_ns <= self.cutoff:
            return
        event = (actor_id, stamp_ns)
        if event in self.events:
            return
        self.events.add(event)
        if actor_id in self.owned:
            self.hit.add(actor_id)

    def status(self, publisher_ready):
        collision_available = bool(self.generation is not None and
                                   self.clock is not None and publisher_ready)
        available = bool(self.owned and collision_available)
        return {'collision_events_available': collision_available,
                'total_collision_events': len(self.events) if collision_available else None,
                'cone_hits_available': available,
                'distinct_cones_hit': len(self.hit) if available else None,
                'hit_cone_actor_ids': sorted(self.hit) if available else []}


class RunMotion:
    """Observe planar distance and speed using simulation samples only.

    Elapsed includes stopped time. Average is travelled distance / valid
    observed simulation time; no wall time, teleport jumps or missing
    intervals are added to distance. A discontinuity marks the run partial.
    """
    def __init__(self):
        self.previous = None
        self.start = None
        self.latest = None
        self.distance = 0.
        self.observed_time = 0.
        self.max_speed = 0.
        self.complete = True

    def missing(self):
        if self.start is not None:
            self.complete = False
        self.previous = None

    def update(self, x, y, z, stamp, speed):
        if not all(math.isfinite(n) for n in (x, y, z, stamp, speed)) or speed < 0:
            self.missing()
            return
        if self.latest is not None and stamp <= self.latest:
            if stamp < self.latest:
                self.missing()
            return
        old = self.previous
        self.previous = (x, y, z, stamp, speed)
        if self.start is None:
            self.start = stamp
        self.latest = stamp
        self.max_speed = max(self.max_speed, speed)
        if old is None:
            return
        px, py, pz, pt, ps = old
        dt = stamp - pt
        delta = math.hypot(x-px, y-py)
        if dt > 1 or delta > max(1.5, (max(speed, ps)+4)*dt) or abs(z-pz) > 2:
            self.complete = False
            return
        self.distance += delta
        self.observed_time += dt

    def status(self, stamp=None):
        available = self.start is not None
        elapsed = max(self.latest, stamp) - self.start if available and stamp is not None else (
            self.latest-self.start if available else None)
        return {'run_available': available,
                'motion_complete': self.complete if available else False,
                'run_elapsed_s': elapsed,
                'observed_motion_time_s': self.observed_time if available else None,
                'distance_m': self.distance if available else None,
                'max_speed_mps': self.max_speed if available else None,
                'avg_speed_mps': (self.distance/self.observed_time if self.observed_time > 0 else
                                  0. if available else None)}


def export_lap_history(path, history):
    """Write a session-local per-run CSV atomically, preserving earlier runs."""
    path = Path(path)
    temporary = path.with_suffix('.tmp')
    with temporary.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=(
            'lap_number', 'lap_time_s', 'completed_sim_time_s'))
        writer.writeheader()
        writer.writerows(history)
    temporary.replace(path)


def read_lap_status(session):
    if not session:
        return {'available': False, 'reason': 'no_session'}
    try:
        course = read_course(session['state'])
        gate = gate_from_state(course)
        status = json.loads((Path(session['log']) / 'lap-status.json').read_text())
        if (not 0 <= time.monotonic() - status['updated_monotonic'] <= 3 or
                status.get('gate_id') != (gate or {}).get('id') or
                status.get('hero_id') != session.get('hero_actor_id') or
                ('track_generation' in status and
                 status['track_generation'] != course.get('created_at')) or
                status.get('reset_id') != read_reset_id(Path(session['log']) / 'run-reset.json')):
            return {'available': False, 'reason': 'waiting_for_current_gate'}
        return status
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return {'available': False, 'reason': 'waiting_for_lap_observer'}


class LapCounter:
    def __init__(self, gate):
        self.gate = gate
        self.half = float(gate['width_m']) / 2
        self.angle = math.radians(gate['yaw_deg'])
        if not 1.35 <= self.half <= 7.5:
            raise ValueError('Invalid lap square width')
        self.previous = None
        self.count = 0
        self.distance = 0.
        self.armed = False
        self.departed = False
        self.entered = False
        self.started = None
        self.last = None
        self.best = None
        self.history = []
        self.invalid = False

    def local(self, x, y):
        dx, dy = x - self.gate['x'], y - self.gate['y']
        c, s = math.cos(self.angle), math.sin(self.angle)
        return c * dx + s * dy, -s * dx + c * dy

    def corners(self):
        c, s = math.cos(self.angle), math.sin(self.angle)
        return [(self.gate['x'] + c*x - s*y, self.gate['y'] + s*x + c*y)
                for x,y in ((-self.half,-self.half), (self.half,-self.half),
                            (self.half,self.half), (-self.half,self.half))]

    def update(self, x, y, z, yaw, stamp, speed):
        if not all(math.isfinite(n) for n in (x, y, z, yaw, stamp, speed)):
            self.invalid = True
            return
        u, v = self.local(x, y)
        old = self.previous
        if old is not None and stamp <= old[3]:
            if stamp < old[3]:
                self.invalid = True
            return
        self.previous = (u, v, z, stamp, speed)
        if old is None:
            # A placement must be observed inside the square before it is valid.
            self.invalid = self.invalid or abs(u) > self.half or abs(v) > self.half or abs(z-self.gate['z']) > 2
            return
        pu, pv, pz, pt, ps = old
        dt = stamp - pt
        if dt <= 0 or self.invalid:
            return
        delta = math.hypot(u-pu, v-pv)
        if dt > 1 or delta > max(1.5, (max(speed, ps)+4)*dt) or abs(z-pz) > 2:
            self.invalid = True  # teleport or lost observation: require fresh placement
            return
        if self.started is None and delta > .005 and speed >= .2:
            self.started = stamp
        self.distance += delta
        if u > self.half:
            self.departed = True
        if (self.departed and self.started is not None and self.distance >= max(20., 3*self.gate['width_m'])
                and stamp-self.started >= 3 and (abs(u) > self.half or abs(v) > self.half)):
            self.armed = True
        forward = u > pu and math.cos(math.radians(yaw-self.gate['yaw_deg'])) > .5
        def crosses(line):
            if not (forward and pu < line <= u):
                return None
            fraction = (line-pu)/(u-pu)
            lateral = pv + fraction*(v-pv)
            height = pz + fraction*(z-pz)
            if abs(lateral) <= self.half and abs(height-self.gate['z']) <= 2:
                return pt + fraction*dt
            return None
        if self.armed and crosses(-self.half) is not None:
            self.entered = True
        crossing = crosses(0.)
        if self.armed and self.entered and crossing is not None and self.started is not None:
            self.count += 1
            self.last = crossing-self.started
            self.best = self.last if self.best is None else min(self.best, self.last)
            self.history.append({'lap_number': self.count, 'lap_time_s': self.last,
                                 'completed_sim_time_s': crossing})
            self.started = crossing
            self.distance = 0.
            self.armed = self.entered = self.departed = False
        elif abs(v) > self.half or u < -self.half or u > self.half or u < pu:
            self.entered = False

    def status(self, stamp):
        return {'available': not self.invalid, 'reason': 'reposition_required' if self.invalid else 'ready',
                'gate_id': self.gate['id'], 'hero_id': self.gate['hero_id'], 'gate': self.gate,
                'lap_count': self.count, 'armed': self.armed and not self.invalid,
                'lap_history': list(self.history),
                'last_lap_time_s': self.last, 'best_lap_time_s': self.best,
                'current_lap_time_s': None if self.started is None else max(0., stamp-self.started)}


def main():
    import carla
    import rclpy
    import yaml
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from carla_msgs.msg import CarlaCollisionEvent
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String, UInt32

    state = Path(os.environ['ASURT_CONE_STATE'])
    output = Path(os.environ['ASURT_SESSION_LOG']) / 'lap-status.json'
    client = carla.Client(os.environ['ASURT_CARLA_HOST'], int(os.environ['ASURT_CARLA_PORT']))
    client.set_timeout(8.)
    world = client.get_world()
    rclpy.init()
    node = rclpy.create_node('asurt_lap_counter')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status_pub = node.create_publisher(String, '/sim/feedback/lap_status', qos)
    count_pub = node.create_publisher(UInt32, '/sim/feedback/lap_count', qos)
    gate = counter = None
    course = {}
    motion = RunMotion()
    reset_path = output.parent / 'run-reset.json'
    run_id = None
    history_path = None
    exported_count = None
    last_stamp = None
    hits = RunConeHits()
    callback_count = 0

    def stamp_ns(stamp):
        return stamp.sec * 1000000000 + stamp.nanosec

    def on_clock(msg):
        nonlocal callback_count
        callback_count += 1
        hits.observe_clock(stamp_ns(msg.clock))

    def on_collision(msg):
        nonlocal callback_count
        callback_count += 1
        hits.observe(msg.other_actor_id, stamp_ns(msg.header.stamp))

    collision_enabled, collision_topic = False, '/sim/feedback/collision'
    try:
        cfg = Path(os.environ.get('ASURT_BRIDGE_CONFIG', output.parent / 'carla_interface_config.yaml'))
        collision_enabled, collision_topic = collision_config(yaml.safe_load(cfg.read_text()))
    except (OSError, ValueError, TypeError, AttributeError, yaml.YAMLError) as exc:
        node.get_logger().warning(f'Collision configuration unavailable: {exc}')
    node.create_subscription(Clock, '/clock', on_clock,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    if collision_enabled:
        node.create_subscription(CarlaCollisionEvent, collision_topic, on_collision, 50)
    version = object()
    last_publish = 0.
    previous = None
    session_hero_id = int(json.loads((output.parent / 'session.json').read_text()).get('hero_actor_id', 0))
    try:
        while rclpy.ok():
            frame = world.wait_for_tick(8.)
            stamp = frame.timestamp.elapsed_seconds
            # Drain existing ROS data before changing generations. The bridge
            # remains the sole tick owner. Bound work even during contact bursts.
            for _ in range(64):
                before = callback_count
                rclpy.spin_once(node, timeout_sec=0.)
                if callback_count == before:
                    break
            try:
                stat = state.stat()
                changed = (stat.st_ino, stat.st_mtime_ns)
            except OSError:
                changed = None
            if changed != version or previous is None:
                version = changed
                course = read_course(state)
            new = gate_from_state(course)
            hero_id = new['hero_id'] if new else session_hero_id
            reset_id = read_reset_id(reset_path)
            rewound = last_stamp is not None and stamp < last_stamp
            last_stamp = stamp
            if hits.configure(course, new, reset_id, hero_id, force=rewound) or new != gate:
                gate = new
                counter = LapCounter(gate) if gate else None
                motion = RunMotion()
                run_id = uuid4().hex
                history_path = output.parent / f'lap-history-{run_id}.csv'
                exported_count = None
            hero = frame.find(hero_id)
            if hero is None:
                motion.missing()
                if counter:
                    counter.invalid = True
            else:
                tf = hero.get_transform()
                speed = hero.get_velocity().length()
                motion.update(tf.location.x, tf.location.y, tf.location.z, stamp, speed)
                if counter:
                    counter.update(tf.location.x, tf.location.y, tf.location.z, tf.rotation.yaw,
                                   stamp, speed)
            if counter:
                result = counter.status(stamp)
            else:
                result = {'available': False, 'reason': 'place_car_at_track_start', 'gate_id': None,
                          'hero_id': hero_id, 'lap_count': 0, 'lap_history': [],
                          'current_lap_time_s': None, 'last_lap_time_s': None,
                          'best_lap_time_s': None}
            if exported_count != len(result['lap_history']):
                try:
                    export_lap_history(history_path, result['lap_history'])
                    exported_count = len(result['lap_history'])
                except OSError as exc:
                    node.get_logger().warning(f'Lap history export failed: {exc}')
            result.update(motion.status(stamp))
            result.update(hits.status(collision_enabled and node.count_publishers(collision_topic) > 0),
                          track_generation=course.get('created_at'), run_id=run_id,
                          reset_id=reset_id,
                          lap_history_csv=str(history_path) if exported_count == len(result['lap_history']) else None)
            now = time.monotonic()
            identity = (result['gate_id'], result['available'], result['lap_count'],
                        result['track_generation'], result['cone_hits_available'],
                        result['distinct_cones_hit'], result['run_id'],
                        result['total_collision_events'], result['motion_complete'],
                        result['run_available'])
            if identity != previous or now-last_publish >= .2:
                result.update(updated_monotonic=now, frame=frame.frame, simulation_time_s=stamp)
                temporary = output.with_suffix('.tmp')
                temporary.write_text(json.dumps(result, allow_nan=False))
                temporary.replace(output)
                status_pub.publish(String(data=json.dumps(result, allow_nan=False)))
                count_pub.publish(UInt32(data=result['lap_count'] if result['available'] else 0))
                previous, last_publish = identity, now
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
