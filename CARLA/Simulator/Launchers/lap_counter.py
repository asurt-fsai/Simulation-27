"""Simulator-owned, read-only lap observer. The bridge remains the only tick owner."""
import json
import math
import os
from pathlib import Path
import time


def read_gate(path):
    try:
        state = json.loads(Path(path).read_text())
        gate = state.get('lap_gate') if state.get('map_ready') else None
        if (not isinstance(gate, dict) or not isinstance(gate.get('id'), str)
                or type(gate.get('hero_id')) is not int
                or not all(type(gate.get(k)) in (int, float) and math.isfinite(gate[k])
                           for k in ('x', 'y', 'z', 'yaw_deg', 'width_m'))
                or not 2.7 <= gate['width_m'] <= 15.):
            return None
        return gate
    except (OSError, ValueError, AttributeError, TypeError):
        return None


def read_lap_status(session):
    if not session:
        return {'available': False, 'reason': 'no_session'}
    try:
        gate = read_gate(session['state'])
        status = json.loads((Path(session['log']) / 'lap-status.json').read_text())
        if (not 0 <= time.monotonic() - status['updated_monotonic'] <= 3 or
                status.get('gate_id') != (gate or {}).get('id') or
                status.get('hero_id') != session.get('hero_actor_id')):
            return {'available': False, 'reason': 'waiting_for_current_gate'}
        return status
    except (OSError, ValueError, KeyError, TypeError):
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
            self.started = crossing
            self.distance = 0.
            self.armed = self.entered = self.departed = False
        elif abs(v) > self.half or u < -self.half or u > self.half or u < pu:
            self.entered = False

    def status(self, stamp):
        return {'available': not self.invalid, 'reason': 'reposition_required' if self.invalid else 'ready',
                'gate_id': self.gate['id'], 'hero_id': self.gate['hero_id'], 'gate': self.gate,
                'lap_count': self.count, 'armed': self.armed and not self.invalid,
                'last_lap_time_s': self.last, 'best_lap_time_s': self.best,
                'current_lap_time_s': None if self.started is None else max(0., stamp-self.started)}


def main():
    import carla
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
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
    version = None
    last_publish = last_draw = 0.
    previous = None
    hero_id = int(json.loads((output.parent / 'session.json').read_text()).get('hero_actor_id', 0))
    try:
        while rclpy.ok():
            frame = world.wait_for_tick(8.)
            stamp = frame.timestamp.elapsed_seconds
            try:
                stat = state.stat()
                changed = (stat.st_ino, stat.st_mtime_ns)
            except OSError:
                changed = None
            if changed != version or previous is None:
                version = changed
                new = read_gate(state)
                if new != gate:
                    gate = new
                    counter = LapCounter(gate) if gate else None
                    last_draw = 0.
            if counter:
                hero_id = gate['hero_id']
                hero = frame.find(hero_id)
                if hero is None:
                    counter.invalid = True
                else:
                    tf = hero.get_transform()
                    counter.update(tf.location.x, tf.location.y, tf.location.z, tf.rotation.yaw,
                                   stamp, hero.get_velocity().length())
                result = counter.status(stamp)
            else:
                result = {'available': False, 'reason': 'place_car_at_track_start', 'gate_id': None,
                          'hero_id': hero_id, 'lap_count': 0}
            now = time.monotonic()
            identity = (result['gate_id'], result['available'], result['lap_count'])
            if identity != previous or now-last_publish >= .2:
                result.update(updated_monotonic=now, frame=frame.frame, simulation_time_s=stamp)
                temporary = output.with_suffix('.tmp')
                temporary.write_text(json.dumps(result, allow_nan=False))
                temporary.replace(output)
                status_pub.publish(String(data=json.dumps(result, allow_nan=False)))
                count_pub.publish(UInt32(data=result['lap_count'] if result['available'] else 0))
                previous, last_publish = identity, now
            if counter and stamp-last_draw >= 1.:
                corners = [carla.Location(x=x, y=y, z=gate['z']+.04) for x,y in counter.corners()]
                try:
                    for a,b in zip(corners, corners[1:]+corners[:1]):
                        world.debug.draw_line(a,b,thickness=.05,color=carla.Color(0,255,110),life_time=1.5,persistent_lines=False)
                except RuntimeError as error:
                    print(f'Lap square visualization unavailable: {error}', flush=True)
                last_draw = stamp
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
