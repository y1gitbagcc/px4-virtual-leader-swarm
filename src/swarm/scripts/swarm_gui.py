#!/usr/bin/env python3
"""Swarm UI server: streams ROS topics to the browser and takes commands from it.

  ROS_DOMAIN_ID=10 ros2 run swarm swarm_gui.py            ->  http://localhost:8080

It joins the swarm through a Zenoh bridge (/swarm/* topics only). By default it is reachable ONLY
from this computer; since it can send commands, be careful when opening it with --host.
"""
import argparse
import json
import math
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

import rclpy
from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import get_package_prefix
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from swarm_msgs.msg import DroneState, SlotTable, SwarmCommand, VlState

FORMATIONS = ('square', 'arrow', 'line')
MEMBERSHIP = ('TEKIL', 'KATILIYOR', 'UYE', 'AYRILIYOR')
MIN_ALTITUDE = 8.0


class Collector(Node):
    def __init__(self):
        super().__init__('swarm_gui')
        best_effort = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.lock = threading.Lock()
        self.drones = {}      # id -> (message, receive time)
        self.leaders = {}     # id -> (message, receive time)
        self.table = None
        self.spawned = {}   # drone number -> start time (added from the UI, not visible yet)
        self.create_subscription(DroneState, '/swarm/drone_state', self.on_drone, best_effort)
        self.create_subscription(VlState, '/swarm/vl_state', self.on_leader, best_effort)
        self.create_subscription(SlotTable, '/swarm/slot_table', self.on_table, reliable)
        self.command_pub = self.create_publisher(SwarmCommand, '/swarm/command', reliable)

    def on_drone(self, m):
        with self.lock:
            self.drones[m.drone_id] = (m, time.monotonic())

    def on_leader(self, m):
        with self.lock:
            self.leaders[m.drone_id] = (m, time.monotonic())

    def on_table(self, m):
        with self.lock:
            old = self.table
            # for display: newest version; at the same version the earlier apply_time (close to the drones' ordering)
            if old is None or m.version > old.version or (m.version == old.version and m.apply_time <= old.apply_time):
                self.table = m

    def send(self, drone, command, target=(0.0, 0.0, 0.0), formation=''):
        msg = SwarmCommand()
        msg.stamp = time.time()   # formation commands: the newest stamp wins
        msg.drone_id = drone
        msg.command = command
        msg.target = [float(v) for v in target]
        msg.formation = formation
        self.command_pub.publish(msg)

    def snapshot(self):
        now_mono, now = time.monotonic(), time.time()
        with self.lock:
            drones = dict(self.drones)
            leaders = dict(self.leaders)
            table = self.table
        out = {'time': now, 'drones': [], 'leader': None, 'table': None, 'min_separation': None,
               'can_add': bool(ARGS.sim_run_dir)}

        fresh_all = [(i, m, t) for i, (m, t) in sorted(leaders.items()) if now_mono - t < 1.0]
        contributors = {i for i, m, _ in fresh_all if m.swarm}
        fresh = [x for x in fresh_all if x[0] in contributors] or fresh_all   # SWARM VL first
        yaw = 0.0
        if fresh:
            _, m, t = fresh[0]
            age = min(max(now_mono - t, 0.0), 1.0)
            p = [m.position[k] + m.velocity[k] * age + 0.5 * m.acceleration[k] * age * age for k in range(3)]
            yaw = m.yaw + m.yaw_rate * age
            out['leader'] = {'position': p, 'yaw': yaw,
                             'mission_time': now - m.t0 if m.t0 > 0 else None, 'source': fresh[0][0],
                             'contributors': sorted(contributors)}
        if table is not None:
            goals = {int(i): list(table.offsets[3 * k:3 * k + 3]) for k, i in enumerate(table.ids)}
            mt = out['leader']['mission_time'] if out['leader'] else None
            out['table'] = {'settling': mt is not None and mt < table.apply_time + ARGS.transition,
                            'version': int(table.version), 'proposer': int(table.proposer),
                            'formation': table.formation, 'manual': bool(table.manual),
                            'apply_time': table.apply_time, 'ids': [int(i) for i in table.ids]}
        c, s = math.cos(yaw), math.sin(yaw)
        for i, (m, t) in sorted(drones.items()):
            age = now_mono - t
            if age > 5.0:
                continue
            pos = [m.position[k] + m.velocity[k] * min(age, 1.0) for k in range(3)]
            d = {'id': int(i), 'position': pos, 'velocity': list(m.velocity), 'age': age,
                 'membership': MEMBERSHIP[m.membership], 'armed': bool(m.armed),
                 'ready': bool(m.ready), 'returning': bool(m.returning),
                 'table_version': int(m.table_version), 'table_hash': int(m.table_hash), 'speed': math.hypot(m.velocity[0], m.velocity[1]),
                 'slot': None, 'slot_error': None, 'vl_swarm': int(i) in contributors}
            if out['leader'] and out['table'] and i in goals and m.membership in (1, 2, 3):
                o, lp = goals[i], out['leader']['position']
                d['slot'] = [lp[0] + c * o[0] - s * o[1], lp[1] + s * o[0] + c * o[1], lp[2] + o[2]]
                d['slot_error'] = math.dist(pos, d['slot'])
            out['drones'].append(d)
        # nearest neighbour and smallest separation (airborne drones only)
        air = [d for d in out['drones'] if d['position'][2] < -2.0 and d['age'] < 1.0]
        for d in out['drones']:
            others = [math.dist(d['position'], o['position']) for o in air if o['id'] != d['id']]
            d['nearest'] = min(others) if others and d in air else None
        sep = [d['nearest'] for d in air if d['nearest'] is not None]
        out['min_separation'] = min(sep) if sep else None
        out['returning'] = any(d['returning'] for d in out['drones'])
        # Distributed consistency: do the drones with fresh broadcasts know the same table?
        groups = {}
        for d in out['drones']:
            if d['table_hash'] and d['age'] < 2.0:
                groups.setdefault((d['table_version'], d['table_hash']), []).append(d['id'])
        biggest = max(groups.values(), key=len) if groups else []
        out['table_agree'] = {'agree': len(biggest), 'total': sum(len(v) for v in groups.values()),
                              'versions': sorted({k[0] for k in groups})}
        return out


def validate(body):
    """Validate a command from the browser; returns (drone, command, target, formation) or raises ValueError."""
    kind = body.get('type')
    if kind in ('join', 'leave', 'goto'):
        drone = body.get('drone')
        if not isinstance(drone, int) or not 1 <= drone <= 255:
            raise ValueError('invalid drone')
        if kind == 'join':
            return drone, SwarmCommand.JOIN, (0, 0, 0), ''
        if kind == 'leave':
            return drone, SwarmCommand.LEAVE, (0, 0, 0), ''
        t = body.get('target')
        if (not isinstance(t, list) or len(t) != 3 or
                not all(isinstance(v, (int, float)) and math.isfinite(v) for v in t)):
            raise ValueError('target must be 3 numbers')
        if abs(t[0]) > 2000 or abs(t[1]) > 2000 or not MIN_ALTITUDE <= t[2] <= 120:
            raise ValueError(f'target out of bounds (altitude {MIN_ALTITUDE:.0f}-120 m)')
        return drone, SwarmCommand.GOTO, t, ''
    if kind == 'return_home':
        return 0, SwarmCommand.RETURN_HOME, (0, 0, 0), ''
    if kind == 'formation':
        name = body.get('formation')
        if name == 'auto':
            return 0, SwarmCommand.AUTO_FORMATION, (0, 0, 0), ''
        if name not in FORMATIONS:
            raise ValueError('unknown formation')
        return 0, SwarmCommand.SET_FORMATION, (0, 0, 0), name
    raise ValueError('unknown command')


MAX_DRONE_ID = 90   # technical limit: the ROS domain 10+number must stay <= 100. There is no other artificial limit.
PENDING_TIMEOUT = 120.0


def pick_free_id(used):
    """Smallest unused drone number (fills gaps)."""
    n = 1
    while n in used:
        n += 1
    return n



def add_drone(node):
    """Add a drone to the simulation (only with --sim-run-dir); the server picks the id."""
    if not ARGS.sim_run_dir:
        raise ValueError('this UI is not attached to a simulation')
    snap = node.snapshot()
    if snap['returning']:
        raise ValueError('mission ended, cannot add a drone')
    with node.lock:
        now = time.monotonic()
        # In use: visible drones + started but not yet visible + the px4_<i> directories of this run
        node.spawned = {i: t for i, t in node.spawned.items() if i not in node.drones and now - t < PENDING_TIMEOUT}
        used = set(node.drones) | set(node.spawned)
        try:
            for name in os.listdir(ARGS.sim_run_dir):
                if name.startswith('px4_') and name[4:].isdigit():
                    used.add(int(name[4:]) + 1)
        except OSError:
            raise ValueError('cannot read the simulation directory')
        nxt = pick_free_id(used)
        if nxt > MAX_DRONE_ID:
            raise ValueError(f'drone number cannot exceed {MAX_DRONE_ID} (ROS domain limit)')
        node.spawned[nxt] = now
    script = os.path.join(get_package_prefix('swarm'), 'lib', 'swarm', 'sitl_add_drone.sh')
    subprocess.Popen(['bash', script, str(nxt), ARGS.sim_run_dir], start_new_session=True,
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return nxt


def make_handler(node, page, port):
    allowed_hosts = {f'localhost:{port}', f'127.0.0.1:{port}'}

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def trusted(self):
            host = self.headers.get('Host', '')
            if not ARGS.allow_any_host and host not in allowed_hosts:
                return False   # DNS rebinding
            return True

        def reply(self, code, body, content_type='application/json'):
            data = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if not self.trusted():
                return self.reply(403, '{"error":"host"}')
            path = urlsplit(self.path).path   # ignore query parameters such as ?poll=1
            if path in ('/', '/index.html'):
                return self.reply(200, page, 'text/html; charset=utf-8')
            if path == '/state':
                return self.reply(200, json.dumps(node.snapshot()))
            if path == '/events':
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                try:
                    while True:
                        self.wfile.write(f'data: {json.dumps(node.snapshot())}\n\n'.encode())
                        self.wfile.flush()
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            self.reply(404, '{"error":"not found"}')

        def do_POST(self):
            # CSRF: requests from other sites carry an Origin; a custom header is required
            origin = self.headers.get('Origin')
            if (not self.trusted() or self.headers.get('X-Swarm-GUI') != '1' or
                    (origin and origin.split('//')[-1] not in allowed_hosts and not ARGS.allow_any_host)):
                return self.reply(403, '{"error":"forbidden"}')
            if urlsplit(self.path).path == '/api/add_drone':
                try:
                    nxt = add_drone(node)
                except ValueError as e:
                    return self.reply(400, json.dumps({'error': str(e)}))
                node.get_logger().info(f'adding drone {nxt}')
                return self.reply(200, json.dumps({'ok': True, 'drone': nxt}))
            if urlsplit(self.path).path != '/api/command':
                return self.reply(404, '{"error":"not found"}')
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length < 4096:
                    raise ValueError('body size')
                drone, command, target, formation = validate(json.loads(self.rfile.read(length)))
            except (ValueError, json.JSONDecodeError) as e:
                return self.reply(400, json.dumps({'error': str(e)}))
            node.send(drone, command, target, formation)
            node.get_logger().info(f'command: drone={drone} command={command} target={list(target)} formation={formation}')
            self.reply(200, '{"ok":true}')

    return Handler


def main():
    global ARGS
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--transition', type=float, default=12.0,
                        help='mission.yaml transition value (s): slot error is shown dimmed during the transition')
    parser.add_argument('--sim-run-dir', default='', help='simulation run directory, enables "Add drone"')
    parser.add_argument('--allow-any-host', action='store_true',
                        help='disable the Host/Origin check (for a ground-station network)')
    ARGS, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Collector()
    page = open(os.path.join(get_package_share_directory('swarm'), 'gui', 'index.html'), 'rb').read()
    server = ThreadingHTTPServer((ARGS.host, ARGS.port), make_handler(node, page, ARGS.port))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'UI: http://{ARGS.host}:{ARGS.port}  (ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")})')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    server.shutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
