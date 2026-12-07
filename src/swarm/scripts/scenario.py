#!/usr/bin/env python3
"""Fault / behaviour scenarios in PX4 SITL. Starts its own simulation, injects the fault, and reports
the minimum separation (GUI data and Gazebo ground truth) plus the failsafe/membership log lines.

  ros2 run swarm scenario.py <name> [--out DIR] [--port 8099] [--cut 35]

Scenarios
  follower_crash  kill drone 1's formation_follower; formation changes; leave/join (leaderless table test)
  link_cut        freeze drone 3's Zenoh bridge for --cut seconds, then resume (rejoin / home)
  battery         drone 2's battery drains at 5 %/s (test parameter)
  gps_fail        drone 4 reports GPS failure (test parameter)
  leader_lost     kill drone 2's vl_fusion process (VL lost)
  end_mission     "end mission" command: every drone lands at its own takeoff point
  manual          gamepad control (synthetic /joy): enable, forward, yaw, release, GCS crash while moving, end mission
  clock           shift one drone clock (+0.3 s, -1.5 s); --gps-time enables the GNSS-UTC clock estimator
  partition       network split {1,2} | {3,4} for --cut s (messages across the split are dropped), formation change, heal
  partition_31    network split {1,2,3} | {4} for --cut s, formation change, heal
  delay           every incoming /swarm message delayed by 0.5, 1, 2 s
  loss            every incoming /swarm message dropped with probability 0.3, 0.6, 0.9

Only processes started here (own session) are signalled; nothing is killed by name.
"""
import argparse
import itertools
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import urllib.request

NUL = bytes([0])
ARGS = None
PROC = None
MIN_SEP = {'gui': 99.0, 'gazebo': 99.0, 'pair': None}


def log(*a):
    line = time.strftime('%H:%M:%S ') + ' '.join(str(x) for x in a)
    print(line, flush=True)
    with open(os.path.join(ARGS.out, 'scenario.log'), 'a') as f:
        f.write(line + '\n')


# ---------------------------------------------------------------- simulation
def start_sim():
    env = dict(os.environ, HEADLESS='1', EXTRA='0', GUI_OPEN='0', GUI_PORT=str(ARGS.port))
    if ARGS.gps_time:
        env['GPS_TIME'] = '1'
    env.pop('DURATION', None)
    env.pop('SIM_SECONDS', None)
    run = os.path.join(ARGS.out, 'run')
    cmd = f'exec ros2 run swarm sitl_swarm.sh {run}'
    return subprocess.Popen(['bash', '-c', cmd], env=env, start_new_session=True,
                            stdout=open(os.path.join(ARGS.out, 'sim.out'), 'w'), stderr=subprocess.STDOUT,
                            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))


def stop_sim():
    log('stopping simulation')
    try:
        os.killpg(PROC.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    for _ in range(30):
        if PROC.poll() is not None:
            return
        time.sleep(1)
    os.killpg(PROC.pid, signal.SIGKILL)


# ---------------------------------------------------------------- GUI API
def state():
    try:
        with urllib.request.urlopen(f'http://127.0.0.1:{ARGS.port}/state', timeout=2) as r:
            return json.load(r)
    except Exception:
        return None


def post(body):
    rq = urllib.request.Request(f'http://127.0.0.1:{ARGS.port}/api/command', json.dumps(body).encode(),
                                {'X-Swarm-GUI': '1', 'Content-Type': 'application/json'})
    try:
        urllib.request.urlopen(rq, timeout=3).read()
        log('command', body)
    except Exception as e:
        log('command FAILED', body, e)


def summary(s):
    if not s:
        return 'no data'
    ds = ' '.join(f"{d['id']}:{d['membership'][:3]}/v{d['table_version']}/{(d['slot_error'] or 0):.1f}"
                  f"/{-d['position'][2]:.0f}m" for d in s['drones'])
    tb, ag = s['table'] or {}, s['table_agree']
    sep = s['min_separation']
    mt = ((s['leader'] or {}).get('mission_time')) or 0
    return (f"mt={mt:.0f} table=v{tb.get('version')}/{tb.get('formation')} agree={ag['agree']}/{ag['total']} "
            f"sep={'-' if sep is None else round(sep, 1)} | {ds}")


def mission_time(s):
    return ((s or {}).get('leader') or {}).get('mission_time') or -999


def watch(seconds, tag):
    end, last = time.time() + seconds, 0
    while time.time() < end:
        if PROC.poll() is not None:
            log('simulation died')
            sys.exit(1)
        s = state()
        if s and s['min_separation'] is not None:
            MIN_SEP['gui'] = min(MIN_SEP['gui'], s['min_separation'])
            if PHASE:
                PHASE['sep'] = min(PHASE['sep'], s['min_separation'])
        if s and PHASE:
            for d in s['drones']:
                if d['membership'] == 'UYE' and d['slot_error'] is not None:
                    PHASE['slot'] = max(PHASE['slot'], d['slot_error'])
            ag = s['table_agree']
            if ag['total']:
                PHASE['disagree'] = max(PHASE['disagree'], ag['total'] - ag['agree'])   # kac dron cogunluktan farkli tablo biliyor
            PHASE['versions'].update(ag['versions'])
        if time.time() - last > 5:
            log(tag, summary(s))
            last = time.time()
        time.sleep(0.5)


def wait_mission_time(target, limit=400):
    end = time.time() + limit
    while time.time() < end:
        if mission_time(state()) >= target:
            return
        watch(2, 'wait')
    log('timeout waiting for takeoff')
    stop_sim()
    sys.exit(2)


# ---------------------------------------------------------------- fault injection
def find_process(match, drone):
    """PID of a process of drone N (own ROS_DOMAIN_ID) whose cmdline contains `match`."""
    dom = f'ROS_DOMAIN_ID={10 + drone}'.encode()
    for p in os.listdir('/proc'):
        if not p.isdigit():
            continue
        try:
            cmdline = open(f'/proc/{p}/cmdline', 'rb').read()
            if match in cmdline and b'ros2' not in cmdline and \
                    dom in open(f'/proc/{p}/environ', 'rb').read().split(NUL):
                return int(p)
        except OSError:
            pass
    return None


def find_bridge(drone):
    for p in os.listdir('/proc'):
        if not p.isdigit():
            continue
        try:
            parts = open(f'/proc/{p}/cmdline', 'rb').read().split(NUL)
            if b'zenoh-bridge-ros2dds' in parts[0] and b'-d' in parts and \
                    parts[parts.index(b'-d') + 1] == str(10 + drone).encode():
                return int(p)
        except (OSError, ValueError, IndexError):
            pass
    return None


def set_param(drone, name, value, node='formation_follower'):
    cmd = (f'ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_DOMAIN_ID={10 + drone} '
           f'ros2 param set /{node} {name} "{value}"')
    r = subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, timeout=30)
    log('param', drone, node, name, value, '->', (r.stdout + r.stderr).strip()[:60])


def set_link(settings):
    """settings: {drone: {param: value}} applied to follower and vl_fusion of each drone, in parallel."""
    jobs = [threading.Thread(target=set_param, args=(d, k, v, n))
            for d, params in settings.items() for k, v in params.items()
            for n in ('formation_follower', 'vl_fusion')]
    for j in jobs:
        j.start()
    for j in jobs:
        j.join()


# ---------------------------------------------------------------- per-phase statistics
PHASE = {}


def begin(tag):
    PHASE.clear()
    PHASE.update(tag=tag, slot=0.0, sep=99.0, gz=99.0, disagree=0, versions=set())
    log(f'>>> phase: {tag}')


def end():
    log(f"<<< phase '{PHASE['tag']}': max member slot error {PHASE['slot']:.1f} m, min separation "
        f"GUI {PHASE['sep']:.1f} m / Gazebo {PHASE['gz']:.1f} m, max drones off the majority table {PHASE['disagree']}, "
        f"table versions {sorted(PHASE['versions'])}")


# ---------------------------------------------------------------- Gazebo ground truth
def ground_truth(stop):
    env = dict(os.environ, GZ_PARTITION='swarm_sim')
    topics = subprocess.run(['gz', 'topic', '-l'], env=env, capture_output=True, text=True).stdout.split()
    topic = next((t for t in topics if t.endswith('/pose/info')), None)
    if not topic:
        log('no Gazebo pose topic found; ground truth disabled')
        return
    while not stop.is_set():
        try:
            out = subprocess.run(['gz', 'topic', '-e', '-t', topic, '-n', '1'], env=env,
                                 capture_output=True, text=True, timeout=5).stdout
        except subprocess.TimeoutExpired:
            continue
        pos = {}
        for m in re.finditer(r'name: "(x500_\d+)"\s+id: \d+\s+position \{(.*?)\}', out, re.S):
            c = dict(re.findall(r'([xyz]): ([-0-9.e+]+)', m.group(2)))
            pos[m.group(1)] = tuple(float(c.get(k, 0)) for k in 'xyz')
        air = {k: v for k, v in pos.items() if v[2] > 3.0}
        for (a, pa), (b, pb) in itertools.combinations(air.items(), 2):
            d = math.dist(pa, pb)
            if PHASE:
                PHASE['gz'] = min(PHASE['gz'], d)
            if d < MIN_SEP['gazebo']:
                MIN_SEP['gazebo'], MIN_SEP['pair'] = d, (a, b)
        time.sleep(0.3)


# ---------------------------------------------------------------- scenarios
def follower_crash():
    pid = find_process(b'formation_follower', 1)
    log('killing drone 1 follower, pid', pid)
    if pid:
        os.kill(pid, signal.SIGKILL)
    watch(10, 'crash')
    post({'type': 'formation', 'formation': 'arrow'})
    watch(30, 'arrow')
    post({'type': 'formation', 'formation': 'line'})   # concurrent events
    post({'type': 'leave', 'drone': 3})
    watch(40, 'concurrent')
    post({'type': 'join', 'drone': 3})
    watch(90, 'rejoin')
    post({'type': 'formation', 'formation': 'square'})
    watch(30, 'square')


def link_cut():
    pid = find_bridge(3)
    log(f'freezing drone 3 bridge for {ARGS.cut} s, pid', pid)
    os.kill(pid, signal.SIGSTOP)
    watch(ARGS.cut, 'cut')
    os.kill(pid, signal.SIGCONT)
    log('link restored')
    watch(90, 'after')


def battery():
    set_param(2, 'test_battery_drain', 5.0)
    watch(70, 'battery')


def gps_fail():
    set_param(4, 'test_gps_fail', 'true')
    watch(50, 'gps')


def leader_lost():
    pid = find_process(b'vl_fusion', 2)
    log('killing drone 2 vl_fusion, pid', pid)
    if pid:
        os.kill(pid, signal.SIGKILL)
    watch(110, 'leader lost')


def end_mission():
    post({'type': 'return_home'})
    watch(90, 'end')


ALL = [1, 2, 3, 4]


def clock():
    """Shift one drone's local clock (all three of its nodes) and watch the swarm: with --gps-time the
    clock estimator takes it back to UTC, without it the drone keeps the wrong time."""
    nodes = ('virtual_leader', 'vl_fusion', 'formation_follower')

    def shift(drone, seconds):
        jobs = [threading.Thread(target=set_param, args=(drone, 'test_clock_offset', seconds, n)) for n in nodes]
        for j in jobs:
            j.start()
        for j in jobs:
            j.join()

    begin('baseline')
    watch(20, 'baseline')
    end()
    begin('drone 3 clock +0.3 s')
    shift(3, 0.3)
    watch(35, 'clock +0.3')
    end()
    begin('drone 3 clock -1.5 s')
    shift(3, -1.5)
    watch(35, 'clock -1.5')
    end()
    begin('drone 3 clock back to normal')
    shift(3, 0.0)
    watch(30, 'clock 0')
    end()
    for line in open(os.path.join(ARGS.out, 'run', 'drone_3.log'), errors='replace'):
        if 'saat:' in line and 'formation_follower' in line:
            clock_lines.append(line.strip()[-90:])
    log('clock estimator log of drone 3 (follower), every ~25 s:')
    for line in clock_lines[::5][:12]:
        log('  ', line)


clock_lines = []
CHILDREN = []
GCS_ENV = dict(os.environ, ROS_DOMAIN_ID='10', ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET')


def spawn(cmd):
    p = subprocess.Popen(['bash', '-c', 'exec ' + cmd], env=GCS_ENV, start_new_session=True,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    CHILDREN.append(p)
    return p


def kill_child(p, sig=signal.SIGTERM):
    try:
        os.killpg(p.pid, sig)
    except ProcessLookupError:
        pass


def joy_publisher(axes=None, buttons=None):
    """Publish a synthetic sensor_msgs/Joy at 20 Hz (axes/buttons: {index: value})."""
    a, b = [0.0] * 8, [0] * 11
    for i, v in (axes or {}).items():
        a[i] = float(v)
    for i, v in (buttons or {}).items():
        b[i] = int(v)
    return spawn(f"ros2 topic pub -r 20 /joy sensor_msgs/msg/Joy \"{{axes: {a}, buttons: {b}}}\"")


def leader():
    l = (state() or {}).get('leader')
    return (l['position'], l['yaw']) if l else (None, None)


def report_leader(tag, before):
    after = leader()
    if before[0] and after[0]:
        d = math.dist(before[0][:2], after[0][:2])
        log(f"{tag}: leader moved {d:.0f} m horizontally, altitude {-after[0][2]:.0f} m, "
            f"yaw {math.degrees(before[1]):.0f} -> {math.degrees(after[1]):.0f} deg")


def manual():
    gcs = spawn('ros2 run swarm teleop_gcs.py')
    time.sleep(3)
    DEAD = {4: 1}
    begin('enable')
    j = joy_publisher(buttons={7: 1})
    watch(2, 'enable')
    kill_child(j)
    j = joy_publisher()                       # sticks centred, deadman released
    watch(5, 'enabled, idle')
    end()
    begin('forward 15 s (full stick)')
    kill_child(j)
    before = leader()
    j = joy_publisher({1: 1.0}, DEAD)
    watch(15, 'forward')
    kill_child(j)
    report_leader('forward', before)
    end()
    begin('yaw 10 s (right stick right)')
    before = leader()
    j = joy_publisher({3: -1.0}, DEAD)
    watch(10, 'yaw')
    kill_child(j)
    report_leader('yaw', before)
    end()
    begin('release 12 s (hold)')
    j = joy_publisher()
    before = leader()
    watch(12, 'hold')
    report_leader('hold', before)
    end()
    begin('GCS crash while moving')
    kill_child(j)
    j = joy_publisher({1: 1.0}, DEAD)
    watch(8, 'moving')
    kill_child(gcs, signal.SIGKILL)
    kill_child(j)
    watch(3, 'gcs dead')
    before = leader()
    watch(10, 'gcs dead, hold')
    report_leader('after crash (should be ~0 m)', before)
    end()
    begin('end mission')
    post({'type': 'return_home'})
    watch(90, 'end')
    end()


def split(a, b):
    return {**{d: {'test_link_block': str(b)} for d in a}, **{d: {'test_link_block': str(a)} for d in b}}


def heal():
    return {d: {'test_link_block': '[0]'} for d in ALL}


def partition():
    begin('baseline')
    watch(15, 'baseline')
    end()
    begin(f'split {{1,2}}|{{3,4}} for {ARGS.cut:.0f} s')
    set_link(split([1, 2], [3, 4]))
    watch(10, 'split')
    post({'type': 'formation', 'formation': 'arrow'})
    watch(max(ARGS.cut - 10, 1), 'split')
    end()
    begin('healed')
    set_link(heal())
    watch(80, 'healed')
    end()


def partition_31():
    begin(f'split {{1,2,3}}|{{4}} for {ARGS.cut:.0f} s')
    set_link(split([1, 2, 3], [4]))
    watch(10, 'split')
    post({'type': 'formation', 'formation': 'arrow'})
    watch(max(ARGS.cut - 10, 1), 'split')
    end()
    begin('healed')
    set_link(heal())
    watch(90, 'healed')
    end()


def delay():
    for seconds in (0.5, 1.0, 2.0):
        begin(f'delay {seconds} s')
        set_link({d: {'test_link_delay': seconds} for d in ALL})
        watch(40, f'delay {seconds}')
        end()
    set_link({d: {'test_link_delay': 0.0} for d in ALL})
    begin('delay removed')
    watch(30, 'recover')
    end()


def loss():
    for p in (0.3, 0.6, 0.9):
        begin(f'loss {int(p * 100)} %')
        set_link({d: {'test_link_loss': p} for d in ALL})
        watch(40, f'loss {p}')
        end()
    set_link({d: {'test_link_loss': 0.0} for d in ALL})
    begin('loss removed')
    watch(30, 'recover')
    end()


SCENARIOS = {f.__name__: f for f in (follower_crash, link_cut, battery, gps_fail, leader_lost, end_mission, clock,
                                    partition, partition_31, delay, loss, manual)}


def report():
    log('=' * 60)
    log('min separation, GUI data     :', round(MIN_SEP['gui'], 2), 'm')
    log('min separation, Gazebo truth :', round(MIN_SEP['gazebo'], 2), 'm', MIN_SEP['pair'] or '')
    run = os.path.join(ARGS.out, 'run')
    for i in range(1, 5):
        path = os.path.join(run, f'drone_{i}.log')
        if not os.path.exists(path):
            continue
        keys = ('FAILSAFE', 'ARIZA', 'Uyelik', 'Durum', 'inis noktasi', 'tablo v')
        lines = [re.sub(r'^.*?\[formation_follower\]: ', '', l.strip()) for l in open(path, errors='replace')
                 if 'formation_follower' in l and any(k in l for k in keys)]
        log(f'--- drone {i} events (last 12)')
        for l in lines[-12:]:
            log('   ', l[:140])


def main():
    global ARGS, PROC
    ap = argparse.ArgumentParser()
    ap.add_argument('name', choices=sorted(SCENARIOS))
    ap.add_argument('--out', default=None)
    ap.add_argument('--port', type=int, default=8099)
    ap.add_argument('--gps-time', action='store_true', help='clock: drones derive the swarm clock from GNSS UTC (sim: fake GNSS)')
    ap.add_argument('--cut', type=float, default=35.0, help='link_cut: seconds of link loss')
    ARGS = ap.parse_args()
    ARGS.out = ARGS.out or f'/tmp/swarm_scenario_{ARGS.name}'
    os.makedirs(ARGS.out, exist_ok=True)
    open(os.path.join(ARGS.out, 'scenario.log'), 'w').close()
    PROC = start_sim()
    stop = threading.Event()
    try:
        wait_mission_time(85)
        threading.Thread(target=ground_truth, args=(stop,), daemon=True).start()
        watch(5, 'steady')
        log(f'--- scenario: {ARGS.name}')
        SCENARIOS[ARGS.name]()
    finally:
        stop.set()
        for c in CHILDREN:
            kill_child(c, signal.SIGKILL)
        stop_sim()
        report()


if __name__ == '__main__':
    main()
