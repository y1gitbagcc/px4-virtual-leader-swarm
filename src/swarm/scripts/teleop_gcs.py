#!/usr/bin/env python3
"""GCS side of manual swarm control: a gamepad/joystick drives the swarm's virtual leader.

  ROS_DOMAIN_ID=10 ros2 run joy joy_node                       # gamepad -> /joy
  ROS_DOMAIN_ID=10 ros2 run swarm teleop_gcs.py                # /joy -> /swarm/teleop_ref

Press ENABLE once (latched): the reference starts from the swarm's current virtual leader. While DEADMAN is
held the sticks move it; releasing DEADMAN brakes it to a stop. If this node (or the link) dies, every drone's
virtual leader brakes to a stop within ~1.3 s and holds. Manual mode lasts until "end mission".

Default mapping (Xbox-style via joy_node): left stick = forward/right, right stick = climb / yaw,
LB (button 4) = deadman, Start (button 7) = enable. Everything is a parameter (see below).
The reference is relative to the leader heading ("body" frame) unless frame:=world.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from swarm_msgs.msg import TeleopRef, VlState


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


class TeleopGcs(Node):
    def __init__(self):
        super().__init__('teleop_gcs')
        p = self.declare_parameter
        self.axis_forward = p('axis_forward', 1).value
        self.axis_right = p('axis_right', 0).value
        self.axis_up = p('axis_up', 4).value
        self.axis_yaw = p('axis_yaw', 3).value
        self.sign_forward = p('sign_forward', 1.0).value
        self.sign_right = p('sign_right', -1.0).value      # joy: stick right = negative
        self.sign_up = p('sign_up', 1.0).value
        self.sign_yaw = p('sign_yaw', -1.0).value          # stick right = clockwise = positive yaw rate
        self.deadman = p('button_deadman', 4).value
        self.enable = p('button_enable', 7).value
        self.button_cruise = p('button_cruise', 0).value    # A: toggle cruise (constant speed along the heading)
        self.button_stop = p('button_stop', 1).value        # B: leave cruise and brake
        self.cruise_step = p('cruise_step', 0.5).value      # D-pad step while cruising (m/s)
        self.deadzone = p('deadzone', 0.1).value
        self.frame = p('frame', 'body').value
        self.max_speed = p('max_speed', 5.0).value          # m/s horizontal (D-pad up/down changes it live)
        self.speed_min = p('speed_min', 1.0).value
        self.speed_top = p('speed_top', 10.0).value         # followers cap at 12 m/s (PX4 default) and need margin for corrections
        self.speed_step = p('speed_step', 1.0).value
        self.axis_dpad = p('axis_dpad', 7).value            # D-pad vertical: up = +1
        self.axis_turbo = p('axis_turbo', 5).value          # RT: rests at -1, fully pressed +1
        self.accel_turbo = p('accel_turbo', 3.0).value      # m/s^2 horizontal while RT is pressed
        self.formation_radius = p('formation_radius', 15.0).value   # farthest slot from the leader (m)
        self.follower_cap = p('follower_cap', 11.0).value    # leader speed + yaw_rate * radius stays below this
        self.max_climb = p('max_climb', 1.5).value          # m/s vertical
        self.max_yaw_rate = p('max_yaw_rate', 0.3).value    # rad/s (outer drones move at yaw_rate * radius)
        self.accel = p('accel', 1.0).value                  # m/s^2 horizontal
        self.accel_z = p('accel_z', 0.8).value
        self.yaw_accel = p('yaw_accel', 0.4).value
        self.min_alt = p('min_altitude', 15.0).value        # leader altitude limits (m)
        self.max_alt = p('max_altitude', 100.0).value
        self.max_radius = p('max_radius', 600.0).value      # geofence around the mission origin (m)

        self.joy = None
        self.joy_time = 0.0
        self.prev_enable = False
        self.prev_dpad = 0
        self.prev_buttons = {}
        self.cruise = False
        self.cruise_speed = 0.0
        self.leaders = {}
        self.ref = None
        self.mission_hash = 0
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(TeleopRef, '/swarm/teleop_ref', qos)
        self.create_subscription(VlState, '/swarm/vl_state', self.on_leader, QoSProfile(
            depth=20, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.dt = 0.05
        self.create_timer(self.dt, self.tick)
        self.last_log = 0.0

    # ------------------------------------------------------------ inputs
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_leader(self, m):
        self.leaders[m.drone_id] = (m, self.now())

    def on_joy(self, m):
        self.joy, self.joy_time = m, self.now()
        dpad = int(round(m.axes[self.axis_dpad])) if len(m.axes) > self.axis_dpad else 0
        if dpad != 0 and dpad != self.prev_dpad:
            if self.cruise:
                self.cruise_speed = clamp(self.cruise_speed + dpad * self.cruise_step, 0.0, self.speed_top)
                self.get_logger().warn(f'cruise speed {self.cruise_speed:.1f} m/s')
            else:
                self.max_speed = clamp(self.max_speed + dpad * self.speed_step, self.speed_min, self.speed_top)
                self.get_logger().warn(f'speed limit {self.max_speed:.1f} m/s')
        self.prev_dpad = dpad
        for name, index in (('cruise', self.button_cruise), ('stop', self.button_stop)):
            down = self.button(index)
            if down and not self.prev_buttons.get(name, False) and self.ref is not None:
                self.on_button(name)
            self.prev_buttons[name] = down
        pressed = self.button(self.enable)
        if pressed and not self.prev_enable and self.ref is None:
            self.start()
        self.prev_enable = pressed

    def on_button(self, name):
        if name == 'cruise':
            self.cruise = not self.cruise
            if self.cruise:
                speed = math.hypot(self.ref['v'][0], self.ref['v'][1])
                self.cruise_speed = clamp(round(speed * 2) / 2, 0.0, self.speed_top)   # start at the current speed
            self.get_logger().warn(f"CRUISE {'ON, ' + format(self.cruise_speed, '.1f') + ' m/s forward' if self.cruise else 'OFF'}")
        elif self.cruise:
            self.cruise = False
            self.get_logger().warn('CRUISE OFF (stop): braking')

    def button(self, i):
        return self.joy is not None and 0 <= i < len(self.joy.buttons) and self.joy.buttons[i] == 1

    def axis(self, i, sign):
        if self.joy is None or not 0 <= i < len(self.joy.axes):
            return 0.0
        v = self.joy.axes[i] * sign
        if abs(v) < self.deadzone:
            return 0.0
        return math.copysign((abs(v) - self.deadzone) / (1.0 - self.deadzone), v)   # rescale past the dead zone

    # ------------------------------------------------------------ start
    def start(self):
        now = self.now()
        fresh = [m for m, t in self.leaders.values() if now - t < 1.0]
        swarm = [m for m in fresh if m.swarm]
        pick = (swarm or fresh or [None])[0]
        if pick is None:
            self.get_logger().warn('no fresh virtual leader seen: not starting')
            return
        if -pick.position[2] < self.min_alt - 1.0:
            self.get_logger().warn(f'leader altitude {-pick.position[2]:.0f} m: wait until the swarm is airborne')
            return
        age = clamp(now - (pick.stamp.sec + pick.stamp.nanosec * 1e-9), 0.0, 0.5)
        self.ref = {
            'p': [pick.position[i] + pick.velocity[i] * age for i in range(3)],
            'v': list(pick.velocity), 'yaw': pick.yaw + pick.yaw_rate * age, 'yr': pick.yaw_rate}
        self.mission_hash = pick.mission_hash
        self.get_logger().warn('MANUAL MODE ON: hold the deadman button and use the sticks')

    # ------------------------------------------------------------ control loop
    def tick(self):
        if self.ref is None:
            return
        r, dt = self.ref, self.dt
        live = self.joy is not None and self.now() - self.joy_time < 0.5 and self.button(self.deadman)
        f = self.axis(self.axis_forward, self.sign_forward) if live else 0.0
        s = self.axis(self.axis_right, self.sign_right) if live else 0.0
        u = self.axis(self.axis_up, self.sign_up) if live else 0.0
        w = self.axis(self.axis_yaw, self.sign_yaw) if live else 0.0

        # cruise: forward speed is held without any button; the sticks (deadman held) only steer
        vf = self.cruise_speed if self.cruise else f * self.max_speed
        vr = s * self.max_speed
        if self.frame == 'body':
            c, sn = math.cos(r['yaw']), math.sin(r['yaw'])
            target = [vf * c - vr * sn, vf * sn + vr * c]
        else:
            target = [vf, vr]
        target_z = -u * self.max_climb
        # at higher speed the outer drones (speed + yaw_rate * radius) would exceed what the followers can fly
        yaw_limit = clamp((self.follower_cap - math.hypot(r['v'][0], r['v'][1])) / self.formation_radius,
                          0.05, self.max_yaw_rate)
        target_yr = clamp(w * self.max_yaw_rate, -yaw_limit, yaw_limit)
        turbo = 0.0
        if self.joy is not None and self.axis_turbo < len(self.joy.axes):
            turbo = clamp((self.joy.axes[self.axis_turbo] + 1.0) / 2.0, 0.0, 1.0) if live else 0.0
        accel = self.accel + (self.accel_turbo - self.accel) * turbo

        # acceleration limits (horizontal as a vector)
        dv = [target[0] - r['v'][0], target[1] - r['v'][1]]
        n = math.hypot(*dv)
        step = accel * dt
        k = 1.0 if n <= step else step / n
        old_v = list(r['v'])
        r['v'][0] += dv[0] * k
        r['v'][1] += dv[1] * k
        r['v'][2] += clamp(target_z - r['v'][2], -self.accel_z * dt, self.accel_z * dt)
        acc = [(r['v'][i] - old_v[i]) / dt for i in range(3)]
        r['yr'] += clamp(target_yr - r['yr'], -self.yaw_accel * dt, self.yaw_accel * dt)

        # limits: altitude band and geofence (cancel the outward velocity component)
        alt = -r['p'][2]
        if (alt >= self.max_alt and r['v'][2] < 0.0) or (alt <= self.min_alt and r['v'][2] > 0.0):
            r['v'][2] = 0.0
        d = math.hypot(r['p'][0], r['p'][1])
        if d >= self.max_radius:
            outward = (r['v'][0] * r['p'][0] + r['v'][1] * r['p'][1]) / max(d, 1e-6)
            if outward > 0.0:
                r['v'][0] -= outward * r['p'][0] / d
                r['v'][1] -= outward * r['p'][1] / d

        for i in range(3):
            r['p'][i] += r['v'][i] * dt
        r['yaw'] = wrap_pi(r['yaw'] + r['yr'] * dt)

        m = TeleopRef()
        m.stamp = self.get_clock().now().to_msg()
        m.mission_hash = self.mission_hash
        m.position = [float(x) for x in r['p']]
        m.velocity = [float(x) for x in r['v']]
        m.acceleration = [float(x) for x in acc]
        m.yaw = float(r['yaw'])
        m.yaw_rate = float(r['yr'])
        self.pub.publish(m)

        if self.now() - self.last_log > 2.0:
            self.last_log = self.now()
            self.get_logger().info(
                f"{'CRUISE' if self.cruise else ('ACTIVE' if live else 'braking/hold')} "
                f"limit {self.cruise_speed if self.cruise else self.max_speed:.1f} m/s pos N{r['p'][0]:.0f} E{r['p'][1]:.0f} "
                f"alt {-r['p'][2]:.0f} m  speed {math.hypot(r['v'][0], r['v'][1]):.1f} m/s  yaw {math.degrees(r['yaw']):.0f} deg")


def main():
    rclpy.init()
    rclpy.spin(TeleopGcs())


if __name__ == '__main__':
    main()
