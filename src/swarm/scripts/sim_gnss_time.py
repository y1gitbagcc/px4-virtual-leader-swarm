#!/usr/bin/env python3
"""SIMULATION ONLY: the GNSS in Gazebo SITL reports time_utc_usec=0. This script publishes the real UTC (this
computer's clock = "true time") on the same /fmu/out/vehicle_gnss topic, so that swarm::SwarmClock can be tested.
On real hardware PX4 fills this field itself and this script is NOT used.

  ROS_DOMAIN_ID=11 ros2 run swarm sim_gnss_time.py --delay 0.02
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleGnss


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--delay', type=float, default=0.02, help='receiver delay (s): the UTC arrives this much old')
    ap.add_argument('--rate', type=float, default=10.0)
    args, _ = ap.parse_known_args()
    rclpy.init()
    node = Node('sim_gnss_time')
    pub = node.create_publisher(VehicleGnss, '/fmu/out/vehicle_gnss', qos_profile_sensor_data)

    def tick():
        m = VehicleGnss()
        m.receiver.fix_type = 3
        m.receiver.time_utc_usec = int((time.time() - args.delay) * 1e6)
        m.usable = True
        pub.publish(m)

    node.create_timer(1.0 / args.rate, tick)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
