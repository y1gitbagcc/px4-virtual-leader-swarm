# Single-drone SITL trial: leader + fusion + follower. Takeoff after 'delay' seconds.
# SIMULATION ONLY: auto_arm is on.
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def nodes(context):
    t0 = float(int(time.time() + float(LaunchConfiguration('delay').perform(context))))
    mission = PathJoinSubstitution([FindPackageShare('swarm'), 'config', 'mission.yaml'])
    common = {'drone_id': 1}
    return [
        Node(package='swarm', executable='virtual_leader', output='screen',
             parameters=[mission, common, {'t0': t0}]),
        Node(package='swarm', executable='vl_fusion', output='screen',
             parameters=[mission, common]),
        Node(package='swarm', executable='formation_follower', output='screen',
             parameters=[mission, common, {'auto_arm': True}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('delay', default_value='15'),
        OpaqueFunction(function=nodes),
    ])
