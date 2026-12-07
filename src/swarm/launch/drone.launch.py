# Nodes of a single drone. Example (leader only):
#   ROS_DOMAIN_ID=11 ros2 launch swarm drone.launch.py drone_id:=1 t0:=1796000000.0
# fly:=true also starts formation_follower. auto_arm is true ONLY in simulation.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mission = PathJoinSubstitution([FindPackageShare('swarm'), 'config', 'mission.yaml'])
    drone_id = ParameterValue(LaunchConfiguration('drone_id'), value_type=int)
    t0 = ParameterValue(LaunchConfiguration('t0'), value_type=float)
    swarm_ids = ParameterValue(LaunchConfiguration('swarm_ids'), value_type=None)
    auto_arm = ParameterValue(LaunchConfiguration('auto_arm'), value_type=bool)
    swap_with = ParameterValue(LaunchConfiguration('test_swap_with'), value_type=int)
    swap_time = ParameterValue(LaunchConfiguration('test_swap_time'), value_type=float)
    gps_time = ParameterValue(LaunchConfiguration('gps_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('drone_id'),
        DeclareLaunchArgument('t0', default_value='0.0'),
        DeclareLaunchArgument('fly', default_value='false'),
        DeclareLaunchArgument('swarm_ids', default_value='[1]'),
        DeclareLaunchArgument('auto_arm', default_value='false'),
        DeclareLaunchArgument('gps_time', default_value='false'),   # true: common clock from PX4 GNSS UTC
        DeclareLaunchArgument('test_swap_with', default_value='0'),   # test only
        DeclareLaunchArgument('test_swap_time', default_value='0.0'),
        Node(package='swarm', executable='virtual_leader', output='screen',
             parameters=[mission, {'drone_id': drone_id, 't0': t0, 'gps_time': gps_time}]),
        Node(package='swarm', executable='vl_fusion', output='screen',
             parameters=[mission, {'drone_id': drone_id, 'gps_time': gps_time}]),
        Node(package='swarm', executable='formation_follower', output='screen',
             condition=IfCondition(LaunchConfiguration('fly')),
             parameters=[mission, {'drone_id': drone_id, 'px4_system_id': drone_id,
                                   'swarm_ids': swarm_ids, 'auto_arm': auto_arm, 'gps_time': gps_time,
                                   'test_swap_with': swap_with, 'test_swap_time': swap_time}]),
    ])
