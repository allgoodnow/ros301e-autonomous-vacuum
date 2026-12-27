"""Launch live simulation, or provide just the model and view for a rosbag."""
from pathlib import Path
from tempfile import TemporaryDirectory

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def configurations(share, output_dir, camera, replay):
    """Keep a single source for both configurations and omit unused camera endpoints."""
    bridge = share / 'config' / 'bridge.yaml'
    rviz = share / 'rviz' / 'vacuum.rviz'
    if not camera or replay:
        view = yaml.safe_load(rviz.read_text())
        displays = view['Visualization Manager']['Displays']
        displays[:] = [d for d in displays if d['Class'] != 'rviz_default_plugins/Image']
        rviz = output_dir / 'lidar.rviz'
        rviz.write_text(yaml.safe_dump(view, sort_keys=False))
    if not camera and not replay:
        rules = [r for r in yaml.safe_load(bridge.read_text())
                 if not r['ros_topic_name'].startswith('/camera/')]
        bridge = output_dir / 'lidar.yaml'
        bridge.write_text(yaml.safe_dump(rules))
    return str(bridge), str(rviz)


def setup(context, tmp):
    def flag(key):
        return IfCondition(LaunchConfiguration(key)).evaluate(context)

    def node(package, executable, params=None, **kwargs):
        return Node(package=package, executable=executable, output='screen',
                    parameters=[{'use_sim_time': True, **(params or {})}], **kwargs)

    share = Path(get_package_share_directory('smart_vacuum_gazebo'))
    camera, replay = flag('use_camera'), flag('replay')
    bridge, rviz = configurations(share, Path(tmp.name), camera, replay)
    description = xacro.process_file(
        str(share / 'urdf' / 'vacuum.urdf.xacro'),
        mappings={'use_camera': str(camera).lower()}).toxml()
    actions = [node('robot_state_publisher', 'robot_state_publisher', {
        'robot_description': ParameterValue(description, value_type=str)})]
    if flag('rviz'):
        actions.append(node('rviz2', 'rviz2', arguments=['-d', rviz]))
    if replay:
        # rosbag owns /clock and /tf. Only the URDF supplies the missing /tf_static.
        return actions

    gz_launch = Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py'
    args = '-r ' if flag('gui') else '-r -s --headless-rendering '
    actions.extend([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_launch)),
            launch_arguments={'gz_args': args + str(share / 'worlds' / 'empty.sdf'),
                              'on_exit_shutdown': 'true'}.items()),
        node('ros_gz_bridge', 'parameter_bridge', {'config_file': bridge},
             name='vacuum_bridge'),
        node('ros_gz_sim', 'create', arguments=[
            '-world', 'empty', '-topic', '/robot_description', '-name', 'vacuum',
            '-x', '10', '-y', '-5', '-z', '0.5']),
        node('smart_vacuum_gazebo', 'odom_tf_broadcaster'),
    ])
    # The grid simulator has its own odom -> base_link and map -> odom.
    # Its motion controller already uses the separate /vacuum/navigation/cmd_vel.
    for name in ('map_loader', 'hardware_driver', 'coverage_planner',
                 'motion_controller', 'task_manager', 'slam_node'):
        params = {'use_hw2_floor_service': True} if name == 'map_loader' else {}
        actions.append(node('autonomous_vacuum_nodes', name, params,
                            remappings=[('/tf', '/vacuum/grid/tf'),
                                        ('/tf_static', '/vacuum/grid/tf_static')]))
    if flag('teleop'):
        # launch captures stdin. Give the keyboard node its own real terminal.
        actions.append(node('teleop_twist_keyboard', 'teleop_twist_keyboard', {
            'speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
            'turn': ParameterValue(LaunchConfiguration('turn'), value_type=float),
            'stamped': False,
        }, prefix='xterm -T Vacuum-teleop -e'))
    return actions


def generate_launch_description():
    options = [
        ('use_camera', 'true', 'Include camera links, sensor and live image bridge'),
        ('rviz', 'true', 'Start RViz2'),
        ('speed', '0.2', 'Initial translation speed in m/s'),
        ('turn', '0.8', 'Initial yaw speed in rad/s'),
        ('teleop', 'true', 'Open keyboard teleop in xterm'),
        ('gui', 'true', 'Start the Gazebo GUI alongside the server'),
        ('replay', 'false', 'Start only robot_state_publisher and optional RViz2'),
    ]
    # The launch description keeps the temporary directory alive through shutdown.
    tmp = TemporaryDirectory(prefix='vacuum-')
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v, description=d) for k, v, d in options],
        OpaqueFunction(function=setup, kwargs={'tmp': tmp}),
    ])
