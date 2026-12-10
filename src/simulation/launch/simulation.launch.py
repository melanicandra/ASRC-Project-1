"""Complete Gazebo, robot, autonomous and RViz launch for one selected course."""
import fcntl
import json
import os
import uuid
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    share = Path(get_package_share_directory('simulation'))
    course = LaunchConfiguration('course').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    with_robot = LaunchConfiguration('robot').perform(context).lower() == 'true'
    show_rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    show_camera = LaunchConfiguration('camera_window').perform(context).lower() == 'true'
    if course not in ('a', 'b'):
        raise ValueError('course harus a atau b')
    if with_robot:
        # Hold the descriptor until launch exits, preventing duplicate robots
        # on shared ROS topics even if the Gazebo partitions are different.
        domain = os.environ.get('ROS_DOMAIN_ID', '0')
        lock_path = f'/tmp/asrc_simulation_{os.getuid()}_{domain}.lock'
        descriptor = os.open(lock_path, os.O_RDWR | os.O_CREAT, 0o600)
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            os.close(descriptor)
            raise RuntimeError('Simulasi ASRC masih berjalan pada domain ROS ini. Hentikan launch lama dengan Ctrl+C di terminalnya sebelum membuka A/B lagi.')
        os.ftruncate(descriptor, 0)
        os.write(descriptor, str(os.getpid()).encode())

    world = share / 'worlds' / f'lintasan_{course}.sdf'
    gui_config = share / 'config' / f'gui_{course}.config'
    args = f'-r -v 2 {world} --gui-config {gui_config}' + ('' if gui else ' -s')
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    defaults = str(share / 'config/autonomous.yaml')
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim')) / 'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args': args}.items())]
    if with_robot:
        pose = json.loads((share / 'config/layout.json').read_text())[course][course]['spawn']
        actions.extend([
            Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
                 parameters=[clock, {'robot_description': (share / 'urdf/asrc_robot.urdf').read_text()}]),
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'lapangan_' + course, '-name', 'asrc_robot', '-topic', '/robot_description',
                            '-x', str(pose['x']), '-y', str(pose['y']), '-z', str(pose['z']), '-Y', str(pose['yaw'])]),
            Node(package='simulation', executable='controller', output='screen',
                 remappings=[('/cmd_vel', LaunchConfiguration('cmd_vel_topic'))]),
            Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                 parameters=[{'config_file': str(share / 'config/bridge.yaml')}]),
        ])
    if show_rviz or show_camera:
        actions.append(Node(package='simulation', executable='visualize', output='screen',
                            parameters=[clock, {'course': course, 'camera_window': show_camera}]))
    if show_rviz:
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', str(share / 'config/navigation.rviz')], parameters=[clock]))
    actions.extend([
        Node(package='simulation', executable='vision', output='screen',
             condition=IfCondition(LaunchConfiguration('perception')),
             parameters=[defaults, clock, {'capture_dir': LaunchConfiguration('capture_dir')}],
             remappings=[('/camera/image_raw', LaunchConfiguration('image_topic')),
                         ('/camera/camera_info', LaunchConfiguration('camera_info_topic'))]),
        Node(package='simulation', executable='simulation', output='screen',
             parameters=[defaults, clock, {'course': course,
                 'speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
                 'gap_waypoint_assist': ParameterValue(LaunchConfiguration('gap_assist'), value_type=bool)}],
             remappings=[('/imu/data', LaunchConfiguration('imu_topic')),
                         ('/odom', LaunchConfiguration('odom_topic')),
                         ('/autonomous/cmd_vel', LaunchConfiguration('cmd_vel_topic'))]),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('course', default_value='a', choices=['a', 'b']),
        DeclareLaunchArgument('gui', default_value='true', description='Tampilkan jendela Gazebo'),
        DeclareLaunchArgument('rviz', default_value='true', description='Tampilkan RViz'),
        DeclareLaunchArgument('camera_window', default_value='true', description='Tampilkan jendela kamera OpenCV'),
        DeclareLaunchArgument('speed', default_value='0.10', description='Kecepatan utama autonomous (m/s)'),
        DeclareLaunchArgument('gap_assist', default_value='true', description='Bantuan lokal perpindahan foto dan celah box'),
        DeclareLaunchArgument('robot', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('perception', default_value='true'),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/autonomous/cmd_vel'),
        DeclareLaunchArgument('capture_dir', default_value=str(Path.home() / 'asrc/src/simulation/captures')),
        DeclareLaunchArgument('gz_partition', default_value=os.environ.get('GZ_PARTITION') or 'asrc_' + uuid.uuid4().hex),
        SetEnvironmentVariable('GZ_PARTITION', LaunchConfiguration('gz_partition')),
        DeclareLaunchArgument('gz_ip', default_value=os.environ.get('GZ_IP') or '127.0.0.1'),
        SetEnvironmentVariable('GZ_IP', LaunchConfiguration('gz_ip')),
        OpaqueFunction(function=setup),
    ])
