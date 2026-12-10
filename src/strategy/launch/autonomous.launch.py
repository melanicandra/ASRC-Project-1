"""Real-robot camera/IMU development. Start hardware drivers separately."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = str(Path(get_package_share_directory('strategy'))/'config/autonomous.yaml')
    clock = {'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('course',default_value='a',choices=['a','b']),
        DeclareLaunchArgument('use_sim_time',default_value='false'),
        DeclareLaunchArgument('speed',default_value='0.10'),
        DeclareLaunchArgument('gap_assist',default_value='true'),
        DeclareLaunchArgument('perception',default_value='true'),
        DeclareLaunchArgument('image_topic',default_value='/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic',default_value='/camera/camera_info'),
        DeclareLaunchArgument('imu_topic',default_value='/imu/data'),
        DeclareLaunchArgument('odom_topic',default_value='/odom'),
        DeclareLaunchArgument('cmd_vel_topic',default_value='/autonomous/cmd_vel'),
        DeclareLaunchArgument('capture_dir',default_value=str(Path.home()/'asrc/captures')),
        Node(package='strategy',executable='vision',output='screen',condition=IfCondition(LaunchConfiguration('perception')),
             parameters=[defaults,clock,{'capture_dir':LaunchConfiguration('capture_dir')}],
             remappings=[('/camera/image_raw',LaunchConfiguration('image_topic')),('/camera/camera_info',LaunchConfiguration('camera_info_topic'))]),
        Node(package='strategy',executable='vision_follow',output='screen',
             parameters=[defaults,clock,{'course':LaunchConfiguration('course'),'speed':ParameterValue(LaunchConfiguration('speed'),value_type=float),
                          'gap_waypoint_assist':ParameterValue(LaunchConfiguration('gap_assist'),value_type=bool)}],
             remappings=[('/imu/data',LaunchConfiguration('imu_topic')),('/odom',LaunchConfiguration('odom_topic')),
                         ('/autonomous/cmd_vel',LaunchConfiguration('cmd_vel_topic'))]),
    ])
