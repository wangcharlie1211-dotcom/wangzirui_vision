"""只启动三个学生节点。直接使用本入口时默认允许仿真运动。"""
import ast
import math
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_nodes(context):
    pose = ast.literal_eval(LaunchConfiguration('start_pose').perform(context))
    if not isinstance(pose, (list, tuple)) or len(pose) != 3 or not all(map(math.isfinite, pose)):
        raise ValueError('start_pose expects [x, y, yaw_rad]')
    drive = LaunchConfiguration('drive').perform(context) == 'true'
    config = str(Path(get_package_share_directory('rc2027_exam')) / 'config/vision_dock.yaml')
    common = dict(package='rc2027_exam', output='screen', emulate_tty=True)
    return [
        Node(executable='vision_localization',
             parameters=[{'use_sim_time': True, 'start_pose': list(map(float, pose))}], **common),
        Node(executable='cube_check', parameters=[{'use_sim_time': True}], **common),
        Node(executable='student_vision_mission', arguments=['--drive'] if drive else [],
             parameters=[config, {'use_sim_time': True}], **common),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_pose', default_value='[0.0, 0.0, 0.0]'),
        DeclareLaunchArgument('drive', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=make_nodes),
    ])
