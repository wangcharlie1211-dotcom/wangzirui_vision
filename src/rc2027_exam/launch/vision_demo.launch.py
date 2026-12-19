"""本地练习入口。启动学生相机、仿真和三个节点，默认只预览。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    folder = Path(get_package_share_directory('rc2027_exam')) / 'launch'
    def include(name, values):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(folder / name)), launch_arguments=values.items())
    opts = {'drive':'false', 'gui':'true', 'rviz':'true', 'cube_preset':'random', 'cube_seed':''}
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k,v in opts.items()],
        include('exam_sim.launch.py', {
            'track':'vision', 'sensor_profile':'student',
            **{key:LaunchConfiguration(key) for key in ('gui','rviz','cube_preset','cube_seed')}}),
        include('student_vision_task.launch.py', {'drive': LaunchConfiguration('drive')})
    ])
