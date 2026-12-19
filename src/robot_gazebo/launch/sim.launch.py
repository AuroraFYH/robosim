import runpy
import os
from launch.actions import OpaqueFunction
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import Shutdown


def generate_launch_description():
    root = Path(get_package_share_directory('robot_gazebo'))
    gazebo = Path(get_package_share_directory('gazebo_ros')) / 'launch/gazebo.launch.py'
    defaults = {'x': '-6', 'y': '0', 'z': '0.142', 'yaw': '0'}
    pose = [arg for k in defaults for arg in ('-Y' if k == 'yaw' else '-'+k, LaunchConfiguration(k))]
    enabled = IfCondition(LaunchConfiguration('robot'))
    output = Path(os.environ.get("ROBOSIM_OUTPUT", str(Path.home()/".ros/robosim")))
    def rig(context):
        output.mkdir(parents=True, exist_ok=True)
        build = runpy.run_path(str(root/"scripts/rig.py"))["generate"]
        build(root, LaunchConfiguration("config").perform(context), LaunchConfiguration("profile").perform(context), output)
        return []
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='true'),
        DeclareLaunchArgument("scene", default_value="basic", choices=["basic","park"]),
        DeclareLaunchArgument("rviz", default_value="false"),
        Node(package="tf2_ros", executable="static_transform_publisher", name="view_origin",
             arguments=["--frame-id","world","--child-frame-id","t01_view_origin"],
             condition=IfCondition(LaunchConfiguration("rviz")), parameters=[{"use_sim_time": True}]),
        Node(package="rviz2", executable="rviz2",arguments=["-d",str(root/"config/sim.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz")), parameters=[{"use_sim_time": True}]),
        DeclareLaunchArgument('lockstep', default_value='true'),
        DeclareLaunchArgument('config', default_value=str(root / 'config/rig.yaml')),
        DeclareLaunchArgument('profile', default_value='ideal', choices=['ideal', 'noisy']),
        OpaqueFunction(function=rig, condition=enabled),
        Node(package='robot_gazebo', executable='truth.py', condition=enabled,
             arguments=[str(output/'calibration.yaml')], parameters=[{'use_sim_time': True}],
             on_exit=Shutdown(), output='screen'),
        Node(package='robot_gazebo', executable='sensors.py', condition=enabled,
             arguments=[str(output/'calibration.yaml')], parameters=[{'use_sim_time': True}],
             on_exit=Shutdown(), output='screen'),
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', str(root.parent.parent / 'lib') + ':' + os.getenv('GAZEBO_PLUGIN_PATH','')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo)),
            launch_arguments={'world': [str(root / 'worlds')+'/',LaunchConfiguration('scene'),'.world'],
                              'params_file': str(root / 'config/clock.yaml'),
                              'server_required': 'true', 'gui_required': 'true'}.items()),
        Node(package='gazebo_ros', executable='spawn_entity.py', condition=enabled,
             arguments=['-entity', 'rover', '-file', str(output / 'rover.sdf'), *pose],
             output='screen'),
        Node(package='robot_gazebo', executable='drive_guard.py', condition=enabled,
             parameters=[str(root / 'config/limits.yaml'), {'use_sim_time': True}],
             on_exit=Shutdown(), output='screen'),
    ])
