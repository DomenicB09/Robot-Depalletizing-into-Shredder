"""Ziel 1 in der Simulation: MoveIt + simulierte Controller (mock hardware) + Pick-and-Place.

  ros2 launch piper_depal ziel1_sim.launch.py               # mit RViz
  ros2 launch piper_depal ziel1_sim.launch.py use_rviz:=false cubes:=3
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_rviz = LaunchConfiguration('use_rviz')
    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('piper_with_gripper_moveit'), 'launch', 'demo.launch.py'])),
        launch_arguments={'use_rviz': use_rviz}.items())
    task = Node(
        package='piper_depal', executable='ziel1_pick_place', output='screen',
        arguments=['--cubes', LaunchConfiguration('cubes'), '--report', LaunchConfiguration('report')])
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('cubes', default_value='0', description='0 = alle Wuerfel'),
        DeclareLaunchArgument('report', default_value='ziel1_report.json'),
        DeclareLaunchArgument('exit_when_done', default_value='true'),
        demo,
        TimerAction(period=8.0, actions=[task]),     # move_group hochfahren lassen
        RegisterEventHandler(OnProcessExit(target_action=task, on_exit=[EmitEvent(event=Shutdown())]),
                             condition=None),
    ])
