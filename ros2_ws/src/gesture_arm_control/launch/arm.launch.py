"""Starts the simulated arm, MoveIt, the command node and RViz.

Settings: rviz:=false, view:=record (only the arm, no panels), check:=true (run commands, say PASS or FAIL, and stop),
part:=all, moves, carry, steer, directions or task (what to check),
physics:=false (no MuJoCo and no block), points_file:=none (do not use or keep points saved by hand)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    model = os.path.join(get_package_share_directory('gesture_arm_description'),
                         'urdf', 'gesture_arm.urdf.xacro')
    views = os.path.join(get_package_share_directory('gesture_arm_moveit_config'), 'rviz')
    rviz_config = [views, '/', LaunchConfiguration('view'), '.rviz']
    settings = os.path.join(get_package_share_directory('gesture_arm_control'),
                            'config', 'arm.yaml')
    moveit = (
        MoveItConfigsBuilder('gesture_arm', package_name='gesture_arm_moveit_config')
        .robot_description(file_path=model)
        .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'],
                            default_planning_pipeline='ompl')
        .to_moveit_configs()
    )
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('view', default_value='arm', choices=['arm', 'record'],
                              description='RViz view: arm, or record without panels'),
        DeclareLaunchArgument('check', default_value='false', description='Test all commands'),
        DeclareLaunchArgument('part', default_value='all', description='What to check'),
        DeclareLaunchArgument('physics', default_value='true', description='Use MuJoCo'),
        DeclareLaunchArgument('points_file', description='Keeps the points saved by hand',
                              default_value=os.path.expanduser('~/gesture_arm/saved_points.json')),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[moveit.robot_description]),
        Node(package='gesture_arm_control', executable='sim_driver', output='screen',
             on_exit=Shutdown(),  # the rest is no use without it
             parameters=[settings, moveit.robot_description, {
                 'physics': ParameterValue(LaunchConfiguration('physics'), value_type=bool)}]),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[moveit.to_dict()]),
        Node(package='gesture_arm_control', executable='arm_commander', output='screen',
             parameters=[settings, moveit.robot_description,
                         {'points_file': LaunchConfiguration('points_file')}]),
        Node(package='gesture_arm_control', executable='gesture_bridge', output='screen',
             condition=UnlessCondition(LaunchConfiguration('check'))),
        Node(package='gesture_arm_view', executable='arm_view', name='rviz2', arguments=['-d', rviz_config],
             parameters=[moveit.robot_description, moveit.robot_description_semantic,
                         moveit.robot_description_kinematics, moveit.planning_pipelines,
                         moveit.joint_limits],
             on_exit=Shutdown(),  # closing the window ends everything
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='gesture_arm_control', executable='check_arm', output='screen',
             parameters=[settings, {'part': LaunchConfiguration('part')}], on_exit=Shutdown(),
             condition=IfCondition(LaunchConfiguration('check'))),
    ])
