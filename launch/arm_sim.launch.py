import os

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    pkg_share = FindPackageShare('dc_motor_arm')

    urdf_file = PathJoinSubstitution([
        pkg_share, 'urdf', 'robotic_arm.urdf'
    ])

    world_file = PathJoinSubstitution([
        pkg_share, 'worlds', 'motor_lab.sdf'
    ])

    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            ])
        ),
        launch_arguments={
            'gz_args': ['-r ', world_file]
        }.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'dc_motor_arm',
            '-z', '0.04'
        ],
        output='screen'
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    load_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager'
        ],
        output='screen'
    )

    load_shoulder_effort_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'shoulder_effort_controller',
            '--controller-manager', '/controller_manager'
        ],
        output='screen'
    )

    load_arm_position_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_position_controller',
            '--controller-manager', '/controller_manager'
        ],
        output='screen'
    )

    dc_motor_model = Node(
        package='dc_motor_arm',
        executable='dc_motor_model',
        parameters=[{
            'use_sim_time': True
        }],
        output='screen'
    )

    spawn_jsb_after_robot = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot,
            on_exit=[load_joint_state_broadcaster],
        )
    )

    spawn_effort_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_joint_state_broadcaster,
            on_exit=[load_shoulder_effort_controller],
        )
    )

    spawn_position_after_effort = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_shoulder_effort_controller,
            on_exit=[load_arm_position_controller],
        )
    )

    start_motor_after_effort = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_shoulder_effort_controller,
            on_exit=[dc_motor_model],
        )
    )

    return LaunchDescription([
        gazebo,
        clock_bridge,
        robot_state_publisher,
        TimerAction(
            period=3.0,
            actions=[spawn_robot]
        ),
        spawn_jsb_after_robot,
        spawn_effort_after_jsb,
        spawn_position_after_effort,
        start_motor_after_effort,
    ])
