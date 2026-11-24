# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, LogInfo,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

from launch_ros.actions import Node

def generate_launch_description():

    # =====================================
    # Package directories
    # =====================================

    pkg_description = get_package_share_directory(
        'mobile_robot_description'
    )

    pkg_navigation = get_package_share_directory(
        'mobile_robot_navigation'
    )

    pkg_nav2_bringup = get_package_share_directory(
        'nav2_bringup'
    )

    pkg_moveit = get_package_share_directory(
        'mobile_robot_moveit_config'
    )

    # =====================================
    # Explicit navigation files
    # =====================================

    map_file = os.path.join(
        pkg_navigation,
        'maps',
        'mobile_robot_map.yaml'
    )

    nav2_params_file = os.path.join(
        pkg_navigation,
        'config',
        'nav2_params.yaml'
    )

    # =====================================
    # Gazebo + robot
    # =====================================

    # With manual control the control mux sits in front of the wheels:
    # they obey cmd_vel_robot, and Nav2 / the mission go through the mux
    manual_control = LaunchConfiguration('manual_control')
    wheel_topic = PythonExpression([
        "'cmd_vel_robot' if '", manual_control, "' == 'true' else 'cmd_vel'"
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_description,
                'launch',
                'gazebo.launch.py'
            )
        ),
        launch_arguments={'cmd_vel_topic': wheel_topic}.items()
    )

    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('mobile_robot_control'),
                'launch',
                'manual_control.launch.py'
            )
        ),
        condition=IfCondition(manual_control)
    )

    # =====================================
    # Map server + AMCL
    # =====================================

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_nav2_bringup,
                'launch',
                'localization_launch.py'
            )
        ),
        launch_arguments={
            'map': map_file,
            'params_file': nav2_params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items()
    )

    # =====================================
    # Nav2
    # =====================================

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_nav2_bringup,
                'launch',
                'navigation_launch.py'
            )
        ),
        launch_arguments={
            'params_file': nav2_params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items()
    )

    # =====================================
    # MoveIt 2
    # =====================================

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_moveit,
                'launch',
                'move_group.launch.py'
            )
        ),
        launch_arguments={
            'use_sim': 'true',
        }.items()
    )

    # =====================================
    # Startup sequence
    #
    # AMCL sets its own initial pose when it
    # activates (set_initial_pose in
    # nav2_params.yaml). A separate publisher
    # used to send it on a timer, which once
    # raced the startup and left AMCL several
    # metres off.
    # =====================================

    # Camera-based cube detection
    cube_detector = Node(
        package='mobile_robot_perception',
        executable='cube_detector.py',
        name='cube_detector',
        output='screen',
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'manual_control',
            default_value='false',
            description='Add the control GUI, gesture and keyboard control '
                        'and the interactive mission (mobile_robot_control)'
        ),

        LogInfo(
            msg='[Bringup] Starting Gazebo and robot controllers...'
        ),

        gazebo,

        control,

        cube_detector,

        TimerAction(
            period=9.0,
            actions=[
                LogInfo(
                    msg='[Bringup] Starting map server and AMCL...'
                ),
                localization,
            ]
        ),

        TimerAction(
            period=16.0,
            actions=[
                LogInfo(
                    msg='[Bringup] Starting Nav2...'
                ),
                navigation,
            ]
        ),

        TimerAction(
            period=18.0,
            actions=[
                LogInfo(
                    msg='[Bringup] Starting MoveIt 2...'
                ),
                move_group,
            ]
        ),
    ])
