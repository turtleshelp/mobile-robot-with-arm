# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0
"""Manual control on top of a running simulation: control mux, arm
teleop, gesture node, control GUI and the mission node in interactive
mode. The wheels must listen on cmd_vel_robot (mobile_manipulation.launch.py
manual_control:=true does that and includes this file)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    gestures = LaunchConfiguration('gestures')
    camera = LaunchConfiguration('camera_device')
    control_gui = LaunchConfiguration('control_gui')
    mission = LaunchConfiguration('mission')
    voice = LaunchConfiguration('voice')

    return LaunchDescription([

        DeclareLaunchArgument(
            'gestures', default_value='true',
            description='Run the webcam gesture node'),
        DeclareLaunchArgument(
            'camera_device', default_value='/dev/video0',
            description='Webcam for gesture control'),
        DeclareLaunchArgument(
            'control_gui', default_value='true',
            description='Open the control GUI'),
        DeclareLaunchArgument(
            'voice', default_value='true',
            description='Offline voice commands from the default '
                        'microphone (needs the desktop audio server)'),
        DeclareLaunchArgument(
            'mission', default_value='true',
            description='Run the pick-and-place mission in interactive '
                        'mode (it runs while the mode is Automatic)'),

        Node(
            package='mobile_robot_control',
            executable='control_mux.py',
            name='control_mux',
            output='screen',
        ),

        Node(
            package='mobile_robot_control',
            executable='arm_teleop.py',
            name='arm_teleop',
            output='screen',
        ),

        Node(
            package='mobile_robot_control',
            executable='gesture_node.py',
            name='gesture_node',
            output='screen',
            parameters=[{'device': camera}],
            condition=IfCondition(gestures),
        ),

        Node(
            package='mobile_robot_control',
            executable='control_gui.py',
            name='control_gui',
            output='screen',
            # Closing the control window ends the whole session
            on_exit=Shutdown(),
            condition=IfCondition(control_gui),
        ),

        Node(
            package='mobile_robot_control',
            executable='voice_node.py',
            name='voice_node',
            output='screen',
            condition=IfCondition(voice),
        ),

        Node(
            package='mobile_robot_bringup',
            executable='mobile_manipulation_mission.py',
            name='mobile_manipulation_mission',
            output='screen',
            parameters=[{'wait_for_auto': True}],
            condition=IfCondition(mission),
        ),
    ])
