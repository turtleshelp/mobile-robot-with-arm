# Copyright 2026 Muhammad Ali Sadiq (github.com/turtleshelp)
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)

project(mobile_robot_control)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Shared Python module (arm kinematics, gesture logic), also used by the
# mission node in mobile_robot_bringup
ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY
    launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/control_mux.py
    scripts/arm_teleop.py
    scripts/gesture_node.py
    scripts/control_gui.py
    scripts/voice_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
