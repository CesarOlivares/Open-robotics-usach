# Copyright 2026 Cesar Olivares Lavalovich
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Visualiza el KUKA KR 4 R600 sobre su pedestal en RViz, con sliders por eje.

No usa Gazebo ni ros2_control: sirve para revisar el modelo (R3, R4, R5).

Nodos:
    robot_state_publisher      lee el URDF (parámetro robot_description) y,
                               con los ángulos de /joint_states, publica la
                               TF de cada link en /tf y /tf_static.
    joint_state_publisher_gui  un slider por eje (A1 a A6), con los rangos del
                               fabricante; arranca en el HOME de KUKA.
    rviz2                      dibuja RobotModel y TF.

Uso:
    ros2 launch kr4_description display_launch.py
    ros2 launch kr4_description display_launch.py use_gui:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Crea la descripción de lanzamiento de la visualización en RViz."""
    pkg_share = get_package_share_directory('kr4_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.xacro')
    rviz_file = os.path.join(pkg_share, 'rviz', 'display.rviz')
    home_pose_file = os.path.join(pkg_share, 'config', 'home_pose.yaml')

    use_gui = LaunchConfiguration('use_gui')

    # El .xacro se procesa al lanzar: el resultado (URDF en texto) es el
    # parámetro robot_description de robot_state_publisher.
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_gui', default_value='true',
            description='true: sliders (joint_state_publisher_gui); '
                        'false: articulaciones fijas en el HOME'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            parameters=[home_pose_file],
            condition=IfCondition(use_gui),
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            parameters=[home_pose_file],
            condition=UnlessCondition(use_gui),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file],
            output='screen',
        ),
    ])
