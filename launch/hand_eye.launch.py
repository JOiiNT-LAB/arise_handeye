# Copyright 2026 JOiiNT-LAB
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
Hand-eye calibration for one robot.

    ros2 launch arise_handeye hand_eye.launch.py robot:=fr3_real            # automatic
    ros2 launch arise_handeye hand_eye.launch.py robot:=fr3_real mode:=manual

The robot stack (arm controller, /fk_pose, camera) must already run. aruco_single is started
here only with start_aruco:=true: arise_arm_controller's robot_vision_ik_traj_setup.launch.py
already starts it.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


# RViz fixed frame per robot (the base frame of its /fk_pose)
BASE_FRAMES = {'fr3_real': 'panda_link0', 'fr3': 'fr3_link0', 'ur10e': 'base_link'}
# The real FR3's /robot_description points to meshes this machine does not have: the view
# shows a copy built from franka_description_panda_legacy (same as its rviz_bridge.launch.py).
DESCRIPTION_TOPICS = {'fr3_real': '/robot_description_rviz'}


def _rviz(context):
    robot = LaunchConfiguration('robot').perform(context)
    config = PathJoinSubstitution(
        [FindPackageShare('arise_handeye'), 'rviz', 'auto_calibration.rviz'])
    show = IfCondition(LaunchConfiguration('rviz'))
    nodes = [Node(package='rviz2', executable='rviz2', name='hand_eye_rviz', output='log',
                  arguments=['-d', config, '-f', BASE_FRAMES.get(robot, 'base_link')],
                  remappings=[('/robot_description',
                               DESCRIPTION_TOPICS.get(robot, '/robot_description'))],
                  condition=show)]
    if robot == 'fr3_real':
        try:  # optional: without that package the view simply has no robot model
            xacro = os.path.join(get_package_share_directory('franka_description_panda_legacy'),
                                 'robots', 'panda_kinematic.urdf.xacro')
        except PackageNotFoundError:
            return nodes
        # joint_states remapped to nothing: no TF from here, the real robot already publishes it
        nodes.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='hand_eye_robot_model', output='log', condition=show,
            parameters=[{'robot_description': ParameterValue(
                Command(['xacro ', xacro, ' hand:=true']), value_type=str)}],
            remappings=[('robot_description', '/robot_description_rviz'),
                        ('joint_states', '/hand_eye_robot_model/unused_joint_states')]))
    return nodes


def generate_launch_description():
    arg = LaunchConfiguration
    args = [
        DeclareLaunchArgument('robot', default_value='fr3_real',
                              description='config/<robot>.yaml: fr3_real, fr3 (Gazebo), ur10e'),
        DeclareLaunchArgument('mode', default_value='auto', description='auto or manual'),
        DeclareLaunchArgument('start', default_value='false',
                              description='auto mode: start at once, not on /auto_calibrate'),
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='auto mode: plan and show the poses, do not move'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='open the RViz view of the calibration'),
        DeclareLaunchArgument('start_aruco', default_value='false'),
        DeclareLaunchArgument('marker_id', default_value='26'),
        DeclareLaunchArgument('marker_size', default_value='0.15', description='side in metres'),
        DeclareLaunchArgument('image_topic', default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument('camera_info_topic',
                              default_value='/camera/camera/color/camera_info'),
    ]
    config = PathJoinSubstitution(
        [FindPackageShare('arise_handeye'), 'config', [arg('robot'), '.yaml']])

    aruco = Node(
        package='aruco_ros', executable='single', name='aruco_single', output='screen',
        parameters=[{
            'marker_size': arg('marker_size'), 'marker_id': arg('marker_id'),
            'camera_frame': 'camera_color_optical_frame', 'marker_frame': 'aruco_marker',
            'reference_frame': 'camera_color_optical_frame',
        }],
        remappings=[('/image', arg('image_topic')), ('/camera_info', arg('camera_info_topic'))],
        condition=IfCondition(arg('start_aruco')))
    auto = Node(
        package='arise_handeye', executable='auto_calibrator', output='screen',
        parameters=[config, {'start_on_launch': arg('start'), 'dry_run': arg('dry_run'),
                             'marker_size': ParameterValue(arg('marker_size'), value_type=float),
                             'camera_info_topic': arg('camera_info_topic')}],
        condition=LaunchConfigurationEquals('mode', 'auto'))
    manual = Node(
        package='arise_handeye', executable='hand_eye_calibration_node',
        output='screen', parameters=[config],
        condition=LaunchConfigurationEquals('mode', 'manual'))
    return LaunchDescription(args + [aruco, auto, manual, OpaqueFunction(function=_rviz)])
