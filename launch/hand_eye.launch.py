"""
Hand-eye calibration for one robot.

    ros2 launch hand_eye_calibration_ros2 hand_eye.launch.py robot:=fr3_real            # automatic
    ros2 launch hand_eye_calibration_ros2 hand_eye.launch.py robot:=fr3_real mode:=manual

The robot stack (arm controller, /fk_pose, camera) must already run. aruco_single is started
here only with start_aruco:=true: generic_arm_controller's robot_vision_ik_traj_setup.launch.py
already starts it.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# RViz fixed frame per robot (the base frame of its /fk_pose)
BASE_FRAMES = {'fr3_real': 'panda_link0', 'fr3': 'fr3_link0', 'ur10e': 'base_link'}
# The real FR3's /robot_description points to meshes this machine does not have: its copy
# with local meshes comes from franka_description_panda_legacy's rviz_bridge.launch.py.
DESCRIPTION_TOPICS = {'fr3_real': '/robot_description_rviz'}


def _rviz(context):
    robot = LaunchConfiguration('robot').perform(context)
    config = PathJoinSubstitution(
        [FindPackageShare('hand_eye_calibration_ros2'), 'rviz', 'auto_calibration.rviz'])
    return [Node(package='rviz2', executable='rviz2', name='hand_eye_rviz', output='log',
                 arguments=['-d', config, '-f', BASE_FRAMES.get(robot, 'base_link')],
                 remappings=[('/robot_description',
                              DESCRIPTION_TOPICS.get(robot, '/robot_description'))],
                 condition=IfCondition(LaunchConfiguration('rviz')))]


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
        DeclareLaunchArgument('rviz', default_value='false',
                              description='open the RViz view of the calibration'),
        DeclareLaunchArgument('start_aruco', default_value='false'),
        DeclareLaunchArgument('marker_id', default_value='26'),
        DeclareLaunchArgument('marker_size', default_value='0.15', description='side in metres'),
        DeclareLaunchArgument('image_topic', default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument('camera_info_topic',
                              default_value='/camera/camera/color/camera_info'),
    ]
    config = PathJoinSubstitution(
        [FindPackageShare('hand_eye_calibration_ros2'), 'config', [arg('robot'), '.yaml']])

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
        package='hand_eye_calibration_ros2', executable='auto_calibrator', output='screen',
        parameters=[config, {'start_on_launch': arg('start'), 'dry_run': arg('dry_run')}],
        condition=LaunchConfigurationEquals('mode', 'auto'))
    manual = Node(
        package='hand_eye_calibration_ros2', executable='hand_eye_calibration_node',
        output='screen', parameters=[config],
        condition=LaunchConfigurationEquals('mode', 'manual'))
    return LaunchDescription(args + [aruco, auto, manual, OpaqueFunction(function=_rviz)])
