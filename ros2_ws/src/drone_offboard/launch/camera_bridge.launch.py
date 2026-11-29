"""Bring the x500_rgbd camera into ROS 2 and publish where it is mounted.

    ros2 launch drone_offboard camera_bridge.launch.py

Starts the Gazebo -> ROS 2 bridge (clock, RGB, depth, camera_info, IMU on /imu) and two static
transforms: base_link -> camera_link (the mount) and camera_link ->
camera_optical_frame (the z-forward convention ROS uses for image data).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

# Keep in sync with the camera_link <pose> in ~/drone/sim/models/x500_rgbd/model.sdf:
# 0.2 m ahead of the centre, pitched 0.35 rad (20 deg) down.
CAMERA_X = '0.2'
CAMERA_PITCH = '0.35'


def generate_launch_description():
    bridge_config = os.path.join(get_package_share_directory('drone_offboard'),
                                 'config', 'rgbd_bridge.yaml')
    return LaunchDescription([
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='rgbd_bridge',
             parameters=[{'config_file': bridge_config}], output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_base_camera',
             arguments=['--x', CAMERA_X, '--pitch', CAMERA_PITCH,
                        '--frame-id', 'base_link', '--child-frame-id', 'camera_link']),
        # Optical frame: z forward, x right, y down. The gz camera publishes its
        # images with frame_id camera_optical_frame (<gz_frame_id> in the model).
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_camera_optical',
             arguments=['--yaw', '-1.5707963', '--roll', '-1.5707963',
                        '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame']),
    ])
