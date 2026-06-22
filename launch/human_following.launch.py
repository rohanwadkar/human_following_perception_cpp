"""
human_following.launch.py
=========================
Starts all 3 C++ nodes of the Human Following Perception Stack.

Note: ROS2 launch files are always written in Python regardless of
whether the nodes themselves are C++ or Python. This is just the
orchestration layer — it doesn't run any Python in the actual nodes.

Usage:
  ros2 launch human_following_perception human_following.launch.py

Optional overrides:
  ros2 launch human_following_perception human_following.launch.py \
      camera_index:=1 prototxt_path:=/path/to/deploy.prototxt \
      model_path:=/path/to/model.caffemodel
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg       = get_package_share_directory('human_following_perception')
    params    = os.path.join(pkg, 'config', 'params.yaml')

    # ── CLI arguments ─────────────────────────────────────────────────────────
    args = [
        DeclareLaunchArgument('camera_index',  default_value='0',
            description='OpenCV camera device index'),
        DeclareLaunchArgument('prototxt_path',
            default_value='MobileNetSSD_deploy.prototxt',
            description='Path to MobileNet-SSD .prototxt file'),
        DeclareLaunchArgument('model_path',
            default_value='MobileNetSSD_deploy.caffemodel',
            description='Path to MobileNet-SSD .caffemodel file'),
    ]

    # ── Node 1: Webcam + OpenCV DNN detection ─────────────────────────────────
    perception = Node(
        package='human_following_perception',
        executable='perception_node',
        name='perception_node',
        output='screen',
        parameters=[
            params,
            {
                'camera_index':  LaunchConfiguration('camera_index'),
                'prototxt_path': LaunchConfiguration('prototxt_path'),
                'model_path':    LaunchConfiguration('model_path'),
            }
        ],
    )

    # ── Node 2: IoU tracker + target selection ────────────────────────────────
    tracker = Node(
        package='human_following_perception',
        executable='tracker_node',
        name='tracker_node',
        output='screen',
        parameters=[params],
    )

    # ── Node 3: ROS2 publisher + RViz markers ─────────────────────────────────
    publisher = Node(
        package='human_following_perception',
        executable='publisher_node',
        name='publisher_node',
        output='screen',
        parameters=[params],
    )

    return LaunchDescription(args + [perception, tracker, publisher])
