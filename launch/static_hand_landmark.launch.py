import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Get the package directory
    pkg_dir = get_package_share_directory('rzv_pose_estimation')

    # Path to the test image
    test_image_path = os.path.join(pkg_dir, 'config/test/hand.jpg')

    # Create image publisher node
    image_publisher_node = Node(
        package='image_publisher',
        executable='image_publisher_node',
        name='image_publisher',
        parameters=[{
            'filename': test_image_path,
            'publish_rate': 1.0
        }],
        remappings=[
            ('/camera_info', '/image_publisher/camera_info'),
             ('/image_raw', '/image_publisher/image_raw'),
       ]
    )

    # Create hand landmark node
    hand_landmark_node = Node(
        package='rzv_pose_estimation',
        executable='hand_landmark_2d',
        name='hand_landmark_2d',
        parameters=[{
            'image_topic': '/image_publisher/image_raw',
            'processing_queue_size': 1,
            'debug': True,  # Enable debug mode
        }],
        remappings=[
            ('debug/converted_image', '/hand_landmark_2d/debug/converted_image'),
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', 'DEBUG']
    )

    # Create and return launch description
    return LaunchDescription([
        image_publisher_node,
        hand_landmark_node
    ])
