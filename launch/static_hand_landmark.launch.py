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
        parameters=[{'filename': test_image_path, 'publish_rate': 2.0}]
    )

    # Create hand landmark node
    hand_landmark_node = Node(
        package='rzv_pose_estimation',
        executable='hand_landmark_2d',
        name='hand_landmark_2d',
        output='screen'
    )

    # Create and return launch description
    return LaunchDescription([
        image_publisher_node,
        hand_landmark_node
    ])
