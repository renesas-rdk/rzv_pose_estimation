import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # Create camera node using v4l2_camera
    # Puplishes images via default /image_raw topic
    camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='v4l2_camera',
        parameters=[{
            'video_device': '/dev/video0',
            'output_encoding': 'yuv422_yuy2',
            'image_size': [640, 480] # make sure to set the correct image size
        }]
    )

    # Create hand landmark node
    hand_landmark_estimation_node = Node(
        package='rzv_pose_estimation',
        executable='hand_landmark_estimation',
        name='hand_landmark_estimation',
        parameters=[{
            'processing_queue_size': 1,
            'confidence_threshold': 0.4,
        }],
        remappings=[
            # subscribe to image raw topic
            ('/image_raw', '/image_raw'),
            # publish hand landmark topic
            ('/hand_landmarks', '/hand_landmark_estimation/hand_landmarks'),
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', 'INFO']
    )

    # Add foxglove keypoint publisher node for bounding box visualization
    pkg_dir = get_package_share_directory('foxglove_keypoint_publisher')
    pose_config_path = os.path.join(pkg_dir, 'config/poses/hand_landmarks.yaml')
    foxglove_hand_bbox_publisher_node = Node(
        package='foxglove_keypoint_publisher',
        executable='foxglove_keypoint_publisher_node',
        name='foxglove_hand_bbox_publisher',
        parameters=[{
            'config_file': pose_config_path,
        }],
        remappings=[
            # subscribe to bounding box topic
            ('/keypoint_poses', '/hand_landmark_estimation/hand_landmarks'),
            # publish visualization topic
            ('/keypoint_visualization', '/keypoint_visualization')
        ],
        output='screen'
    )

    # Create and return launch description
    return LaunchDescription([
        camera_node,
        hand_landmark_estimation_node,
        foxglove_hand_bbox_publisher_node
    ])
