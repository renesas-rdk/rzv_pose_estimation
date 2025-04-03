import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # Create image publisher node
    pkg_dir = get_package_share_directory('rzv_pose_estimation')
    test_image_path = os.path.join(pkg_dir, 'config/test/hand_5.png')
    image_publisher_node = Node(
        package='image_publisher',
        executable='image_publisher_node',
        name='image_publisher',
        parameters=[{
            'filename': test_image_path,
            'publish_rate': 1.0
        }],
        remappings=[
            # publish camera info and image raw topics
            ('/camera_info', '/image_publisher/camera_info'),
             ('/image_raw', '/image_publisher/image_raw'),
       ]
    )

    # Create hand landmark node
    hand_landmark_estimation_node = Node(
        package='rzv_pose_estimation',
        executable='hand_landmark_estimation',
        name='hand_landmark_estimation',
        parameters=[{
            'processing_queue_size': 1,
            'confidence_threshold': 0.4,
            'landmark_model_type': 'rtmpose_hand', # 'rtmpose_hand' or 'hrnetv2_hand_landmark' or 'mediapipe_hand_landmark'
        }],
        remappings=[
            # subscribe to image raw topic
            ('/image_raw', '/image_publisher/image_raw'),
            # publish hand landmark topic
            ('/bounding_box', '/hand_landmark_estimation/bounding_box'),
            ('/hand_landmarks', '/hand_landmark_estimation/hand_landmarks'),
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', 'INFO']
    )

    # Add foxglove keypoint publisher node for bounding box visualization
    pkg_dir = get_package_share_directory('foxglove_keypoint_publisher')
    pose_config_path = os.path.join(pkg_dir, 'config/poses/bounding_box.yaml')
    foxglove_hand_bbox_publisher_node = Node(
        package='foxglove_keypoint_publisher',
        executable='foxglove_keypoint_publisher_node',
        name='foxglove_hand_bbox_publisher',
        parameters=[{
            'config_file': pose_config_path,
        }],
        remappings=[
            # subscribe to bounding box topic
            ('/keypoint_poses', '/hand_landmark_estimation/bounding_box'),
            # publish visualization topic
            ('/keypoint_visualization', '/hand_landmark_estimation/bbox_visualization')
        ],
        output='screen'
    )

    # Add foxglove keypoint publisher node for hand landmark visualization
    pkg_dir = get_package_share_directory('foxglove_keypoint_publisher')
    pose_config_path = os.path.join(pkg_dir, 'config/poses/hand_landmarks.yaml')
    foxglove_hand_landmark_publisher_node = Node(
        package='foxglove_keypoint_publisher',
        executable='foxglove_keypoint_publisher_node',
        name='foxglove_hand_landmark_publisher',
        parameters=[{
            'config_file': pose_config_path,
        }],
        remappings=[
            # subscribe to bounding box topic
            ('/keypoint_poses', '/hand_landmark_estimation/hand_landmarks'),
            # publish visualization topic
            ('/keypoint_visualization', '/hand_landmark_estimation/landmarks_visualization')
        ],
        output='screen'
    )

    # Create and return launch description
    return LaunchDescription([
        image_publisher_node,
        hand_landmark_estimation_node,
        foxglove_hand_bbox_publisher_node,
        foxglove_hand_landmark_publisher_node
    ])
