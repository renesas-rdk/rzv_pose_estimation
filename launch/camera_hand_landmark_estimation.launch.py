import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import SetEnvironmentVariable

def generate_launch_description():
    # Set TVM_NUM_THREADS environment variable for hand landmark estimation
    set_tvm_threads = SetEnvironmentVariable('TVM_NUM_THREADS', '2')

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
            'confidence_threshold': 0.7,
            'landmark_model_type': 'mediapipe_hand_landmark', # 'rtmpose_hand' or 'hrnetv2_hand_landmark' or 'mediapipe_hand_landmark'
            'smoothing_enabled': True, # Enable EMA smoothing
            'smoothing_factor': 0.6, # (0-1), higher = more smoothing
            'bbox_expansion_scale': 1.2, # W/A since the hand detection model is not perfect
        }],
        remappings=[
            # subscribe to image raw topic
            ('/image_raw', '/image_raw'),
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
        set_tvm_threads,
        camera_node,
        hand_landmark_estimation_node,
        foxglove_hand_bbox_publisher_node,
        foxglove_hand_landmark_publisher_node
    ])
