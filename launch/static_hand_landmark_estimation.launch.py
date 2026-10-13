# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
#
# Unless otherwise expressly agreed in writing between Renesas and you: 1) you may not use, copy, modify, distribute,
# display, or perform the contents; 2) you may not use any name or mark of Renesas for advertising or publicity
# purposes or in connection with your use of the contents; 3) RENESAS MAKES NO WARRANTY OR REPRESENTATIONS ABOUT THE
# SUITABILITY OF THE CONTENTS FOR ANY PURPOSE; THE CONTENTS ARE PROVIDED "AS IS" WITHOUT ANY EXPRESS OR IMPLIED
# WARRANTY, INCLUDING THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
# NON-INFRINGEMENT; AND 4) RENESAS SHALL NOT BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, OR CONSEQUENTIAL DAMAGES,
# INCLUDING DAMAGES RESULTING FROM LOSS OF USE, DATA, OR PROJECTS, WHETHER IN AN ACTION OF CONTRACT OR TORT, ARISING
# OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THE CONTENTS. Third-party contents included in this file may
# be subject to different terms.
# *********************************************************************************************************************

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import FrontendLaunchDescriptionSource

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
            ('/camera_info', '/camera_info'),
             ('/image_raw', '/image_raw'),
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
            ('/image_raw', '/image_raw'),
            # publish hand landmark topic
            ('/bounding_box', '/hand_landmark_estimation/bounding_box'),
            ('/hand_landmarks', '/hand_landmark_estimation/hand_landmarks'),
            # publish inference timing topic
            ('/inference_timing', '/hand_landmark_estimation/inference_timing'),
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
            ('/keypoint_visualization', '/bbox_visualization')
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
            ('/keypoint_visualization', '/landmarks_visualization')
        ],
        output='screen'
    )

    # Add inference timing overlay node — displays pre/inference/post times as a Foxglove text overlay
    inference_timing_overlay_node = Node(
        package='foxglove_keypoint_publisher',
        executable='inference_timing_overlay_node',
        name='inference_timing_overlay_node',
        remappings=[
            # subscribe to inference timing topic
            ('/inference_timing', '/hand_landmark_estimation/inference_timing'),
            # publish overlay annotations
            ('/inference_timing_visualization', '/inference_timing_visualization'),
        ],
        output='screen'
    )

    # Foxglove bridge for visualization in Foxglove Studio
    foxglove_bridge_launch = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(
            os.path.join(get_package_share_directory('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml')
        )
    )

    # Create and return launch description
    return LaunchDescription([
        # Inference runs on DRP-AI; more TVM threads only busy-wait on the CPU
        SetEnvironmentVariable('TVM_NUM_THREADS', '1'),
        image_publisher_node,
        hand_landmark_estimation_node,
        foxglove_hand_bbox_publisher_node,
        foxglove_hand_landmark_publisher_node,
        inference_timing_overlay_node,
        foxglove_bridge_launch
    ])
