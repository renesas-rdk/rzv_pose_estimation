# RZV Pose Estimation

A ROS2 package for performing hand landmark estimation on Renesas RZ/V2H platform. This package combines hand detection with landmark estimation to provide detailed hand pose analysis.

## Overview

This package provides ROS2 nodes for:
- Hand detection and landmark estimation
- Support for multiple landmark estimation models
- Real-time camera-based estimation
- Static image-based estimation
- Smooth landmark tracking

## Features

- Two-stage pipeline:
  1. Hand detection using YOLOX models
  2. Landmark estimation using various models
- Support for multiple landmark models:
  - MediaPipe Hand Landmark model
  - HRNetV2 Hand Landmark model
  - RTMPose Hand model
- EMA-based landmark smoothing
- Integration with Foxglove Studio for visualization
- Multi-threaded processing support

## Launch Files

### Camera-based Estimation
```bash
# Hand landmark estimation using camera input
ros2 launch rzv_pose_estimation camera_hand_landmark_estimation.launch.py
```

### Static Image Estimation
```bash
# Hand landmark estimation on static image
ros2 launch rzv_pose_estimation static_hand_landmark_estimation.launch.py
```

## Configuration

Each launch file provides configurable parameters:
- Landmark model selection
- Processing queue size
- Confidence threshold
- Smoothing settings:
  - Enable/disable smoothing
  - Smoothing factor
- Processing thread count

## Dependencies

- ROS2
- OpenCV
- rzv_model package
- Foxglove keypoint publisher (for visualization)
- v4l2_camera (for camera input)
- image_publisher (for static images)