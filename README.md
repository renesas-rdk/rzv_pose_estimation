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
- EMA-based landmark smoothing
- Integration with Foxglove Studio for visualization
- Multi-threaded processing support

## Nodes

### HandLandmarkEstimation

This node performs hand detection and landmark estimation on incoming image streams.

#### Parameters

| Parameter Name | Data Type | Default | Description |
|----------------|-----------|---------|-------------|
| `landmark_model_path` | string | "" | Path to the landmark model file |
| `hand_detect_model_path` | string | "" | Path to the hand detection model file |
| `processing_queue_size` | int | 1 | Size of the image processing queue |
| `confidence_threshold` | float | 0.5 | Threshold for detection confidence |
| `processing_threads` | int | 1 | Number of processing threads |
| `landmark_model_type` | string | "hrnetv2_hand_landmark" | Type of landmark model (options: "hrnetv2_hand_landmark", "mediapipe_hand_landmark") |
| `smoothing_enabled` | bool | true | Whether to enable landmark smoothing |
| `smoothing_factor` | double | 0.7 | Smoothing factor for EMA (0-1, higher = more smoothing) |
| `bbox_expansion_scale` | float | 1.0 | Scale factor applied to the detected bbox before landmark estimation |
| `bbox_size_threshold` | int | 48 | Minimum bbox width/height (px) for a detection to be considered at all (noise floor) |
| `palm_size_threshold` | double | 0.0 | Minimum palm size in px (wrist→MCP) for a hand to count as the foreground main hand. Pose-invariant, so it separates near/far hands regardless of fist/open. `0.0` disables the filter |
| `max_landmark_candidates` | int | 2 | Run landmark inference on at most this many largest bboxes per frame (top-K). Caps landmark inferences/frame |
| `landmark_confidence_threshold` | double | 0.0 | Minimum mean keypoint confidence for a landmark result to be published. Drops crops the landmark model does not recognise as a hand. `0.0` disables the check |
| `roi_tracking_enabled` | bool | false | Follow the hand from its own landmarks: crop a tight square around the previous frame's landmarks, rotated so the fingers point up, and run the hand detector only when the hand is lost. Needs a landmark model whose keypoint confidence reports hand presence (MediaPipe); use together with `landmark_confidence_threshold` |

#### Main-hand selection

Only a single **main hand** (the one closest to the camera) is published per frame; background
hands are ignored. Each frame:

1. YOLOX hand detection runs **once** and produces all candidate bboxes.
2. Candidates clearing `bbox_size_threshold` are sorted by area; the largest
   `max_landmark_candidates` are kept.
3. The landmark model runs on each kept candidate, and the hand with the **largest palm size**
   (wrist→MCP distance) that also clears `palm_size_threshold` is selected as the main hand.
   Palm size is pose-invariant, so a near fist is correctly preferred over a far open hand even
   though the open hand has a bigger bbox.
4. If no candidate clears `palm_size_threshold`, an empty `bounding_box` and `hand_landmarks` are
   published (background-only frames are ignored).

> **Note (latency vs. accuracy):** with the default `max_landmark_candidates: 2`, a single hand
> costs one landmark inference; only multi-hand frames cost more (up to K). If the main hand is
> not among the K largest bboxes (e.g. one near fist plus two far open hands), it can still be
> missed - raise `max_landmark_candidates` to trade latency for robustness.

#### Subscriptions

| Topic | Type | Description |
|-------|------|-------------|
| `/image_raw` | `sensor_msgs/msg/Image` | Input images for pose estimation |

#### Publishers

| Topic | Type | Description |
|-------|------|-------------|
| `bounding_box` | `geometry_msgs/msg/PoseArray` | Hand detection results as pose arrays |
| `hand_landmarks` | `geometry_msgs/msg/PoseArray` | Hand landmark results as pose arrays |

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

## Launch File Parameters

### camera_hand_landmark_estimation.launch.py

| Node | Parameter | Default | Description |
|------|-----------|---------|-------------|
| v4l2_camera | video_device | /dev/video0 | Camera device path |
| v4l2_camera | output_encoding | yuv422_yuy2 | Image encoding format |
| v4l2_camera | image_size | [640, 480] | Camera resolution |
| hand_landmark_estimation | landmark_model_type | hrnetv2_hand_landmark | Landmark model type |
| hand_landmark_estimation | processing_queue_size | 1 | Queue size for processing |
| hand_landmark_estimation | confidence_threshold | 0.5 | Confidence threshold |
| hand_landmark_estimation | smoothing_enabled | true | Enable landmark smoothing |
| hand_landmark_estimation | smoothing_factor | 0.7 | Smoothing factor |

### static_hand_landmark_estimation.launch.py

| Node | Parameter | Default | Description |
|------|-----------|---------|-------------|
| image_publisher | filename | config/test/hand_5.png | Test image path |
| image_publisher | publish_rate | 1.0 | Image publishing rate in Hz |
| hand_landmark_estimation | landmark_model_type | hrnetv2_hand_landmark | Landmark model type |
| hand_landmark_estimation | processing_queue_size | 1 | Queue size for processing |
| hand_landmark_estimation | confidence_threshold | 0.5 | Confidence threshold |
| hand_landmark_estimation | smoothing_enabled | true | Enable landmark smoothing |
| hand_landmark_estimation | smoothing_factor | 0.7 | Smoothing factor |

## Usage Examples

### Running with Custom Parameters

```bash
# Run with custom model type
ros2 run rzv_pose_estimation hand_landmark_estimation --ros-args -p landmark_model_type:=mediapipe_hand_landmark

# Run with custom model paths
ros2 run rzv_pose_estimation hand_landmark_estimation --ros-args -p landmark_model_path:=/path/to/landmark/model -p hand_detect_model_path:=/path/to/detection/model

# Run with modified smoothing
ros2 run rzv_pose_estimation hand_landmark_estimation --ros-args -p smoothing_enabled:=false -p smoothing_factor:=0.5
```

### Topic Remapping

```bash
# Remap input image topic
ros2 run rzv_pose_estimation hand_landmark_estimation --ros-args --remap /image_raw:=/camera/image_raw

# Remap output landmark topic
ros2 run rzv_pose_estimation hand_landmark_estimation --ros-args --remap hand_landmarks:=/pose/hand_landmarks
```

### Launch File Customization

```bash
# Launch with custom camera device
ros2 launch rzv_pose_estimation camera_hand_landmark_estimation.launch.py video_device:=/dev/video1

# Launch with custom model type
ros2 launch rzv_pose_estimation camera_hand_landmark_estimation.launch.py landmark_model_type:=mediapipe_hand_landmark

# Launch with modified smoothing
ros2 launch rzv_pose_estimation static_hand_landmark_estimation.launch.py smoothing_enabled:=false smoothing_factor:=0.5
```

## Model Performance Comparison

| Model Type | Accuracy | Speed | Memory Usage | Notes |
|------------|----------|-------|--------------|-------|
| hrnetv2_hand_landmark | High | Medium | Medium | Best balance of accuracy and speed |
| mediapipe_hand_landmark | Medium | Fast | Low | Provides additional hand orientation data |

## Integration with Other Packages

### Visualization with Foxglove

The package is designed to work with the foxglove_keypoint_publisher for visualization:

```bash
# First run hand landmark estimation
ros2 launch rzv_pose_estimation camera_hand_landmark_estimation.launch.py

# Then run the visualization node for bounding boxes
ros2 run foxglove_keypoint_publisher foxglove_keypoint_publisher_node --ros-args -p config_file:=$(ros2 pkg prefix foxglove_keypoint_publisher)/share/foxglove_keypoint_publisher/config/poses/bounding_box.yaml --remap /keypoint_poses:=/bounding_box

# And another for hand landmarks
ros2 run foxglove_keypoint_publisher foxglove_keypoint_publisher_node --ros-args -p config_file:=$(ros2 pkg prefix foxglove_keypoint_publisher)/share/foxglove_keypoint_publisher/config/poses/hand_landmarks.yaml --remap /keypoint_poses:=/hand_landmarks
```

## Dependencies

- ROS2
- OpenCV
- rzv_model and rzv_<AI-model-related> packages
- image_publisher (for static images)
- v4l2_camera (for camera input)
- foxglove_keypoint_publisher (for visualization)