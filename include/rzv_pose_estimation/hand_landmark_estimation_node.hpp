// ********************************************************************************************************************
// Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
//
// Unless otherwise expressly agreed in writing between Renesas and you: 1) you may not use, copy, modify, distribute,
// display, or perform the contents; 2) you may not use any name or mark of Renesas for advertising or publicity
// purposes or in connection with your use of the contents; 3) RENESAS MAKES NO WARRANTY OR REPRESENTATIONS ABOUT THE
// SUITABILITY OF THE CONTENTS FOR ANY PURPOSE; THE CONTENTS ARE PROVIDED "AS IS" WITHOUT ANY EXPRESS OR IMPLIED
// WARRANTY, INCLUDING THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
// NON-INFRINGEMENT; AND 4) RENESAS SHALL NOT BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, OR CONSEQUENTIAL DAMAGES,
// INCLUDING DAMAGES RESULTING FROM LOSS OF USE, DATA, OR PROJECTS, WHETHER IN AN ACTION OF CONTRACT OR TORT, ARISING
// OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THE CONTENTS. Third-party contents included in this file may
// be subject to different terms.
// ********************************************************************************************************************
#pragma once

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <memory>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>
#include <vector>

#include "rzv_yolox/yolox_model.hpp"

namespace rzv_pose_estimation
{

// Square region of the camera image that is cropped, rotated and handed to the landmark model.
struct HandRoi
{
  cv::Point2f center;  // image pixels
  float side = 0.0f;   // image pixels
  cv::Point2f up{0.0f, -1.0f};  // unit vector: image direction that becomes "up" in the crop
};

class HandLandmarkEstimation : public rclcpp::Node
{
public:
  explicit HandLandmarkEstimation(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~HandLandmarkEstimation();

private:
  void process_image(const sensor_msgs::msg::Image::SharedPtr msg);

  // Runs the landmark model on a rotated square region of a YUYV frame and returns the landmarks
  // in camera-image coordinates, or nullptr when the region or the inference is unusable.
  std::unique_ptr<rzv_model::KeyPointResult> run_landmarks_on_roi(
    const cv::Mat & image, const HandRoi & roi);

  // Subscription
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr bbox_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr landmark_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr diagnostic_timing_publisher_;

  // Model(s)
  std::unique_ptr<rzv_model::YoloxModel> hand_detect_model_;
  std::unique_ptr<rzv_model::BaseModel> landmark_model_;

  // Callback group
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  // Hand detection parameters
  std::string hand_detect_model_path_;
  std::string hand_model_type_;
  std::vector<std::string> hand_class_names_;

  // Landmark detection parameters
  std::string landmark_model_path_;
  std::string landmark_model_type_;
  float confidence_threshold_;
  float bbox_expansion_scale_;
  int bbox_size_threshold_;
  // Minimum palm size (px, wrist->MCP) for a hand to count as the foreground "main" hand.
  // Pose-invariant (unchanged by fist/open). <= 0 disables the palm-size filter.
  float palm_size_threshold_;
  // Max number of largest bboxes to run landmark inference on per frame (top-K selection).
  int max_landmark_candidates_;

  // Minimum mean keypoint confidence for a landmark result to be used. <= 0 disables the check.
  float landmark_confidence_threshold_;
  // Follow the hand from its landmarks instead of running the detector on every frame.
  bool roi_tracking_enabled_;
  HandRoi tracked_roi_;
  bool tracked_roi_valid_ = false;
  // Counts detector frames the landmark model rejected; selects the next crop orientation to try.
  unsigned int acquisition_attempt_ = 0;

  // Parameters for EMA smoothing
  bool smoothing_enabled_;
  double smoothing_factor_;
  std::vector<rzv_model::KeyPoint> prev_landmarks_;
};

}  // namespace rzv_pose_estimation
