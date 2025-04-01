#pragma once

#include <memory>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_array.hpp>

#include "rzv_model/hrnetv2_hand_landmark_model.hpp"
#include "rzv_model/yolox_hand_model.hpp"

namespace rzv_pose_estimation
{

class HandLandmarkEstimation : public rclcpp::Node
{
public:
  explicit HandLandmarkEstimation();
  ~HandLandmarkEstimation();

private:
  void process_image(const sensor_msgs::msg::Image::SharedPtr msg);

  // Subscription
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr bbox_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr landmark_publisher_;

  // Model(s)
  std::unique_ptr<rzv_model::YoloxHandModel> hand_detect_model_;
  std::unique_ptr<rzv_model::HRNetV2HandLandmarkModel> landmark_model_;

  // Callback group
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  std::string model_path_;
  std::string hand_detect_model_path_;
  std::string landmark_model_path_;
  float confidence_threshold_;
};

}  // namespace rzv_pose_estimation
