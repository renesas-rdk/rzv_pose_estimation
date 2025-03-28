#pragma once

#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_array.hpp>

#include "rzv_model/hrnetv2_hand_landmark_model.hpp"

namespace rzv_pose_estimation
{

class ImageProcessor;

class HandLmk2dNode : public rclcpp::Node
{
public:
  explicit HandLmk2dNode();
  ~HandLmk2dNode();

private:
  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg);
  void process_image(sensor_msgs::msg::Image::SharedPtr msg);
  void publish_hand_bbox(const cv::Rect& bbox);

  // Subscription
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;

  // Publishers
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr hand_bbox_publisher_;

  // Model(s)
  // std::unique_ptr<rzv_model::YOLOHandModel> hand_detector_model_;
#if 1  // YOLOX debug
  std::unique_ptr<rzv_model::YoloxModel> hand_detector_model_;
#endif
  std::unique_ptr<rzv_model::HRNetV2Model> hand_landmark_model_;

  std::string model_path_;
  bool debug_;
  std::unique_ptr<ImageProcessor> image_processor_;
};

}  // namespace rzv_pose_estimation
