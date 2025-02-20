#ifndef RZV_POSE_ESTIMATION_HAND_LANDMARK_2D_NODE_HPP_
#define RZV_POSE_ESTIMATION_HAND_LANDMARK_2D_NODE_HPP_

#include <string>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace rzv_pose_estimation
{

class HandLmk2dNode : public rclcpp::Node
{
public:
  HandLmk2dNode();
  ~HandLmk2dNode();

private:
  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg);
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  std::string model_path_;
};

}  // namespace rzv_pose_estimation

#endif  // RZV_POSE_ESTIMATION_HAND_LANDMARK_2D_NODE_HPP_