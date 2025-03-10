#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace rzv_model
{
class HRNetModel;
}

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
  std::unique_ptr<rzv_model::HRNetModel> model_;
};

}  // namespace rzv_pose_estimation