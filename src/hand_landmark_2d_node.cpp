#include "rzv_pose_estimation/hand_landmark_2d_node.hpp"
#include "rzv_model/hrnet_model.hpp"

namespace rzv_pose_estimation
{

HandLmk2dNode::HandLmk2dNode() : Node("HandLmk2dNode")
{
  RCLCPP_INFO(this->get_logger(), "Node Hand Landmark 2D started!");

  // Declare parameter with default value
  this->declare_parameter("image_topic", "/image_raw");
  std::string image_topic = this->get_parameter("image_topic").as_string();

  // Create subscription to image topic
  subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      image_topic, 10, std::bind(&HandLmk2dNode::image_callback, this, std::placeholders::_1));

  // Debug: instantiate HRNetModel and log its initialization
  rzv_model::HRNetModel hrnet_model;
  RCLCPP_INFO(this->get_logger(), "HRNetModel debug instance created");
}

HandLmk2dNode::~HandLmk2dNode()
{
  RCLCPP_INFO(this->get_logger(), "Cleaning up HandLmk2dNode resources...");
  subscription_.reset();
}

void HandLmk2dNode::image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  RCLCPP_INFO(this->get_logger(), "Received image: %dx%d", msg->width, msg->height);
}

}  // namespace rzv_pose_estimation

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<rzv_pose_estimation::HandLmk2dNode>();
    rclcpp::spin(node);
    node.reset();
  }
  rclcpp::shutdown();
  return 0;
}
