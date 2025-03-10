#include "rzv_pose_estimation/hand_landmark_2d_node.hpp"
#include "rzv_model/hrnet_model.hpp"

namespace rzv_pose_estimation
{

HandLmk2dNode::HandLmk2dNode() : Node("HandLmk2dNode")
{
  RCLCPP_INFO(this->get_logger(), "Node Hand Landmark 2D started!");

  // Declare parameters with default values
  this->declare_parameter("image_topic", "/image_raw");
  this->declare_parameter("model_path", "");

  std::string image_topic = this->get_parameter("image_topic").as_string();
  model_path_ = this->get_parameter("model_path").as_string();

  // Create subscription to image topic
  subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      image_topic, 10, std::bind(&HandLmk2dNode::image_callback, this, std::placeholders::_1));

  // Create the model and load it
  model_ = std::make_unique<rzv_model::HRNetModel>();
  if (!model_->load(model_path_))
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to load HRNet model");
  }
  else
  {
    RCLCPP_INFO(this->get_logger(), "HRNet model loaded successfully");
  }
}

HandLmk2dNode::~HandLmk2dNode()
{
  RCLCPP_INFO(this->get_logger(), "Cleaning up HandLmk2dNode resources...");
  subscription_.reset();
  model_.reset();
}

void HandLmk2dNode::image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  if (!model_ || !model_->is_loaded())
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Model not loaded, skipping processing");
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Received image: %dx%d", msg->width, msg->height);

  // TODO: Process the image with the model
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
