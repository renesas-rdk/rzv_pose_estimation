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

  RCLCPP_INFO(this->get_logger(), "Received image: %dx%d, encoding: %s", msg->width, msg->height,
              msg->encoding.c_str());

  // Convert the image to YUV422 (YUY2) format which is what our model expects
  cv::Mat image;
  if (msg->encoding == "bgr8")
  {
    // Create a copy of the BGR image
    cv::Mat bgr_image(msg->height, msg->width, CV_8UC3, const_cast<unsigned char*>(msg->data.data()));

    // Convert BGR to YUV (I420/YUV420p)
    cv::Mat yuv;
    cv::cvtColor(bgr_image, yuv, cv::COLOR_BGR2YUV);

    // Create YUY2 format (YUYV: Y0, U0, Y1, V0, Y2, U2, Y3, V2, ...)
    // This is a simplified approach - for YUY2 format we need to manually create it
    image = cv::Mat(msg->height, msg->width, CV_8UC2);
    for (unsigned int i = 0; i < msg->height; i++)
    {
      for (unsigned int j = 0; j < msg->width; j += 2)
      {
        // For each 2x1 block of pixels
        if (j + 1 < msg->width)
        {
          // Y0, U0
          image.at<cv::Vec2b>(i, j)[0] = yuv.at<cv::Vec3b>(i, j)[0];  // Y0
          image.at<cv::Vec2b>(i, j)[1] = yuv.at<cv::Vec3b>(i, j)[1];  // U0

          // Y1, V0
          image.at<cv::Vec2b>(i, j + 1)[0] = yuv.at<cv::Vec3b>(i, j + 1)[0];  // Y1
          image.at<cv::Vec2b>(i, j + 1)[1] = yuv.at<cv::Vec3b>(i, j)[2];      // V0
        }
      }
    }
  }
  else if (msg->encoding == "yuv422" || msg->encoding == "yuv422_yuy2")
  {
    // Already in YUV422_YUY2 format, just copy
    image = cv::Mat(msg->height, msg->width, CV_8UC2, const_cast<unsigned char*>(msg->data.data())).clone();
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Unsupported image encoding: %s", msg->encoding.c_str());
    return;
  }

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
