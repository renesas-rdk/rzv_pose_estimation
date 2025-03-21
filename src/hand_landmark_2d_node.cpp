#include "rzv_pose_estimation/hand_landmark_2d_node.hpp"
#include "rzv_model/yolo_hand_model.hpp"
#include "rzv_model/hrnet_model.hpp"
#include <thread>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <atomic>

namespace rzv_pose_estimation
{

class ImageProcessor
{
public:
  ImageProcessor(int max_queue_size = 5) : running_(true), max_queue_size_(max_queue_size)
  {
    processing_thread_ = std::thread(&ImageProcessor::process_loop, this);
  }

  ~ImageProcessor()
  {
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      running_ = false;
      condition_.notify_all();
    }
    if (processing_thread_.joinable())
    {
      processing_thread_.join();
    }
  }

  // Add an image to the processing queue
  bool add_task(sensor_msgs::msg::Image::SharedPtr msg,
                std::function<void(sensor_msgs::msg::Image::SharedPtr)> process_func)
  {
    std::unique_lock<std::mutex> lock(queue_mutex_);

    // Check if queue is full
    if (tasks_.size() >= static_cast<size_t>(max_queue_size_))
    {
      // Drop oldest image
      tasks_.pop();
    }

    tasks_.push(std::make_pair(msg, process_func));
    condition_.notify_one();
    return true;
  }

private:
  void process_loop()
  {
    while (running_)
    {
      std::function<void(sensor_msgs::msg::Image::SharedPtr)> process_func;
      sensor_msgs::msg::Image::SharedPtr msg;

      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        condition_.wait(lock, [this] { return !tasks_.empty() || !running_; });

        if (!running_ && tasks_.empty())
        {
          break;
        }

        if (!tasks_.empty())
        {
          auto task = tasks_.front();
          msg = task.first;
          process_func = task.second;
          tasks_.pop();
        }
      }

      // Process the image outside the lock
      if (msg && process_func)
      {
        process_func(msg);
      }
    }
  }

  std::thread processing_thread_;
  std::mutex queue_mutex_;
  std::condition_variable condition_;
  std::queue<std::pair<sensor_msgs::msg::Image::SharedPtr, std::function<void(sensor_msgs::msg::Image::SharedPtr)>>>
      tasks_;
  std::atomic<bool> running_;
  int max_queue_size_;
};

HandLmk2dNode::HandLmk2dNode() : Node("hand_landmark_2d")
{
  RCLCPP_INFO(this->get_logger(), "Node Hand Landmark 2D started!");

  // Declare parameters with default values
  this->declare_parameter("image_topic", "/image_raw");
  this->declare_parameter("model_path", "");
  this->declare_parameter("debug", false);
  this->declare_parameter("processing_queue_size", 5);

  std::string image_topic = this->get_parameter("image_topic").as_string();
  model_path_ = this->get_parameter("model_path").as_string();
  debug_ = this->get_parameter("debug").as_bool();  // Get debug parameter value
  int queue_size = this->get_parameter("processing_queue_size").as_int();

  // Initialize image processor
  image_processor_ = std::make_unique<ImageProcessor>(queue_size);

  // Create subscription to image topic
  subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      image_topic, 10, std::bind(&HandLmk2dNode::image_callback, this, std::placeholders::_1));

  // Create the model and load it
  hand_detector_model_ = std::make_unique<rzv_model::YOLOHandModel>();
  if (!hand_detector_model_->load(model_path_))
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to load YOLO model");
  }
  else
  {
    RCLCPP_INFO(this->get_logger(), "YOLO hand model loaded successfully");
  }

  // Create debug image publisher if debug is enabled
  if (debug_)
  {
    debug_image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("debug/converted_image", 10);
    RCLCPP_INFO(this->get_logger(), "Debug mode enabled. Publishing converted images to debug/converted_image");
  }

#if 0
hand_landmark_model_ = std::make_unique<rzv_model::HRNetModel>();
  if (!hand_landmark_model_->load(model_path_))
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to load HRNet model");
  }
  else
  {
    RCLCPP_INFO(this->get_logger(), "HRNet model loaded successfully");
  }
#endif
}

HandLmk2dNode::~HandLmk2dNode()
{
  RCLCPP_INFO(this->get_logger(), "Cleaning up resources...");
  subscription_.reset();
  hand_detector_model_.reset();
  if (debug_)
  {
    debug_image_publisher_.reset();
  }
  image_processor_.reset();
}

void HandLmk2dNode::image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  // Quick check - don't even queue if model not loaded
  if (!hand_detector_model_ || !hand_detector_model_->is_loaded())
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Model not loaded, skipping processing");
    return;
  }

  // Log that we received an image (throttled)
  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Received image: %dx%d, encoding: %s", msg->width,
                       msg->height, msg->encoding.c_str());

  // Add task to processing queue - use shared_ptr to avoid copying
  image_processor_->add_task(msg, [this](sensor_msgs::msg::Image::SharedPtr msg) { this->process_image(msg); });
}

void HandLmk2dNode::process_image(sensor_msgs::msg::Image::SharedPtr msg)
{
  // Process in dedicated thread - can be time-consuming
  RCLCPP_DEBUG(this->get_logger(), "Processing image in dedicated thread");

  // Convert the image to YUV422 (YUY2) format which is what our model expects
  cv::Mat image;
  if (msg->encoding == "bgr8")
  {
    // Create a view of the BGR image (zero-copy)
    cv::Mat bgr_image(msg->height, msg->width, CV_8UC3, const_cast<unsigned char*>(msg->data.data()));

    // Convert BGR to YUV (I420/YUV420p)
    cv::Mat yuv;
    cv::cvtColor(bgr_image, yuv, cv::COLOR_BGR2YUV);

    // Create YUY2 format (YUYV: Y0, U0, Y1, V0, Y2, U2, Y3, V2, ...)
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

    // Publish debug image if debug is enabled
    if (debug_ && debug_image_publisher_)
    {
      // Use the converted YUV422 image
      auto debug_msg = std::make_unique<sensor_msgs::msg::Image>();
      debug_msg->header = msg->header;
      debug_msg->height = image.rows;
      debug_msg->width = image.cols;
      debug_msg->encoding = "yuv422_yuy2";
      debug_msg->is_bigendian = false;
      debug_msg->step = image.cols * 2;  // 2 bytes per pixel for YUV422
      debug_msg->data.resize(debug_msg->step * debug_msg->height);

      // Do a direct memcpy since we need the data in ROS msg format
      memcpy(&debug_msg->data[0], image.data, debug_msg->step * debug_msg->height);

      // Publish from worker thread - safe because publisher is thread-safe
      debug_image_publisher_->publish(std::move(debug_msg));
      RCLCPP_DEBUG(this->get_logger(), "Published debug YUV422 converted image");
    }
  }
  else if (msg->encoding == "yuv422" || msg->encoding == "yuv422_yuy2")
  {
    // Already in YUV422_YUY2 format, just create a view (zero-copy)
    image = cv::Mat(msg->height, msg->width, CV_8UC2, const_cast<unsigned char*>(msg->data.data()));
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "Unsupported image encoding: %s", msg->encoding.c_str());
    return;
  }

  // TODO: Process the image with the model
  // hand_detector_model_->process(image);

  RCLCPP_DEBUG(this->get_logger(), "Finished processing image");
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
