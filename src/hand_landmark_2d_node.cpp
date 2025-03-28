#include <thread>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <atomic>
#include <geometry_msgs/msg/pose.hpp>
#include "rzv_pose_estimation/hand_landmark_2d_node.hpp"
#include "rzv_model/utils.hpp"
#include <unistd.h>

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

  // Create publisher for hand bounding boxes
  hand_bbox_publisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("hand_bbox", 10);
  RCLCPP_INFO(this->get_logger(), "Publishing hand bounding boxes to: %s", hand_bbox_publisher_->get_topic_name());

  // Create the model and load it
#if 1  // YOLOX debug
  hand_detector_model_ = std::make_unique<rzv_model::YoloxModel>();
  if (!hand_detector_model_->load(model_path_))
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to load YOLO model");
  }
  else
  {
    RCLCPP_INFO(this->get_logger(), "YOLO hand model loaded successfully");
  }
#endif
#if 0
  hand_detector_model_ = std::make_unique<rzv_model::YOLOHandModel>();
  if (!hand_detector_model_->load(model_path_))
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to load YOLO model");
  }
  else
  {
    RCLCPP_INFO(this->get_logger(), "YOLO hand model loaded successfully");
  }
#endif

  // Create debug image publisher if debug is enabled
  if (debug_)
  {
    debug_image_publisher_ = this->create_publisher<sensor_msgs::msg::Image>("debug/converted_image", 10);
    RCLCPP_INFO(this->get_logger(), "Debug mode enabled. Publishing converted images to debug/converted_image");
  }

#if 0
hand_landmark_model_ = std::make_unique<rzv_model::HRNetV2Model>();
  if (!hand_landmark_model_->load(model_path_))
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to load HRNetV2 model");
  }
  else
  {
    RCLCPP_INFO(this->get_logger(), "HRNetV2 model loaded successfully");
  }
#endif
}

HandLmk2dNode::~HandLmk2dNode()
{
  RCLCPP_INFO(this->get_logger(), "Cleaning up resources...");
  subscription_.reset();
  hand_detector_model_.reset();
  hand_bbox_publisher_.reset();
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

    // Convert BGR to YUV422 (yuv422_yuy2)
    cv::Mat bgr_image(msg->height, msg->width, CV_8UC3, const_cast<unsigned char*>(msg->data.data()));
    image = rzv_model::Utils::bgr_to_yuv422(bgr_image, rzv_model::YUV422Format::YUYV);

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

#if 0
    // save the image raw data to a file only if it doesn't already exist
    std::string dir_path = "/home/ubuntu/ws";
    std::string filename = dir_path + "/image_" + std::to_string(msg->header.stamp.sec) + ".yuv";
    if (access(filename.c_str(), F_OK) != 0)
    {
      FILE* file = fopen(filename.c_str(), "wb");
      if (file)
      {
        fwrite(image.data, 1, image.total() * image.elemSize(), file);
        fclose(file);
        RCLCPP_INFO(this->get_logger(), "Saved YUV422 image to: %s", filename.c_str());
      }
    }
#endif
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

  // Run hand detection model
  auto input = rzv_model::ModelInput{ image, cv::Rect(0, 0, image.cols, image.rows) };
  auto result = hand_detector_model_->run(input);

  // Output the results
  if (result)
  {
    // auto detection_result = dynamic_cast<rzv_model::DetectionResult*>(result.get());
    auto detection_result = dynamic_cast<rzv_model::YOLOXDetectionResult*>(result.get());
    if (detection_result)
    {
      for (const auto& detection : detection_result->detections)
      {
        if (detection.is_valid)
        {
          RCLCPP_INFO(this->get_logger(), "Detected hand at: %d, %d, %d, %d with score %0.2f", detection.bbox.x,
                      detection.bbox.y, detection.bbox.width, detection.bbox.height, detection.confidence);

          // Publish bounding box for visualization
          publish_hand_bbox(detection.bbox);
        }
      }
    }
  }

  RCLCPP_DEBUG(this->get_logger(), "Finished processing image");
}

void HandLmk2dNode::publish_hand_bbox(const cv::Rect& bbox)
{
  // Create the pose array message for bounding box
  auto pose_array = std::make_unique<geometry_msgs::msg::PoseArray>();
  pose_array->header.stamp = this->now();
  pose_array->header.frame_id = "camera_frame";

  // The 8 corners of a 3D bounding box
  // We'll keep z=0 for 2D bounding box, but create all 8 points to match bounding_box.yaml
  // The order must match the connections defined in the configuration

  float x1 = static_cast<float>(bbox.x);
  float y1 = static_cast<float>(bbox.y);
  float x2 = static_cast<float>(bbox.x + bbox.width);
  float y2 = static_cast<float>(bbox.y + bbox.height);
  float z1 = 0.0f;  // Front plane
  float z2 = 0.0f;  // Back plane (same as front for 2D bbox)

  // Bottom face (z=0)
  std::vector<std::array<float, 3>> corners = {
    { x1, y1, z1 },  // 0: bottom-left-front
    { x2, y1, z1 },  // 1: bottom-right-front
    { x2, y2, z1 },  // 2: bottom-right-back
    { x1, y2, z1 },  // 3: bottom-left-back

    // Top face (z=0 for 2D bbox, would be z2 for 3D)
    { x1, y1, z2 },  // 4: top-left-front
    { x2, y1, z2 },  // 5: top-right-front
    { x2, y2, z2 },  // 6: top-right-back
    { x1, y2, z2 }   // 7: top-left-back
  };

  // Add each corner as a pose
  for (const auto& corner : corners)
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = corner[0];
    pose.position.y = corner[1];
    pose.position.z = corner[2];
    pose.orientation.w = 1.0;  // Identity quaternion
    pose.orientation.x = 0.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = 0.0;

    pose_array->poses.push_back(pose);
  }

  // Publish the pose array
  hand_bbox_publisher_->publish(std::move(pose_array));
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
