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
#include "rzv_pose_estimation/hand_landmark_estimation_node.hpp"

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <geometry_msgs/msg/pose.hpp>
#include <mutex>
#include <queue>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <thread>
#include <vector>

#include "renesas_model_utils_ros2/model_utils.hpp"
#include "rzv_hrnetv2/hrnetv2_model.hpp"
#include "rzv_mediapipe/mediapipe_hand_landmark_model.hpp"
#include "rzv_model/utils.hpp"
#include "rzv_rtmpose/rtmpose_model.hpp"

namespace rzv_pose_estimation
{

namespace
{
// MediaPipe 21-point hand topology indices used below:
//   0 = wrist; finger MCP knuckles = 5/9/13/17; finger PIP = 6/10/14/18; finger TIP = 8/12/16/20.
constexpr size_t kHandKeypointCount = 21;
constexpr int kExtendedFingersForOpen = 3;  // >= this many extended non-thumb fingers => "open"
constexpr int kExtendedFingersForFist = 1;  // <= this many extended non-thumb fingers => "fist"

float landmark_distance(const rzv_model::KeyPoint & a, const rzv_model::KeyPoint & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

// Pose-invariant hand scale: mean wrist->MCP distance over the four fingers. The palm geometry
// barely changes between fist and open, so this tracks distance-to-camera, unlike the bbox size.
// Returns 0 when there are too few keypoints to be a full hand.
float compute_palm_size(const std::vector<rzv_model::KeyPoint> & kp)
{
  if (kp.size() < kHandKeypointCount) {
    return 0.0f;
  }
  const float sum = landmark_distance(kp[0], kp[5]) + landmark_distance(kp[0], kp[9]) +
                    landmark_distance(kp[0], kp[13]) + landmark_distance(kp[0], kp[17]);
  return sum / 4.0f;
}

// Coarse fist/open classification (internal/diagnostic only; not published).
// A non-thumb finger is "extended" when its tip is farther from the wrist than its PIP joint.
const char * classify_hand_pose(const std::vector<rzv_model::KeyPoint> & kp)
{
  if (kp.size() < kHandKeypointCount) {
    return "unknown";
  }
  const int pip[4] = {6, 10, 14, 18};
  const int tip[4] = {8, 12, 16, 20};
  int extended = 0;
  for (int i = 0; i < 4; ++i) {
    if (landmark_distance(kp[tip[i]], kp[0]) > landmark_distance(kp[pip[i]], kp[0])) {
      ++extended;
    }
  }
  if (extended >= kExtendedFingersForOpen) {
    return "open";
  }
  if (extended <= kExtendedFingersForFist) {
    return "fist";
  }
  return "partial";
}
}  // namespace

HandLandmarkEstimation::HandLandmarkEstimation(const rclcpp::NodeOptions & options)
: Node("hand_landmark_estimation", options)
{
  RCLCPP_INFO(this->get_logger(), "Node hand landmark estimation started!");

  // Declare parameters with default values
  this->declare_parameter("hand_detect_model_path", "");
  this->declare_parameter("hand_model_type", "yolox_hand");
  this->declare_parameter("hand_class_names", std::vector<std::string>{"hand"});
  this->declare_parameter("landmark_model_path", "");
  this->declare_parameter("landmark_model_type", "hrnetv2_hand_landmark");
  this->declare_parameter("confidence_threshold", 0.5f);
  this->declare_parameter("processing_queue_size", 1);
  this->declare_parameter("smoothing_enabled", true);
  this->declare_parameter(
    "smoothing_factor", 0.7);  // EMA smoothing factor (0-1), higher = more smoothing
  this->declare_parameter("bbox_expansion_scale", 1.0f);
  this->declare_parameter("bbox_size_threshold", 48);  // Minimum size in pixels for valid detection
  // Minimum palm size (px, wrist->MCP) to accept a hand as the foreground main hand.
  // Pose-invariant so it separates near/far hands regardless of fist/open. 0.0 = disabled.
  this->declare_parameter("palm_size_threshold", 0.0);
  // Run landmark inference on at most this many largest bboxes per frame (top-K selection).
  this->declare_parameter("max_landmark_candidates", 2);
  this->declare_parameter("processing_threads", 1);  // Default to 1 for sequential processing
  this->declare_parameter("image_qos_reliability", "reliable");

  // Get parameters
  auto hand_detect_model_path_param = this->get_parameter("hand_detect_model_path").as_string();
  hand_model_type_ = this->get_parameter("hand_model_type").as_string();
  auto hand_class_names_param = this->get_parameter("hand_class_names").as_string_array();
  auto landmark_model_path_param = this->get_parameter("landmark_model_path").as_string();
  landmark_model_type_ = this->get_parameter("landmark_model_type").as_string();
  confidence_threshold_ = this->get_parameter("confidence_threshold").as_double();
  int queue_size = this->get_parameter("processing_queue_size").as_int();
  smoothing_enabled_ = this->get_parameter("smoothing_enabled").as_bool();
  smoothing_factor_ = this->get_parameter("smoothing_factor").as_double();
  bbox_expansion_scale_ = this->get_parameter("bbox_expansion_scale").as_double();
  bbox_size_threshold_ = this->get_parameter("bbox_size_threshold").as_int();
  palm_size_threshold_ = this->get_parameter("palm_size_threshold").as_double();
  max_landmark_candidates_ = this->get_parameter("max_landmark_candidates").as_int();
  if (max_landmark_candidates_ < 1) {
    max_landmark_candidates_ = 1;
  }
  const auto image_qos_reliability = this->get_parameter("image_qos_reliability").as_string();

  // Load model config from YAML config
  // Fallback logic: User → YAML → default value

  auto hand_model = renesas_model_utils::load_v2h_model_config(
    "rzv_pose_estimation", hand_model_type_, hand_detect_model_path_param,
    hand_class_names_param);  // Hand model
  hand_detect_model_path_ = hand_model.model_path;
  hand_class_names_ = hand_model.class_names;

  auto lm_model = renesas_model_utils::load_v2h_model_config(
    "rzv_pose_estimation", landmark_model_type_, landmark_model_path_param);  // landmark model
  landmark_model_path_ = lm_model.model_path;

  // Create a mutually exclusive callback group - ensures one callback runs at a time
  callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  // Configure QoS with queue depth and frame dropping policy
  auto qos_reliable_stream = rclcpp::QoS(queue_size);
  qos_reliable_stream.keep_last(queue_size);  // Only keep latest frames
  qos_reliable_stream.reliable();             // Or use best_effort() for more aggressive dropping
  qos_reliable_stream.durability_volatile();  // Don't persist old messages

  auto image_qos = rclcpp::QoS(queue_size);
  image_qos.keep_last(queue_size);
  if (image_qos_reliability == "best_effort") {
    image_qos.best_effort();
  } else if (image_qos_reliability == "reliable") {
    image_qos.reliable();
  } else {
    RCLCPP_WARN(
      this->get_logger(), "Unsupported image_qos_reliability '%s'; using reliable.",
      image_qos_reliability.c_str());
    image_qos.reliable();
  }
  image_qos.durability_volatile();

  auto qos_sensor_data = rclcpp::QoS(rclcpp::KeepLast(1));
  qos_sensor_data.best_effort();          // Only keep latest message
  qos_sensor_data.durability_volatile();  // Or use best_effort() for more aggressive dropping

  // Set subscription options with callback group
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = callback_group_;

  // Create subscription to image topic
  image_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
    "/image_raw", image_qos,
    std::bind(&HandLandmarkEstimation::process_image, this, std::placeholders::_1), sub_options);

  // Create publisher for hand landmarks
  bbox_publisher_ =
    this->create_publisher<geometry_msgs::msg::PoseArray>("bounding_box", qos_reliable_stream);
  landmark_publisher_ =
    this->create_publisher<geometry_msgs::msg::PoseArray>("hand_landmarks", qos_reliable_stream);
  diagnostic_timing_publisher_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
    "inference_timing", qos_sensor_data);

  // Log configuration
  RCLCPP_INFO(this->get_logger(), "HandLandmarkEstimation initialized");
  RCLCPP_INFO(this->get_logger(), "Hand detection model path: %s", hand_detect_model_path_.c_str());
  RCLCPP_INFO(this->get_logger(), "Hand landmark model path: %s", landmark_model_path_.c_str());
  RCLCPP_INFO(this->get_logger(), "Hand landmark model type: %s", landmark_model_type_.c_str());
  RCLCPP_INFO(this->get_logger(), "Image processing queue size: %d", queue_size);
  RCLCPP_INFO(
    this->get_logger(), "Image subscription QoS reliability: %s", image_qos_reliability.c_str());
  RCLCPP_INFO(this->get_logger(), "Confidence threshold: %.2f", confidence_threshold_);
  RCLCPP_INFO(
    this->get_logger(), "Subscribing to image topic: %s", image_subscription_->get_topic_name());
  RCLCPP_INFO(
    this->get_logger(), "Publishing hand bounding boxes to: %s", bbox_publisher_->get_topic_name());
  RCLCPP_INFO(
    this->get_logger(), "Publishing hand landmarks to: %s", landmark_publisher_->get_topic_name());
  RCLCPP_INFO(this->get_logger(), "Smoothing enabled: %s", smoothing_enabled_ ? "true" : "false");
  RCLCPP_INFO(this->get_logger(), "Smoothing factor: %.2f", smoothing_factor_);
  RCLCPP_INFO(this->get_logger(), "Bounding box expansion scale: %.2f", bbox_expansion_scale_);
  RCLCPP_INFO(
    this->get_logger(), "Bounding box minimum size threshold: %d pixels", bbox_size_threshold_);
  RCLCPP_INFO(
    this->get_logger(), "Palm size threshold (main-hand gate): %.1f pixels%s", palm_size_threshold_,
    palm_size_threshold_ <= 0.0f ? " (disabled)" : "");
  RCLCPP_INFO(
    this->get_logger(), "Max landmark candidates per frame (top-K): %d", max_landmark_candidates_);

  // Create the hand detection model
  hand_detect_model_ = std::make_unique<rzv_model::YoloxModel>();
  RCLCPP_INFO(this->get_logger(), "Using YoloxModel Detection model");

  // Set model parameters
  if (!hand_class_names_.empty()) {
    hand_detect_model_->set_class_names(hand_class_names_);
  }
  hand_detect_model_->set_confidence_threshold(confidence_threshold_);
  hand_detect_model_->set_iou_threshold(0.45f);

  // Load the model
  if (!hand_detect_model_->load(hand_detect_model_path_)) {
    RCLCPP_ERROR(
      this->get_logger(), "Failed to load YOLOX Hand detection model from %s",
      hand_detect_model_path_.c_str());
  } else {
    RCLCPP_INFO(this->get_logger(), "YOLOX Hand detection model loaded successfully");
  }

  // Create the landmark model based on type
  if (landmark_model_type_ == "hrnetv2_hand_landmark") {
    landmark_model_ = std::make_unique<rzv_model::HRNetV2Model>();
  } else if (landmark_model_type_ == "rtmpose_hand") {
    landmark_model_ = std::make_unique<rzv_model::RTMPoseModel>();
  } else if (landmark_model_type_ == "mediapipe_hand_landmark") {
    landmark_model_ = std::make_unique<rzv_model::MediaPipeHandLandmarkModel>();
  } else {
    RCLCPP_WARN(
      this->get_logger(), "Unrecognized landmark model type: %s, using HRNetV2 by default",
      landmark_model_type_.c_str());
    landmark_model_ = std::make_unique<rzv_model::HRNetV2Model>();
  }
  RCLCPP_INFO(
    this->get_logger(), "Using %s model for hand landmark estimation",
    landmark_model_type_.c_str());

  // Load the landmark model
  if (!landmark_model_->load(landmark_model_path_)) {
    RCLCPP_ERROR(
      this->get_logger(), "Failed to load Hand Landmark model from %s",
      landmark_model_path_.c_str());
  } else {
    RCLCPP_INFO(this->get_logger(), "Hand Landmark model loaded successfully");
  }
}

HandLandmarkEstimation::~HandLandmarkEstimation()
{
  RCLCPP_INFO(this->get_logger(), "Cleaning up resources...");
  image_subscription_.reset();
  bbox_publisher_.reset();
  landmark_publisher_.reset();
  hand_detect_model_.reset();
  landmark_model_.reset();
  diagnostic_timing_publisher_.reset();
}

void HandLandmarkEstimation::process_image(const sensor_msgs::msg::Image::SharedPtr msg)
{
  // Quick check - don't process if model not loaded
  if (!landmark_model_ || !landmark_model_->is_loaded()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000, "Model not loaded, skipping processing");
    return;
  }

  // Log that we received an image (throttled)
  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 1000, "Received image: %dx%d, encoding: %s", msg->width,
    msg->height, msg->encoding.c_str());

  RCLCPP_DEBUG(this->get_logger(), "Processing image in executor thread");

  // Convert the image to YUV422 (YUY2) format which is what our model expects
  cv::Mat image;

  try {
    if (msg->encoding == "bgr8") {
      // Convert BGR to YUV422 (yuv422_yuy2)
      cv::Mat bgr_image(
        msg->height, msg->width, CV_8UC3, const_cast<unsigned char *>(msg->data.data()));
      image = rzv_model::Utils::bgr_to_yuv422(bgr_image, rzv_model::YUV422Format::YUYV);
    } else if (msg->encoding == "rgba8") {
      // Convert RGBA to YUV422 (yuv422_yuy2)
      cv::Mat rgba_image(
        msg->height, msg->width, CV_8UC4, const_cast<unsigned char *>(msg->data.data()));
      image = rzv_model::Utils::rgba_to_yuv422(rgba_image, rzv_model::YUV422Format::YUYV);
    } else if (msg->encoding == "yuv422" || msg->encoding == "yuv422_yuy2") {
      // Already in YUV422_YUY2 format, just create a view (zero-copy)
      image =
        cv::Mat(msg->height, msg->width, CV_8UC2, const_cast<unsigned char *>(msg->data.data()));
    } else {
      RCLCPP_ERROR(this->get_logger(), "Unsupported image encoding: %s", msg->encoding.c_str());
      return;
    }

    // Run the hand detection model once per frame; landmark inference runs only on the top-K
    // largest detections below.
    auto hand_input = rzv_model::ModelInput{image, cv::Rect(0, 0, image.cols, image.rows)};
    auto hand_result = hand_detect_model_->run<rzv_model::YOLOXDetectionResult>(hand_input);

    if (hand_result) {
      // Collect valid detections that clear the bbox size floor as landmark candidates. A larger
      // bbox is a cheap first guess at the foreground hand, but it conflates pose with distance
      // (an open hand looks bigger than a fist), so the final main-hand decision below is made on
      // the pose-invariant palm size computed from the landmarks.
      std::vector<const rzv_model::YOLOXDetection *> candidates;
      for (const auto & detection : hand_result->detections) {
        if (!detection.is_valid) {
          continue;
        }
        if (
          detection.bbox.width < bbox_size_threshold_ ||
          detection.bbox.height < bbox_size_threshold_) {
          RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "Ignoring small/background hand: %d x %d (threshold: %d)", detection.bbox.width,
            detection.bbox.height, bbox_size_threshold_);
          continue;
        }
        candidates.push_back(&detection);
      }

      // Keep only the largest-area candidates, up to max_landmark_candidates_, to bound the number
      // of landmark inferences per frame.
      std::sort(
        candidates.begin(), candidates.end(),
        [](const rzv_model::YOLOXDetection * a, const rzv_model::YOLOXDetection * b) {
          return static_cast<int64_t>(a->bbox.width) * a->bbox.height >
                 static_cast<int64_t>(b->bbox.width) * b->bbox.height;
        });
      if (static_cast<int>(candidates.size()) > max_landmark_candidates_) {
        candidates.resize(max_landmark_candidates_);
      }

      // Run the landmark model on each candidate and keep the one with the largest palm size
      // (closest to the camera) that also clears palm_size_threshold_. This separates the
      // foreground "main" hand from background hands regardless of fist/open pose.
      const rzv_model::YOLOXDetection * main_detection = nullptr;
      std::unique_ptr<rzv_model::KeyPointResult> main_landmark;
      float main_palm_size = 0.0f;
      const char * main_pose = "unknown";

      for (const auto * detection : candidates) {
        const cv::Rect & bbox = detection->bbox;

        // Expand bounding box using the configured scale factor
        int new_width = static_cast<int>(bbox.width * bbox_expansion_scale_);
        int new_height = static_cast<int>(bbox.height * bbox_expansion_scale_);
        int x_offset = (new_width - bbox.width) / 2;
        int y_offset = (new_height - bbox.height) / 2;
        cv::Rect expanded_bbox(
          std::max(0, bbox.x - x_offset), std::max(0, bbox.y - y_offset),
          std::min(new_width, image.cols - bbox.x + x_offset),
          std::min(new_height, image.rows - bbox.y + y_offset));

        auto landmark_input = rzv_model::ModelInput{image, expanded_bbox};
        auto landmark_result = landmark_model_->run<rzv_model::KeyPointResult>(landmark_input);
        if (!landmark_result || landmark_result->keypoints.empty()) {
          continue;
        }

        const float palm_size = compute_palm_size(landmark_result->keypoints);
        const char * pose = classify_hand_pose(landmark_result->keypoints);
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Candidate hand: bbox %dx%d palm %.1fpx pose %s", bbox.width, bbox.height, palm_size,
          pose);

        // Reject background hands whose palm is too small (too far from the camera).
        if (palm_size_threshold_ > 0.0f && palm_size < palm_size_threshold_) {
          RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "Ignoring background hand: palm %.1fpx < threshold %.1fpx", palm_size,
            palm_size_threshold_);
          continue;
        }

        // Keep the closest (largest palm) candidate as the main hand.
        if (!main_landmark || palm_size > main_palm_size) {
          main_landmark = std::move(landmark_result);
          main_detection = detection;
          main_palm_size = palm_size;
          main_pose = pose;
        }
      }

      const bool has_main_hand = static_cast<bool>(main_landmark);

      // Publish the bounding box: the main hand, or empty when there is none
      auto bbox_array = std::make_unique<geometry_msgs::msg::PoseArray>();
      bbox_array->header.stamp = this->now();
      bbox_array->header.frame_id = "camera_frame";
      if (has_main_hand) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Main hand %s at: %d, %d, %d, %d palm %.1fpx pose %s", main_detection->class_name.c_str(),
          main_detection->bbox.x, main_detection->bbox.y, main_detection->bbox.width,
          main_detection->bbox.height, main_palm_size, main_pose);
        renesas_model_utils::UtilsROS::encode_bounding_box_to_poses(
          *bbox_array, main_detection->bbox, main_detection->class_name, main_detection->class_id,
          main_detection->confidence);
      } else {
        RCLCPP_DEBUG(this->get_logger(), "No main hand this frame; publishing empty bounding box");
      }
      bbox_publisher_->publish(std::move(bbox_array));

      // Publish the main hand landmarks (or empty), with EMA smoothing
      if (has_main_hand) {
        // Apply EMA (exponential moving average) smoothing if enabled
        if (
          smoothing_enabled_ && !prev_landmarks_.empty() &&
          prev_landmarks_.size() == main_landmark->keypoints.size()) {
          for (size_t i = 0; i < main_landmark->keypoints.size(); i++) {
            main_landmark->keypoints[i].x =
              smoothing_factor_ * prev_landmarks_[i].x +
              (1.0 - smoothing_factor_) * main_landmark->keypoints[i].x;
            main_landmark->keypoints[i].y =
              smoothing_factor_ * prev_landmarks_[i].y +
              (1.0 - smoothing_factor_) * main_landmark->keypoints[i].y;
          }
        }
        // Save current landmarks for next frame
        prev_landmarks_ = main_landmark->keypoints;

        // Create pose array for all landmarks
        auto landmark_array = std::make_unique<geometry_msgs::msg::PoseArray>();
        landmark_array->header.stamp = this->now();
        landmark_array->header.frame_id = "camera_frame";

        // Add each landmark as a pose
        for (const auto & landmark : main_landmark->keypoints) {
          geometry_msgs::msg::Pose pose;
          pose.position.x = landmark.x;
          pose.position.y = landmark.y;
          pose.position.z = landmark.confidence;  // Store confidence in z
          pose.orientation.w = 1.0;               // Identity quaternion
          pose.orientation.x = 0.0;
          pose.orientation.y = 0.0;
          pose.orientation.z = 0.0;

          landmark_array->poses.push_back(pose);
        }

        // Publish the landmarks
        landmark_publisher_->publish(std::move(landmark_array));

        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000, "Published %zu hand landmarks",
          main_landmark->keypoints.size());

        // Publish combined diagnostic timing for both models (main hand's landmark pass)
        auto diagnostic_msg = std::make_unique<diagnostic_msgs::msg::DiagnosticStatus>();
        diagnostic_msg->name = "Pose Estimation Inference Timing";
        diagnostic_msg->level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        diagnostic_msg->message = "Inference timing information";

        diagnostic_msgs::msg::KeyValue kv;
        kv.key = "Detection Pre (ms)";
        kv.value = std::to_string(hand_result->preprocess_ms);
        diagnostic_msg->values.push_back(kv);
        kv.key = "Detection Infer (ms)";
        kv.value = std::to_string(hand_result->inference_ms);
        diagnostic_msg->values.push_back(kv);
        kv.key = "Detection Post (ms)";
        kv.value = std::to_string(hand_result->postprocess_ms);
        diagnostic_msg->values.push_back(kv);

        kv.key = "Landmark Pre (ms)";
        kv.value = std::to_string(main_landmark->preprocess_ms);
        diagnostic_msg->values.push_back(kv);
        kv.key = "Landmark Infer (ms)";
        kv.value = std::to_string(main_landmark->inference_ms);
        diagnostic_msg->values.push_back(kv);
        kv.key = "Landmark Post (ms)";
        kv.value = std::to_string(main_landmark->postprocess_ms);
        diagnostic_msg->values.push_back(kv);

        diagnostic_timing_publisher_->publish(std::move(diagnostic_msg));
      } else {
        // No main hand: reset smoothing history and publish empty landmarks.
        prev_landmarks_.clear();
        auto landmark_array = std::make_unique<geometry_msgs::msg::PoseArray>();
        landmark_array->header.stamp = this->now();
        landmark_array->header.frame_id = "camera_frame";
        landmark_publisher_->publish(std::move(landmark_array));
        RCLCPP_DEBUG(this->get_logger(), "No hand landmarks detected");
      }
    } else {
      // Detection model produced no result this frame; reset smoothing history.
      prev_landmarks_.clear();
      RCLCPP_DEBUG(this->get_logger(), "Hand detection produced no result");
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Error processing image: %s", e.what());
  }

  RCLCPP_DEBUG(this->get_logger(), "Finished processing image");
}

}  // namespace rzv_pose_estimation

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(rzv_pose_estimation::HandLandmarkEstimation)

#ifndef RZV_COMPOSABLE_BUILD
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  // Create node first to access parameters
  auto node = std::make_shared<rzv_pose_estimation::HandLandmarkEstimation>();

  // Get processing threads from parameter
  int thread_count = node->get_parameter("processing_threads").as_int();

  // Create multi-threaded executor with configured threads
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), thread_count);

  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
#endif  // RZV_COMPOSABLE_BUILD
