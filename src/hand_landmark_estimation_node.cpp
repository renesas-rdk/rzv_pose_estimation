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
#include <opencv2/imgproc.hpp>
#include <queue>
#include <string>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <thread>
#include <vector>

#include "renesas_model_utils_ros2/model_utils.hpp"
#include "rzv_hrnetv2/hrnetv2_model.hpp"
#include "rzv_mediapipe/mediapipe_hand_landmark_model.hpp"
#include "rzv_model/utils.hpp"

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

float mean_keypoint_confidence(const std::vector<rzv_model::KeyPoint> & kp)
{
  if (kp.empty()) {
    return 0.0f;
  }
  float sum = 0.0f;
  for (const auto & point : kp) {
    sum += point.confidence;
  }
  return sum / static_cast<float>(kp.size());
}

// Side of the square patch handed to the landmark model. It matches the model input so the patch
// is not resampled a second time.
constexpr int kLandmarkPatchSize = 224;
// Square size relative to the palm landmarks, and its shift towards the fingers: the values the
// MediaPipe hand tracking graph uses to turn landmarks into the next frame's region of interest.
constexpr float kTrackedRoiScale = 2.0f;
constexpr float kTrackedRoiShift = 0.1f;

// Image -> patch transform: the ROI centre goes to the patch centre and the hand's "up" direction
// to the top of the patch.
cv::Matx23f roi_to_patch_transform(const HandRoi & roi)
{
  const float scale = static_cast<float>(kLandmarkPatchSize) / roi.side;
  const cv::Point2f right(-roi.up.y, roi.up.x);
  const float half = kLandmarkPatchSize / 2.0f;
  return cv::Matx23f(
    scale * right.x, scale * right.y, half - scale * right.dot(roi.center),
    -scale * roi.up.x, -scale * roi.up.y, half + scale * roi.up.dot(roi.center));
}

// Region of interest for the next frame from this frame's landmarks: a square aligned with the
// wrist -> middle-knuckle direction that covers the whole hand whatever the fingers are doing,
// because it is sized from the palm landmarks only.
bool roi_from_landmarks(const std::vector<rzv_model::KeyPoint> & kp, HandRoi & roi)
{
  if (kp.size() < kHandKeypointCount) {
    return false;
  }
  cv::Point2f up(kp[9].x - kp[0].x, kp[9].y - kp[0].y);
  const float length = std::hypot(up.x, up.y);
  if (length < 1.0f) {
    return false;
  }
  up *= 1.0f / length;
  const cv::Point2f right(-up.y, up.x);

  const int palm_indices[] = {0, 1, 2, 3, 5, 6, 9, 10, 13, 14, 17, 18};
  float min_r = 1e9f, max_r = -1e9f, min_u = 1e9f, max_u = -1e9f;
  for (const int index : palm_indices) {
    const cv::Point2f point(kp[index].x, kp[index].y);
    min_r = std::min(min_r, point.dot(right));
    max_r = std::max(max_r, point.dot(right));
    min_u = std::min(min_u, point.dot(up));
    max_u = std::max(max_u, point.dot(up));
  }
  roi.up = up;
  roi.side = kTrackedRoiScale * std::max(max_r - min_r, max_u - min_u);
  roi.center = right * ((min_r + max_r) / 2.0f) +
               up * ((min_u + max_u) / 2.0f + kTrackedRoiShift * roi.side);
  return roi.side >= 1.0f;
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
  // Reject landmark results whose mean keypoint confidence is below this value, so a crop the
  // landmark model itself does not recognise as a hand is never published. 0.0 = disabled.
  this->declare_parameter("landmark_confidence_threshold", 0.0);
  // Follow the hand from its own landmarks: after a confident result, the next frame's landmark
  // crop is a tight square around the hand, rotated so the fingers point up, and the hand detector
  // only runs again once the hand is lost. Needs a landmark model whose keypoint confidence says
  // whether a hand is present (MediaPipe); use it together with landmark_confidence_threshold.
  this->declare_parameter("roi_tracking_enabled", false);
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
  landmark_confidence_threshold_ = this->get_parameter("landmark_confidence_threshold").as_double();
  roi_tracking_enabled_ = this->get_parameter("roi_tracking_enabled").as_bool();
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
  RCLCPP_INFO(
    this->get_logger(), "Landmark confidence threshold: %.2f%s, ROI tracking: %s",
    landmark_confidence_threshold_, landmark_confidence_threshold_ <= 0.0f ? " (disabled)" : "",
    roi_tracking_enabled_ ? "enabled" : "disabled");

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

    std::unique_ptr<rzv_model::KeyPointResult> main_landmark;
    cv::Rect main_bbox;
    std::string main_class_name = hand_class_names_.empty() ? "hand" : hand_class_names_.front();
    int main_class_id = 0;
    float main_confidence = 0.0f;
    float main_palm_size = 0.0f;
    const char * main_pose = "unknown";
    float detection_pre_ms = 0.0f;
    float detection_infer_ms = 0.0f;
    float detection_post_ms = 0.0f;
    bool detection_ok = true;
    const cv::Rect image_rect(0, 0, image.cols, image.rows);

    // 1. While the hand is being followed, crop around where its landmarks were in the previous
    //    frame and skip the detector.
    if (roi_tracking_enabled_ && tracked_roi_valid_) {
      auto tracked_result = run_landmarks_on_roi(image, tracked_roi_);
      // A followed hand must keep passing the same gates as a newly detected one: recognised by
      // the landmark model, and still close enough to count as the foreground hand.
      if (
        tracked_result && tracked_result->keypoints.size() >= kHandKeypointCount &&
        mean_keypoint_confidence(tracked_result->keypoints) >= landmark_confidence_threshold_ &&
        (palm_size_threshold_ <= 0.0f ||
        compute_palm_size(tracked_result->keypoints) >= palm_size_threshold_))
      {
        main_landmark = std::move(tracked_result);
        main_confidence = mean_keypoint_confidence(main_landmark->keypoints);
        main_palm_size = compute_palm_size(main_landmark->keypoints);
        main_pose = classify_hand_pose(main_landmark->keypoints);
        std::vector<cv::Point2f> points;
        for (const auto & point : main_landmark->keypoints) {
          points.emplace_back(point.x, point.y);
        }
        main_bbox = cv::boundingRect(points) & image_rect;
      } else {
        tracked_roi_valid_ = false;
        RCLCPP_INFO(this->get_logger(), "Lost the tracked hand; running the hand detector again");
      }
    }

    // 2. Otherwise find the hand with the detection model; landmark inference runs only on the
    //    top-K largest detections below.
    if (!main_landmark) {
      auto hand_input = rzv_model::ModelInput{image, image_rect};
      auto hand_result = hand_detect_model_->run<rzv_model::YOLOXDetectionResult>(hand_input);
      detection_ok = static_cast<bool>(hand_result);

      if (hand_result) {
        detection_pre_ms = hand_result->preprocess_ms;
        detection_infer_ms = hand_result->inference_ms;
        detection_post_ms = hand_result->postprocess_ms;

        // Collect valid detections that clear the bbox size floor as landmark candidates. A
        // larger bbox is a cheap first guess at the foreground hand, but it conflates pose with
        // distance (an open hand looks bigger than a fist), so the final main-hand decision below
        // is made on the pose-invariant palm size computed from the landmarks.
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

        // Keep only the largest-area candidates, up to max_landmark_candidates_, to bound the
        // number of landmark inferences per frame.
        std::sort(
          candidates.begin(), candidates.end(),
          [](const rzv_model::YOLOXDetection * a, const rzv_model::YOLOXDetection * b) {
            return static_cast<int64_t>(a->bbox.width) * a->bbox.height >
                   static_cast<int64_t>(b->bbox.width) * b->bbox.height;
          });
        if (static_cast<int>(candidates.size()) > max_landmark_candidates_) {
          candidates.resize(max_landmark_candidates_);
        }

        // The detector does not say which way the hand points, and the landmark model only copes
        // with fingers roughly up. When following the hand, try one orientation per frame until
        // the landmark model recognises it; tracking then keeps the crop aligned.
        const cv::Point2f acquisition_up[] = {
          {0.0f, -1.0f}, {1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f}};

        // Run the landmark model on each candidate and keep the one with the largest palm size
        // (closest to the camera) that also clears palm_size_threshold_. This separates the
        // foreground "main" hand from background hands regardless of fist/open pose.
        for (const auto * detection : candidates) {
          const cv::Rect & bbox = detection->bbox;
          std::unique_ptr<rzv_model::KeyPointResult> landmark_result;

          if (roi_tracking_enabled_) {
            // Square crop around the detection. A detection of a hand close to the camera is
            // already loose, so the expanded square is capped at the image's shorter side.
            HandRoi roi;
            roi.center = cv::Point2f(bbox.x + bbox.width / 2.0f, bbox.y + bbox.height / 2.0f);
            roi.side = std::min(
              static_cast<float>(std::max(bbox.width, bbox.height)) * bbox_expansion_scale_,
              static_cast<float>(std::min(image.cols, image.rows)));
            roi.up = acquisition_up[acquisition_attempt_ % 4];
            landmark_result = run_landmarks_on_roi(image, roi);
          } else {
            // Expand the bounding box by the configured scale and keep it inside the image.
            const int new_width = static_cast<int>(bbox.width * bbox_expansion_scale_);
            const int new_height = static_cast<int>(bbox.height * bbox_expansion_scale_);
            const cv::Rect expanded_bbox =
              cv::Rect(
                bbox.x - (new_width - bbox.width) / 2, bbox.y - (new_height - bbox.height) / 2,
                new_width, new_height) &
              image_rect;
            if (expanded_bbox.empty()) {
              continue;
            }
            auto landmark_input = rzv_model::ModelInput{image, expanded_bbox};
            landmark_result = landmark_model_->run<rzv_model::KeyPointResult>(landmark_input);
          }
          if (!landmark_result || landmark_result->keypoints.empty()) {
            continue;
          }

          const float landmark_confidence = mean_keypoint_confidence(landmark_result->keypoints);
          const float palm_size = compute_palm_size(landmark_result->keypoints);
          const char * pose = classify_hand_pose(landmark_result->keypoints);
          RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "Candidate hand: bbox %dx%d palm %.1fpx pose %s landmark confidence %.2f", bbox.width,
            bbox.height, palm_size, pose, landmark_confidence);

          // Reject crops the landmark model does not recognise as a hand.
          if (landmark_confidence < landmark_confidence_threshold_) {
            continue;
          }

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
            main_bbox = bbox;
            main_class_name = detection->class_name;
            main_class_id = detection->class_id;
            main_confidence = detection->confidence;
            main_palm_size = palm_size;
            main_pose = pose;
          }
        }

        // Nothing recognised in this orientation: try the next one on the next frame.
        if (roi_tracking_enabled_ && !main_landmark && !candidates.empty()) {
          ++acquisition_attempt_;
        }
      }
    }

    if (detection_ok) {
      const bool has_main_hand = static_cast<bool>(main_landmark);

      // Follow the hand into the next frame from its raw (unsmoothed) landmarks.
      if (roi_tracking_enabled_) {
        tracked_roi_valid_ =
          has_main_hand && roi_from_landmarks(main_landmark->keypoints, tracked_roi_);
        if (tracked_roi_valid_) {
          acquisition_attempt_ = 0;
        }
      }

      // Publish the bounding box: the main hand, or empty when there is none
      auto bbox_array = std::make_unique<geometry_msgs::msg::PoseArray>();
      bbox_array->header.stamp = this->now();
      bbox_array->header.frame_id = "camera_frame";
      if (has_main_hand) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Main hand %s at: %d, %d, %d, %d palm %.1fpx pose %s", main_class_name.c_str(),
          main_bbox.x, main_bbox.y, main_bbox.width, main_bbox.height, main_palm_size, main_pose);
        renesas_model_utils::UtilsROS::encode_bounding_box_to_poses(
          *bbox_array, main_bbox, main_class_name, main_class_id, main_confidence);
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
        kv.value = std::to_string(detection_pre_ms);
        diagnostic_msg->values.push_back(kv);
        kv.key = "Detection Infer (ms)";
        kv.value = std::to_string(detection_infer_ms);
        diagnostic_msg->values.push_back(kv);
        kv.key = "Detection Post (ms)";
        kv.value = std::to_string(detection_post_ms);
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
      tracked_roi_valid_ = false;
      RCLCPP_DEBUG(this->get_logger(), "Hand detection produced no result");
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Error processing image: %s", e.what());
  }

  RCLCPP_DEBUG(this->get_logger(), "Finished processing image");
}

std::unique_ptr<rzv_model::KeyPointResult> HandLandmarkEstimation::run_landmarks_on_roi(
  const cv::Mat & image, const HandRoi & roi)
{
  if (roi.side < 1.0f) {
    return nullptr;
  }
  const cv::Matx23f image_to_patch = roi_to_patch_transform(roi);

  // Convert only the part of the YUYV frame the rotated square can touch (its diagonal is 1.42x
  // its side). YUYV stores chroma per pixel pair, so the region must start on an even column and
  // have an even width.
  const float reach = roi.side * 0.71f + 2.0f;
  cv::Rect source(
    static_cast<int>(std::floor(roi.center.x - reach)),
    static_cast<int>(std::floor(roi.center.y - reach)), static_cast<int>(std::ceil(2.0f * reach)),
    static_cast<int>(std::ceil(2.0f * reach)));
  source &= cv::Rect(0, 0, image.cols, image.rows);
  if (source.x % 2 != 0) {
    source.x -= 1;
    source.width += 1;
  }
  source.width -= source.width % 2;
  if (source.width < 2 || source.height < 1) {
    return nullptr;
  }
  cv::Mat source_bgr;
  cv::cvtColor(image(source), source_bgr, cv::COLOR_YUV2BGR_YUY2);

  // Shift the transform so it reads from the converted sub-image.
  cv::Matx23f sub_to_patch = image_to_patch;
  sub_to_patch(0, 2) += image_to_patch(0, 0) * source.x + image_to_patch(0, 1) * source.y;
  sub_to_patch(1, 2) += image_to_patch(1, 0) * source.x + image_to_patch(1, 1) * source.y;

  cv::Mat patch_bgr;
  cv::warpAffine(
    source_bgr, patch_bgr, sub_to_patch, cv::Size(kLandmarkPatchSize, kLandmarkPatchSize),
    cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
  const cv::Mat patch = rzv_model::Utils::bgr_to_yuv422(patch_bgr, rzv_model::YUV422Format::YUYV);

  auto input = rzv_model::ModelInput{patch, cv::Rect(0, 0, patch.cols, patch.rows)};
  auto result = landmark_model_->run<rzv_model::KeyPointResult>(input);
  if (!result) {
    return nullptr;
  }

  // Bring the landmarks back from patch to camera-image coordinates.
  cv::Matx23f patch_to_image;
  cv::invertAffineTransform(image_to_patch, patch_to_image);
  for (auto & point : result->keypoints) {
    const float x = point.x;
    const float y = point.y;
    point.x = patch_to_image(0, 0) * x + patch_to_image(0, 1) * y + patch_to_image(0, 2);
    point.y = patch_to_image(1, 0) * x + patch_to_image(1, 1) * y + patch_to_image(1, 2);
  }
  return result;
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
