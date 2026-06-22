/**
 * perception_node.cpp
 * ===================
 * Node 1 of 3 — Webcam capture + person detection.
 *
 * WHAT IT DOES:
 *   Opens the system webcam via OpenCV, runs a MobileNet-SSD (or
 *   YOLOv4-tiny) person detector from OpenCV's DNN module, estimates
 *   approximate depth via the pinhole camera model, and publishes:
 *     • /perception/image_raw    (sensor_msgs/Image — annotated frame)
 *     • /perception/detections   (std_msgs/String   — JSON array)
 *
 * WHY OpenCV DNN instead of ultralytics YOLO in C++?
 *   The ultralytics Python API has no official C++ binding. The canonical
 *   C++ approach for on-CPU inference is OpenCV's DNN module, which can
 *   load ONNX, Caffe, and Darknet models — all standard in robotics labs.
 *   At runtime we fall back to a synthetic detection if no model file is
 *   found so the pipeline can still be demonstrated end-to-end.
 *
 * DEPTH ESTIMATION (pinhole model):
 *   distance_m = (focal_length_px * real_height_m) / bbox_height_px
 *   This gives ±30% accuracy at 1–4 m, enough for "near/medium/far".
 */

#include <chrono>
#include <string>
#include <vector>
#include <sstream>
#include <iomanip>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"

#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>

#include "human_following_perception/perception_types.hpp"

using namespace std::chrono_literals;

// ── Model paths (set via ROS2 parameters) ────────────────────────────────────
// Default: MobileNet-SSD (Caffe).  Download from:
//   https://github.com/chuanqi305/MobileNet-SSD
// Place both files alongside the node or pass full paths as parameters.
constexpr char DEFAULT_PROTOTXT[] = "MobileNetSSD_deploy.prototxt";
constexpr char DEFAULT_MODEL[]    = "MobileNetSSD_deploy.caffemodel";
constexpr int  MOBILENET_PERSON_CLASS = 15;   // COCO class index for "person"


class PerceptionNode : public rclcpp::Node
{
public:
  PerceptionNode()
  : Node("perception_node"), model_ready_(false)
  {
    // ── declare parameters ──────────────────────────────────────────────────
    declare_parameter("camera_index",  0);
    declare_parameter("prototxt_path", std::string(DEFAULT_PROTOTXT));
    declare_parameter("model_path",    std::string(DEFAULT_MODEL));
    declare_parameter("confidence",    hfp::CONF_THRESHOLD);
    declare_parameter("frame_width",   hfp::FRAME_WIDTH);
    declare_parameter("frame_height",  hfp::FRAME_HEIGHT);

    int         cam_idx    = get_parameter("camera_index").as_int();
    std::string prototxt   = get_parameter("prototxt_path").as_string();
    std::string model_path = get_parameter("model_path").as_string();
    conf_thresh_           = static_cast<float>(get_parameter("confidence").as_double());
    int fw                 = get_parameter("frame_width").as_int();
    int fh                 = get_parameter("frame_height").as_int();

    // ── publishers ──────────────────────────────────────────────────────────
    img_pub_ = create_publisher<sensor_msgs::msg::Image>("/perception/image_raw",  10);
    det_pub_ = create_publisher<std_msgs::msg::String>  ("/perception/detections", 10);

    // ── webcam ──────────────────────────────────────────────────────────────
    cap_.open(cam_idx);
    if (!cap_.isOpened()) {
      RCLCPP_WARN(get_logger(), "Could not open camera %d — check camera_index param", cam_idx);
    }
    cap_.set(cv::CAP_PROP_FRAME_WIDTH,  fw);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, fh);

    // ── load DNN model ──────────────────────────────────────────────────────
    try {
      net_ = cv::dnn::readNetFromCaffe(prototxt, model_path);
      net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
      model_ready_ = true;
      RCLCPP_INFO(get_logger(), "DNN model loaded: %s", model_path.c_str());
    } catch (const cv::Exception& e) {
      RCLCPP_WARN(get_logger(),
        "DNN model not found — running in MOCK mode.\n"
        "  Download MobileNet-SSD from:\n"
        "  https://github.com/chuanqi305/MobileNet-SSD\n"
        "  Then set prototxt_path and model_path parameters.\n"
        "  Error: %s", e.what());
    }

    // ── ~15 FPS timer ───────────────────────────────────────────────────────
    timer_ = create_wall_timer(67ms, std::bind(&PerceptionNode::process_frame, this));
    RCLCPP_INFO(get_logger(), "PerceptionNode started.");
  }

  ~PerceptionNode() { cap_.release(); }

private:
  // ── main loop ─────────────────────────────────────────────────────────────
  void process_frame()
  {
    cv::Mat frame;
    if (!cap_.read(frame) || frame.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Camera read failed.");
      return;
    }

    auto detections = model_ready_ ? detect(frame) : mock_detections(frame);
    annotate(frame, detections);

    // publish image
    auto img_msg = cv_bridge::CvImage(
      std_msgs::msg::Header{}, "bgr8", frame).toImageMsg();
    img_pub_->publish(*img_msg);

    // publish detections as JSON
    std_msgs::msg::String det_msg;
    det_msg.data = hfp::to_json(detections);
    det_pub_->publish(det_msg);
  }

  // ── DNN detection ─────────────────────────────────────────────────────────
  std::vector<hfp::Detection> detect(const cv::Mat& frame)
  {
    // MobileNet-SSD expects 300×300 BGR blob, mean subtraction
    cv::Mat blob = cv::dnn::blobFromImage(
      frame, 0.007843, cv::Size(300, 300), cv::Scalar(127.5, 127.5, 127.5));
    net_.setInput(blob);
    cv::Mat output = net_.forward();   // shape: [1, 1, N, 7]

    // output[0,0,i] = [_, class, conf, x1n, y1n, x2n, y2n]  (normalised coords)
    cv::Mat detections_mat(output.size[2], output.size[3], CV_32F, output.ptr<float>());

    std::vector<hfp::Detection> result;
    int h = frame.rows, w = frame.cols;

    for (int i = 0; i < detections_mat.rows; ++i) {
      int   cls  = static_cast<int>(detections_mat.at<float>(i, 1));
      float conf = detections_mat.at<float>(i, 2);

      if (cls != MOBILENET_PERSON_CLASS || conf < conf_thresh_) continue;

      int x1 = static_cast<int>(detections_mat.at<float>(i, 3) * w);
      int y1 = static_cast<int>(detections_mat.at<float>(i, 4) * h);
      int x2 = static_cast<int>(detections_mat.at<float>(i, 5) * w);
      int y2 = static_cast<int>(detections_mat.at<float>(i, 6) * h);

      // clamp to frame
      x1 = std::max(0, x1); y1 = std::max(0, y1);
      x2 = std::min(w, x2); y2 = std::min(h, y2);

      int   bbox_h     = std::max(y2 - y1, 1);
      float distance_m = (hfp::FOCAL_LENGTH_PX * hfp::REAL_PERSON_H_M) /
                          static_cast<float>(bbox_h);

      result.push_back(hfp::Detection{
        {x1, y1, x2, y2},
        conf,
        (x1 + x2) / 2,
        (y1 + y2) / 2,
        distance_m
      });
    }
    return result;
  }

  // ── mock detection (no model) ─────────────────────────────────────────────
  std::vector<hfp::Detection> mock_detections(const cv::Mat& frame)
  {
    int cx = frame.cols / 2;
    int cy = frame.rows / 2;
    return {{ {cx-60, cy-120, cx+60, cy+120}, 0.90f, cx, cy, 2.0f }};
  }

  // ── annotation ────────────────────────────────────────────────────────────
  void annotate(cv::Mat& frame, const std::vector<hfp::Detection>& dets)
  {
    for (const auto& d : dets) {
      cv::rectangle(frame,
                    cv::Point(d.bbox[0], d.bbox[1]),
                    cv::Point(d.bbox[2], d.bbox[3]),
                    cv::Scalar(0, 255, 0), 2);

      std::ostringstream label;
      label << std::fixed << std::setprecision(2)
            << d.conf << " | " << d.distance_m << "m";
      cv::putText(frame, label.str(),
                  cv::Point(d.bbox[0], d.bbox[1] - 8),
                  cv::FONT_HERSHEY_SIMPLEX, 0.55,
                  cv::Scalar(0, 255, 0), 2);
    }
  }

  // ── members ───────────────────────────────────────────────────────────────
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr   det_pub_;
  rclcpp::TimerBase::SharedPtr                          timer_;
  cv::VideoCapture                                      cap_;
  cv::dnn::Net                                          net_;
  bool                                                  model_ready_;
  float                                                 conf_thresh_;
};


int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PerceptionNode>());
  rclcpp::shutdown();
  return 0;
}
