// ROS 2 detection node. Thin shell around the stateless core library: it only
// handles topics, QoS, logging, drawing and snapshots (lecture 6.1).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "armor_detector/detector.hpp"
#include "armor_detector/params.hpp"
#include "armor_detector/result_io.hpp"
#include "armor_interfaces/msg/armor_array.hpp"

namespace {

using std::chrono::steady_clock;

class ArmorDetectorNode : public rclcpp::Node {
 public:
  ArmorDetectorNode() : rclcpp::Node("armor_detector") {
    const std::string config_file =
        declare_parameter<std::string>("config_file", "");
    const std::string image_topic =
        declare_parameter<std::string>("image_topic", "/image_raw");
    const std::string detection_topic =
        declare_parameter<std::string>("detection_topic", "/armor_detection");
    const std::string result_image_topic =
        declare_parameter<std::string>("result_image_topic", "/armor_detection/image");
    const std::string panel_topic =
        declare_parameter<std::string>("panel_topic", "/armor_detection/panel");
    const bool publish_panel = declare_parameter<bool>("publish_panel", false);
    const int qos_depth = declare_parameter<int>("qos_depth", 1);
    snapshot_dir_ = declare_parameter<std::string>("snapshot_dir", "/tmp/armor_snapshots");
    slowdown_ms_ = declare_parameter<double>("slowdown_ms", 0.0);
    log_every_n_ = declare_parameter<int>("log_every_n", 30);

    armor::Params params = armor::Params::defaults();
    if (!config_file.empty()) {
      std::string error;
      if (!armor::loadParams(config_file, params, error)) {
        RCLCPP_FATAL(get_logger(), "parameter file error: %s", error.c_str());
        throw std::runtime_error(error);
      }
      RCLCPP_INFO(get_logger(), "loaded detector parameters from '%s'",
                  config_file.c_str());
    } else {
      RCLCPP_WARN(get_logger(),
                  "no config_file given, using built-in defaults (gray_threshold=%d)",
                  params.gray_threshold);
    }
    detector_ = std::make_unique<armor::Detector>(params);

    // The assignment contract requires exactly keep_last(1) for the image
    // subscription. The parameter exists only to reproduce the queue-depth
    // experiment of lecture 6.3; the default (and every launch file) uses 1.
    if (qos_depth != 1) {
      RCLCPP_WARN(get_logger(),
                  "qos_depth=%d: the assignment contract requires keep_last(1); "
                  "only use other depths for the queue-depth experiment",
                  qos_depth);
    }
    const rclcpp::QoS image_qos =
        rclcpp::SensorDataQoS().keep_last(static_cast<size_t>(std::max(1, qos_depth)));

    detection_pub_ = create_publisher<armor_interfaces::msg::ArmorArray>(
        detection_topic, rclcpp::QoS(10));
    result_image_pub_ = create_publisher<sensor_msgs::msg::Image>(
        result_image_topic, rclcpp::SensorDataQoS());
    if (publish_panel) {
      panel_pub_ = create_publisher<sensor_msgs::msg::Image>(
          panel_topic, rclcpp::SensorDataQoS());
    }

    subscription_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic, image_qos,
        std::bind(&ArmorDetectorNode::onImage, this, std::placeholders::_1));

    snapshot_service_ = create_service<std_srvs::srv::Trigger>(
        "~/snapshot", std::bind(&ArmorDetectorNode::onSnapshotRequest, this,
                                std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(get_logger(),
                "armor_detector ready: sub='%s' (qos keep_last=%d, best_effort) "
                "pub='%s' image='%s' panel=%s",
                image_topic.c_str(), std::max(1, qos_depth), detection_topic.c_str(),
                result_image_topic.c_str(), publish_panel ? panel_topic.c_str() : "off");
  }

 private:
  void onSnapshotRequest(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    snapshot_pending_ = true;
    response->success = true;
    response->message = "snapshot armed: the next valid frame will be saved to " +
                        snapshot_dir_;
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }

  void saveSnapshot(const sensor_msgs::msg::Image::ConstSharedPtr& msg,
                    const cv::Mat& original, const cv::Mat& marked,
                    const armor::Result& result, double proc_ms) {
    std::error_code ec;
    std::filesystem::create_directories(snapshot_dir_, ec);
    if (ec) {
      RCLCPP_ERROR(get_logger(), "cannot create snapshot dir '%s': %s",
                   snapshot_dir_.c_str(), ec.message().c_str());
      return;
    }
    const std::string prefix = std::to_string(msg->header.stamp.sec) + "_" +
                               std::to_string(msg->header.stamp.nanosec);
    const std::string base = (std::filesystem::path(snapshot_dir_) / prefix).string();
    const std::string original_path = base + "_original.png";
    const std::string marked_path = base + "_marked.png";
    const std::string json_path = base + "_result.json";

    if (!cv::imwrite(original_path, original)) {
      RCLCPP_ERROR(get_logger(), "cannot write '%s'", original_path.c_str());
      return;
    }
    if (!cv::imwrite(marked_path, marked)) {
      RCLCPP_ERROR(get_logger(), "cannot write '%s'", marked_path.c_str());
      return;
    }
    const double stamp_sec = static_cast<double>(msg->header.stamp.sec) +
                             static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
    std::string error;
    if (!armor::writeTextFile(
            json_path, armor::resultToJson(result, msg->header.frame_id, stamp_sec, proc_ms),
            error)) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(),
                "snapshot saved: %s_original.png / _marked.png / _result.json "
                "(header stamp %.9f, n=%zu)",
                base.c_str(), stamp_sec, result.armors.size());
  }

  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
    const auto t_start = steady_clock::now();

    if (msg->width == 0 || msg->height == 0 || msg->data.empty()) {
      RCLCPP_ERROR(get_logger(), "invalid frame: width=%u height=%u bytes=%zu",
                   msg->width, msg->height, msg->data.size());
      return;  // input error: publish nothing (do not fake an empty target list)
    }
    if (msg->data.size() != msg->step * msg->height) {
      RCLCPP_ERROR(get_logger(), "corrupt frame: %zu bytes, step*height=%zu",
                   msg->data.size(), static_cast<size_t>(msg->step) * msg->height);
      return;
    }
    if (!encoding_checked_) {
      if (msg->encoding != "bgr8") {
        RCLCPP_WARN(get_logger(),
                    "input encoding is '%s' (not bgr8); verify the color channels "
                    "with a known red object before trusting the result",
                    msg->encoding.c_str());
      }
      encoding_checked_ = true;
    }

    cv_bridge::CvImageConstPtr view;
    try {
      view = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception& e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge conversion failed: %s", e.what());
      return;
    }
    // view->image may point straight into the message buffer: never draw on it.
    const cv::Mat& original = view->image;

    armor::Result result;
    std::string error;
    if (!detector_->detect(original, result, error)) {
      RCLCPP_ERROR(get_logger(), "detector error: %s", error.c_str());
      return;
    }

    // Test-only knob to emulate a slow callback (queue-depth experiment).
    if (slowdown_ms_ > 0.0) {
      std::this_thread::sleep_for(
          std::chrono::duration<double, std::milli>(slowdown_ms_));
    }

    armor_interfaces::msg::ArmorArray out;
    out.header = msg->header;  // passthrough: stamp = image acquisition time
    out.armors.reserve(result.armors.size());
    for (const auto& a : result.armors) {
      armor_interfaces::msg::Armor armor_msg;
      armor_msg.color = static_cast<uint8_t>(a.color);
      for (int k = 0; k < 4; ++k) {
        armor_msg.corners[k].x = a.corners[k].x;
        armor_msg.corners[k].y = a.corners[k].y;
        armor_msg.corners[k].z = 0.0f;
      }
      out.armors.push_back(armor_msg);
    }
    detection_pub_->publish(out);

    const cv::Mat marked = armor::drawDetections(original, result);
    result_image_pub_->publish(
        *cv_bridge::CvImage(msg->header, "bgr8", marked).toImageMsg());
    if (panel_pub_) {
      panel_pub_->publish(
          *cv_bridge::CvImage(msg->header, "bgr8",
                              armor::makeDemoPanel(original, marked, result))
               .toImageMsg());
    }

    const double proc_ms_precise =
        std::chrono::duration<double, std::milli>(steady_clock::now() - t_start).count();

    ++frame_count_;
    if (log_every_n_ > 0 && frame_count_ % static_cast<uint64_t>(log_every_n_) == 0) {
      RCLCPP_INFO(get_logger(),
                  "frames=%llu armors=%zu contours=%d bars=%d pairs=%d verified=%d "
                  "proc=%.2f ms",
                  static_cast<unsigned long long>(frame_count_), result.armors.size(),
                  result.stats.contours, result.stats.bars, result.stats.pairs,
                  result.stats.verified, proc_ms_precise);
    }

    if (snapshot_pending_) {
      saveSnapshot(msg, original, marked, result, proc_ms_precise);
      snapshot_pending_ = false;
    }
  }

  std::unique_ptr<armor::Detector> detector_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Publisher<armor_interfaces::msg::ArmorArray>::SharedPtr detection_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr result_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr panel_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr snapshot_service_;

  std::string snapshot_dir_;
  double slowdown_ms_{0.0};
  int log_every_n_{30};
  uint64_t frame_count_{0};
  bool snapshot_pending_{false};
  bool encoding_checked_{false};
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<ArmorDetectorNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "armor_detector failed to start: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
