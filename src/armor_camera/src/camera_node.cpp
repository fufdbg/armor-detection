// Minimal V4L2 camera node: publishes sensor_msgs/Image (bgr8) on /image_raw.
// The detector node owns all detection logic; this node only captures.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

class CameraNode : public rclcpp::Node {
 public:
  CameraNode() : rclcpp::Node("camera_node") {
    device_ = declare_parameter<int>("device", 0);
    width_ = declare_parameter<int>("width", 1280);
    height_ = declare_parameter<int>("height", 1024);
    fps_ = declare_parameter<double>("fps", 60.0);
    exposure_ = declare_parameter<double>("exposure", -1.0);
    gain_ = declare_parameter<double>("gain", -1.0);
    auto_exposure_ = declare_parameter<bool>("auto_exposure", true);
    const std::string topic = declare_parameter<std::string>("topic", "/image_raw");
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_optical_frame");

    publisher_ = create_publisher<sensor_msgs::msg::Image>(
        topic, rclcpp::SensorDataQoS());

    capture_.open(device_, cv::CAP_V4L2);
    if (!capture_.isOpened()) {
      RCLCPP_FATAL(get_logger(), "cannot open camera device %d (V4L2)", device_);
      throw std::runtime_error("camera open failed");
    }
    capture_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    capture_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    capture_.set(cv::CAP_PROP_FPS, fps_);
    capture_.set(cv::CAP_PROP_BUFFERSIZE, 1);
    if (!auto_exposure_) {
      // V4L2: 1 = manual exposure mode, 3 = aperture priority.
      capture_.set(cv::CAP_PROP_AUTO_EXPOSURE, 1);
      if (exposure_ >= 0.0) {
        capture_.set(cv::CAP_PROP_EXPOSURE, exposure_);
      }
    }
    if (gain_ >= 0.0) {
      capture_.set(cv::CAP_PROP_GAIN, gain_);
    }

    RCLCPP_INFO(get_logger(),
                "camera %d: %dx%d @ %.1f fps, exposure=%.1f (%s), gain=%.1f, "
                "topic='%s'",
                device_, static_cast<int>(capture_.get(cv::CAP_PROP_FRAME_WIDTH)),
                static_cast<int>(capture_.get(cv::CAP_PROP_FRAME_HEIGHT)),
                capture_.get(cv::CAP_PROP_FPS), exposure_,
                auto_exposure_ ? "auto" : "manual", gain_, topic.c_str());

    thread_ = std::thread([this]() { captureLoop(); });
  }

  ~CameraNode() override {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
    capture_.release();
  }

 private:
  void captureLoop() {
    while (rclcpp::ok() && !stop_) {
      cv::Mat frame;
      if (!capture_.read(frame) || frame.empty()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "camera read failed, retrying");
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      std_msgs::msg::Header header;
      header.stamp = now();
      header.frame_id = frame_id_;
      auto msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
      publisher_->publish(*msg);
    }
  }

  int device_{0};
  int width_{1280};
  int height_{1024};
  double fps_{60.0};
  double exposure_{-1.0};
  double gain_{-1.0};
  bool auto_exposure_{true};
  std::string frame_id_;
  std::atomic<bool> stop_{false};

  cv::VideoCapture capture_;
  std::thread thread_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CameraNode>());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "camera_node: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
