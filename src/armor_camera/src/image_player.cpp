// Image sequence player. It reproduces the physical demo (target enters ->
// leaves -> re-enters at another position) without a camera, and is also the
// image source for the QoS / latency experiments. It publishes the same
// sensor_msgs/Image contract as camera_node.
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace {

std::vector<std::string> listImages(const std::string& pattern) {
  std::vector<std::string> files;
  for (const char* ext : {"/*.png", "/*.jpg", "/*.jpeg", "/*.bmp"}) {
    std::vector<cv::String> matches;
    cv::glob(pattern + ext, matches, false);
    for (const auto& m : matches) files.push_back(m);
  }
  std::sort(files.begin(), files.end());
  return files;
}

}  // namespace

class ImagePlayer : public rclcpp::Node {
 public:
  ImagePlayer() : rclcpp::Node("image_player") {
    const std::string dir = declare_parameter<std::string>("image_dir", "");
    const std::string topic = declare_parameter<std::string>("topic", "/image_raw");
    frame_id_ = declare_parameter<std::string>("frame_id", "demo_camera");
    fps_ = declare_parameter<double>("fps", 30.0);
    frames_per_image_ = std::max(1, static_cast<int>(
                                        declare_parameter<int>("frames_per_image", 1)));
    loop_ = declare_parameter<bool>("loop", true);

    if (dir.empty()) {
      RCLCPP_FATAL(get_logger(), "image_dir is empty");
      throw std::runtime_error("image_dir is empty");
    }
    files_ = listImages(dir);
    if (files_.empty()) {
      RCLCPP_FATAL(get_logger(), "no images found in '%s'", dir.c_str());
      throw std::runtime_error("no images found");
    }
    for (const auto& f : files_) {
      cv::Mat image = cv::imread(f, cv::IMREAD_COLOR);
      if (image.empty()) {
        RCLCPP_WARN(get_logger(), "skip unreadable image '%s'", f.c_str());
        continue;
      }
      images_.push_back(image);
      names_.push_back(f);
    }
    if (images_.empty()) throw std::runtime_error("no readable images");

    publisher_ = create_publisher<sensor_msgs::msg::Image>(
        topic, rclcpp::SensorDataQoS());
    const double period = 1.0 / std::max(1.0, fps_);
    timer_ = create_wall_timer(std::chrono::duration<double>(period),
                               std::bind(&ImagePlayer::tick, this));
    RCLCPP_INFO(get_logger(), "playing %zu images from '%s' at %.1f fps (%d frames each, loop=%s)",
                images_.size(), dir.c_str(), fps_, frames_per_image_,
                loop_ ? "true" : "false");
  }

 private:
  void tick() {
    if (finished_) return;
    if (frame_in_image_ >= frames_per_image_) {
      frame_in_image_ = 0;
      ++index_;
      if (index_ >= images_.size()) {
        if (!loop_) {
          finished_ = true;
          RCLCPP_INFO(get_logger(), "sequence finished");
          return;
        }
        index_ = 0;
      }
    }
    const cv::Mat& image = images_[index_];
    ++_published;

    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = frame_id_;
    auto msg = cv_bridge::CvImage(header, "bgr8", image).toImageMsg();
    publisher_->publish(*msg);
    ++frame_in_image_;

    if (_published % 60 == 0) {
      RCLCPP_INFO(get_logger(), "published %llu frames, image %zu/%zu ('%s')",
                  static_cast<unsigned long long>(_published), index_ + 1,
                  images_.size(), names_[index_].c_str());
    }
  }

  std::vector<cv::Mat> images_;
  std::vector<std::string> names_;
  std::vector<std::string> files_;
  std::size_t index_{0};
  int frame_in_image_{0};
  bool finished_{false};
  uint64_t _published{0};
  double fps_{30.0};
  int frames_per_image_{1};
  bool loop_{true};
  std::string frame_id_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ImagePlayer>());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "image_player: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
