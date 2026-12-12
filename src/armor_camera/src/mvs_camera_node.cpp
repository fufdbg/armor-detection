// Hikrobot (HIKROBOT) USB3 Vision camera node.
//
// The MV-CA013-21UC is a USB3 Vision device, NOT a UVC camera: it does not
// appear as /dev/video*. This node uses the Hikrobot MVS SDK
// (/opt/MVS/include, /opt/MVS/lib/64) to grab frames and publishes the same
// sensor_msgs/Image contract as camera_node, so the detector node is unchanged.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "MvCameraControl.h"
#include "PixelType.h"

namespace {

std::string chArrayToString(const char* data, size_t max_len) {
  size_t len = 0;
  while (len < max_len && data[len] != '\0') ++len;
  return std::string(data, len);
}

bool isMonoChrome(MvGvspPixelType type) {
  return type == PixelType_Gvsp_Mono8 || type == PixelType_Gvsp_Mono10 ||
         type == PixelType_Gvsp_Mono12;
}

}  // namespace

class MvsCameraNode : public rclcpp::Node {
 public:
  MvsCameraNode() : rclcpp::Node("mvs_camera_node") {
    serial_ = declare_parameter<std::string>("serial", "");
    width_ = declare_parameter<int>("width", 0);
    height_ = declare_parameter<int>("height", 0);
    offset_x_ = declare_parameter<int>("offset_x", 0);
    offset_y_ = declare_parameter<int>("offset_y", 0);
    exposure_us_ = declare_parameter<double>("exposure_us", -1.0);
    gain_db_ = declare_parameter<double>("gain_db", -1.0);
    fps_ = declare_parameter<double>("fps", -1.0);
    const std::string topic = declare_parameter<std::string>("topic", "/image_raw");
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_optical_frame");
    timeout_ms_ = declare_parameter<int>("grab_timeout_ms", 1000);
    const bool use_bgr8 = declare_parameter<bool>("prefer_bgr8", true);

    publisher_ = create_publisher<sensor_msgs::msg::Image>(
        topic, rclcpp::SensorDataQoS());

    openDevice(use_bgr8);
    RCLCPP_INFO(get_logger(),
                "MVS camera ready: model=%s serial=%s  %dx%d  pixel=%s  "
                "exposure=%.1fus gain=%.1fdB fps=%.1f -> '%s'",
                model_.c_str(), serial_.c_str(), width_, height_,
                use_bgr8_ ? "BGR8" : "BayerRG8->BGR8",
                exposure_us_, gain_db_, fps_, topic.c_str());

    thread_ = std::thread([this]() { captureLoop(); });
  }

  ~MvsCameraNode() override {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
    if (handle_ != nullptr) {
      MV_CC_StopGrabbing(handle_);
      MV_CC_CloseDevice(handle_);
      MV_CC_DestroyHandle(handle_);
      handle_ = nullptr;
    }
  }

 private:
  void check(int ret, const char* what) {
    if (ret != MV_OK) {
      RCLCPP_WARN(get_logger(), "%s failed: 0x%08X", what, ret);
    }
  }

  void openDevice(bool prefer_bgr8) {
    MV_CC_DEVICE_INFO_LIST list;
    std::memset(&list, 0, sizeof(list));
    int ret = MV_CC_EnumDevices(MV_USB_DEVICE, &list);
    if (ret != MV_OK || list.nDeviceNum == 0) {
      throw std::runtime_error("no USB3 Vision camera found (MV_CC_EnumDevices ret=0x" +
                               std::to_string(ret) + ")");
    }
    RCLCPP_INFO(get_logger(), "found %u USB3 Vision device(s)", list.nDeviceNum);

    int selected = -1;
    for (unsigned int i = 0; i < list.nDeviceNum; ++i) {
      const MV_CC_DEVICE_INFO* info = list.pDeviceInfo[i];
      const std::string sn = chArrayToString(
          reinterpret_cast<const char*>(info->SpecialInfo.stUsb3VInfo.chSerialNumber),
          INFO_MAX_BUFFER_SIZE);
      const std::string model = chArrayToString(
          reinterpret_cast<const char*>(info->SpecialInfo.stUsb3VInfo.chModelName),
          INFO_MAX_BUFFER_SIZE);
      RCLCPP_INFO(get_logger(), "  [%u] model=%s serial=%s", i, model.c_str(), sn.c_str());
      if (selected < 0 && (serial_.empty() || sn == serial_)) {
        selected = static_cast<int>(i);
        model_ = model;
        serial_ = sn;
      }
    }
    if (selected < 0) {
      throw std::runtime_error("camera with serial '" + serial_ + "' not found");
    }

    ret = MV_CC_CreateHandle(&handle_, list.pDeviceInfo[selected]);
    if (ret != MV_OK || handle_ == nullptr) {
      throw std::runtime_error("MV_CC_CreateHandle failed: 0x" + std::to_string(ret));
    }
    ret = MV_CC_OpenDevice(handle_, MV_ACCESS_Exclusive, 0);
    if (ret != MV_OK) {
      throw std::runtime_error("MV_CC_OpenDevice failed: 0x" + std::to_string(ret));
    }

    // Free-run, no hardware trigger.
    check(MV_CC_SetEnumValue(handle_, "TriggerMode", 0), "TriggerMode=Off");

    use_bgr8_ = false;
    if (prefer_bgr8) {
      if (MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BGR8_Packed) == MV_OK) {
        use_bgr8_ = true;
      } else {
        RCLCPP_WARN(get_logger(),
                    "camera does not accept BGR8 directly; falling back to BayerRG8 "
                    "and converting on the host");
      }
    }
    if (!use_bgr8_) {
      check(MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerRG8),
            "PixelFormat=BayerRG8");
    }

    if (offset_x_ > 0) check(MV_CC_SetIntValueEx(handle_, "OffsetX", offset_x_), "OffsetX");
    if (offset_y_ > 0) check(MV_CC_SetIntValueEx(handle_, "OffsetY", offset_y_), "OffsetY");
    if (width_ > 0) check(MV_CC_SetIntValueEx(handle_, "Width", width_), "Width");
    if (height_ > 0) check(MV_CC_SetIntValueEx(handle_, "Height", height_), "Height");

    if (exposure_us_ > 0.0) {
      check(MV_CC_SetEnumValue(handle_, "ExposureAuto", 0), "ExposureAuto=Off");
      check(MV_CC_SetFloatValue(handle_, "ExposureTime",
                                static_cast<float>(exposure_us_)), "ExposureTime");
    }
    if (gain_db_ >= 0.0) {
      check(MV_CC_SetEnumValue(handle_, "GainAuto", 0), "GainAuto=Off");
      check(MV_CC_SetFloatValue(handle_, "Gain", static_cast<float>(gain_db_)), "Gain");
    }
    if (fps_ > 0.0) {
      check(MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true),
            "AcquisitionFrameRateEnable");
      check(MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate",
                                static_cast<float>(fps_)), "AcquisitionFrameRate");
    }

    // Read back the stream geometry actually in use.
    MVCC_INTVALUE_EX int_value;
    std::memset(&int_value, 0, sizeof(int_value));
    if (MV_CC_GetIntValueEx(handle_, "Width", &int_value) == MV_OK) {
      width_ = static_cast<int>(int_value.nCurValue);
    }
    std::memset(&int_value, 0, sizeof(int_value));
    if (MV_CC_GetIntValueEx(handle_, "Height", &int_value) == MV_OK) {
      height_ = static_cast<int>(int_value.nCurValue);
    }

    check(MV_CC_StartGrabbing(handle_), "MV_CC_StartGrabbing");
  }

  bool convertToBgr(const MV_FRAME_OUT& frame, cv::Mat* bgr) {
    const MV_FRAME_OUT_INFO_EX& info = frame.stFrameInfo;
    const int w = static_cast<int>(info.nWidth);
    const int h = static_cast<int>(info.nHeight);
    if (w <= 0 || h <= 0) return false;

    if (use_bgr8_ || info.enPixelType == PixelType_Gvsp_BGR8_Packed) {
      *bgr = cv::Mat(h, w, CV_8UC3, frame.pBufAddr).clone();
      return true;
    }
    if (isMonoChrome(info.enPixelType)) {
      cv::Mat mono(h, w, CV_8UC1, frame.pBufAddr);
      cv::cvtColor(mono, *bgr, cv::COLOR_GRAY2BGR);
      return true;
    }

    const size_t needed = static_cast<size_t>(w) * h * 3;
    if (convert_buffer_.size() < needed) convert_buffer_.resize(needed);
    MV_CC_PIXEL_CONVERT_PARAM_EX cvt;
    std::memset(&cvt, 0, sizeof(cvt));
    cvt.nWidth = info.nWidth;
    cvt.nHeight = info.nHeight;
    cvt.enSrcPixelType = info.enPixelType;
    cvt.pSrcData = frame.pBufAddr;
    cvt.nSrcDataLen = info.nFrameLen;
    cvt.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
    cvt.pDstBuffer = convert_buffer_.data();
    cvt.nDstBufferSize = static_cast<unsigned int>(convert_buffer_.size());
    const int ret = MV_CC_ConvertPixelTypeEx(handle_, &cvt);
    if (ret != MV_OK || cvt.nDstLen == 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "pixel format conversion failed: 0x%08X", ret);
      return false;
    }
    *bgr = cv::Mat(h, w, CV_8UC3, convert_buffer_.data()).clone();
    return true;
  }

  void captureLoop() {
    while (rclcpp::ok() && !stop_) {
      MV_FRAME_OUT frame;
      std::memset(&frame, 0, sizeof(frame));
      const int ret = MV_CC_GetImageBuffer(handle_, &frame,
                                           static_cast<unsigned int>(timeout_ms_));
      if (ret != MV_OK || frame.pBufAddr == nullptr) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "MV_CC_GetImageBuffer failed: 0x%08X", ret);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }
      cv::Mat bgr;
      const bool ok = convertToBgr(frame, &bgr);
      MV_CC_FreeImageBuffer(handle_, &frame);
      if (!ok) continue;

      std_msgs::msg::Header header;
      header.stamp = now();
      header.frame_id = frame_id_;
      publisher_->publish(*cv_bridge::CvImage(header, "bgr8", bgr).toImageMsg());
    }
  }

  void* handle_{nullptr};
  int width_{0};
  int height_{0};
  int offset_x_{0};
  int offset_y_{0};
  double exposure_us_{-1.0};
  double gain_db_{-1.0};
  double fps_{-1.0};
  int timeout_ms_{1000};
  bool use_bgr8_{false};
  std::string serial_;
  std::string model_;
  std::string frame_id_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
  std::vector<unsigned char> convert_buffer_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<MvsCameraNode>());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "mvs_camera_node: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
