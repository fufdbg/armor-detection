// Core detection data types. This header (and the whole armor_detector core
// library) depends on OpenCV only -- no rclcpp, no cv_bridge, no ROS messages.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace armor {

// Output color enum. Values match armor_interfaces/Armor.msg constants.
enum class Color : std::uint8_t {
  Red = 0,
  Blue = 1,
};

inline const char* colorName(Color c) { return c == Color::Red ? "RED" : "BLUE"; }

struct Armor {
  Color color{Color::Red};
  // Ordered exactly as the task contract: 0 left-top, 1 right-top,
  // 2 right-bottom, 3 left-bottom, in ORIGINAL image pixel coordinates.
  std::array<cv::Point2f, 4> corners{};
  float score{0.0f};
};

// Per-stage candidate counts, used both for the "stage pass table" in the
// README and for on-line diagnostics.
struct StageStats {
  int contours{0};      // external contours after thresholding
  int bars{0};          // single light bars after shape/color filtering
  int pairs{0};         // geometrically consistent bar pairs
  int verified{0};      // pairs that passed the number evidence check
  int final{0};         // instances after conflict resolution
};

struct Result {
  std::vector<Armor> armors;
  StageStats stats;
};

}  // namespace armor
