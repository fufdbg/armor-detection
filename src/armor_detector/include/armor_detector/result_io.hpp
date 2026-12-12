// Result serialization and visualization helpers.
#pragma once

#include <string>

#include <opencv2/core.hpp>

#include "armor_detector/types.hpp"

namespace armor {

// JSON text for one frame result. Used both by the offline tool and by the
// ROS node's same-frame snapshot, so the two can be compared byte-for-byte.
std::string resultToJson(const Result& result, const std::string& frame_id,
                         double stamp_sec, double proc_ms);

bool writeTextFile(const std::string& path, const std::string& content,
                   std::string& error);

// Returns a NEW image with annotations; `bgr` is left untouched.
cv::Mat drawDetections(const cv::Mat& bgr, const Result& result);

// Side-by-side demo panel: original (unmodified) + marked + message text.
cv::Mat makeDemoPanel(const cv::Mat& bgr, const cv::Mat& marked,
                      const Result& result);

}  // namespace armor
