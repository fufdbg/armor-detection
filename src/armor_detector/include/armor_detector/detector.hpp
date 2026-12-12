// Stateless armor detector core.
//
// Thread safety: detect() uses only local state and is safe to call from
// several threads with the same Detector instance.
#pragma once

#include <string>

#include <opencv2/core.hpp>

#include "armor_detector/params.hpp"
#include "armor_detector/types.hpp"

namespace armor {

class Detector {
 public:
  explicit Detector(const Params& params = Params::defaults());

  // detections: image -> instance list. The input image is never modified.
  // Returns false only for invalid input (empty / unsupported format); a
  // valid image with no target is a success with an empty instance list.
  bool detect(const cv::Mat& bgr, Result& result, std::string& error) const;

  const Params& params() const { return params_; }

 private:
  Params params_;
};

}  // namespace armor
