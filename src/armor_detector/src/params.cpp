#include "armor_detector/params.hpp"

#include <cmath>
#include <opencv2/core.hpp>

namespace armor {
namespace {

void readInt(const cv::FileStorage& fs, const char* key, int& value, std::string& error) {
  cv::FileNode node = fs[key];
  if (node.empty()) return;
  if (!node.isInt()) {
    error = std::string("parameter '") + key + "' must be an integer";
    return;
  }
  node >> value;
}

void readFloat(const cv::FileStorage& fs, const char* key, float& value, std::string& error) {
  cv::FileNode node = fs[key];
  if (node.empty()) return;
  if (!node.isReal() && !node.isInt()) {
    error = std::string("parameter '") + key + "' must be a number";
    return;
  }
  double tmp = 0.0;
  node >> tmp;
  value = static_cast<float>(tmp);
}

void readBool(const cv::FileStorage& fs, const char* key, bool& value, std::string& error) {
  cv::FileNode node = fs[key];
  if (node.empty()) return;
  if (!node.isInt()) {
    error = std::string("parameter '") + key + "' must be 0 or 1";
    return;
  }
  int tmp = 0;
  node >> tmp;
  value = tmp != 0;
}

}  // namespace

bool loadParams(const std::string& path, Params& out, std::string& error) {
  error.clear();
  cv::FileStorage fs;
  try {
    fs.open(path, cv::FileStorage::READ);
  } catch (const cv::Exception& e) {
    error = "cannot read parameter file '" + path + "': " + e.what();
    return false;
  }
  if (!fs.isOpened()) {
    error = "cannot open parameter file '" + path + "'";
    return false;
  }

  readInt(fs, "gray_threshold", out.gray_threshold, error);
  readInt(fs, "min_bar_area_px", out.min_bar_area_px, error);
  readFloat(fs, "min_bar_length_px", out.min_bar_length_px, error);
  readFloat(fs, "max_bar_width_px", out.max_bar_width_px, error);
  readFloat(fs, "min_bar_aspect", out.min_bar_aspect, error);
  readFloat(fs, "max_bar_tilt_deg", out.max_bar_tilt_deg, error);
  readFloat(fs, "min_color_chroma", out.min_color_chroma, error);
  readFloat(fs, "min_gap_length_ratio", out.min_gap_length_ratio, error);
  readFloat(fs, "max_gap_length_ratio", out.max_gap_length_ratio, error);
  readFloat(fs, "max_length_ratio", out.max_length_ratio, error);
  readFloat(fs, "max_parallel_deg", out.max_parallel_deg, error);
  readFloat(fs, "max_center_dy_ratio", out.max_center_dy_ratio, error);
  readBool(fs, "reject_inner_bar", out.reject_inner_bar, error);
  readFloat(fs, "inner_bar_length_ratio", out.inner_bar_length_ratio, error);
  readBool(fs, "enable_number_check", out.enable_number_check, error);
  readFloat(fs, "number_brightness_ratio", out.number_brightness_ratio, error);
  readFloat(fs, "number_min_fraction", out.number_min_fraction, error);
  readInt(fs, "number_min_pixels", out.number_min_pixels, error);
  readBool(fs, "refine_corners", out.refine_corners, error);
  readFloat(fs, "min_refine_length_px", out.min_refine_length_px, error);
  readFloat(fs, "refine_search_ratio", out.refine_search_ratio, error);
  readFloat(fs, "refine_brightness_ratio", out.refine_brightness_ratio, error);
  readFloat(fs, "nms_iou", out.nms_iou, error);

  if (!error.empty()) return false;

  if (out.gray_threshold < 0 || out.gray_threshold > 255) {
    error = "gray_threshold must be in [0, 255]";
    return false;
  }
  if (out.min_bar_length_px <= 0.0f || out.max_bar_width_px <= 0.0f ||
      out.min_bar_aspect <= 1.0f || out.max_bar_tilt_deg <= 0.0f ||
      out.max_bar_tilt_deg >= 90.0f) {
    error = "invalid bar geometry parameters";
    return false;
  }
  if (out.min_gap_length_ratio <= 0.0f ||
      out.max_gap_length_ratio <= out.min_gap_length_ratio) {
    error = "invalid gap/length ratio range";
    return false;
  }
  if (out.number_brightness_ratio <= 0.0f || out.number_brightness_ratio > 1.0f ||
      out.number_min_fraction < 0.0f || out.number_min_fraction > 1.0f) {
    error = "invalid number-check parameters";
    return false;
  }
  if (out.nms_iou <= 0.0f || out.nms_iou > 1.0f) {
    error = "nms_iou must be in (0, 1]";
    return false;
  }
  return true;
}

}  // namespace armor
