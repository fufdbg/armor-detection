// Detector parameters. All lengths are in pixels of the input image; the
// values used for the 720x432 offline image live in config/offline.yaml and
// the values for the real camera in config/camera.yaml.
#pragma once

#include <string>

namespace armor {

struct Params {
  // --- segmentation -------------------------------------------------------
  int gray_threshold = 150;  // luma threshold on the self-luminous bars

  // --- single bar (primitive) filter --------------------------------------
  int min_bar_area_px = 8;
  float min_bar_length_px = 6.0f;    // ~ farthest working distance
  float max_bar_width_px = 24.0f;
  float min_bar_aspect = 1.6f;       // length / width
  float max_bar_tilt_deg = 30.0f;    // deviation from vertical
  float min_color_chroma = 12.0f;    // |mean(R-B)| below this = achromatic

  // --- pair (object model) filter -----------------------------------------
  float min_gap_length_ratio = 1.1f;  // gap / mean bar length
  float max_gap_length_ratio = 3.6f;
  float max_length_ratio = 1.5f;
  float max_parallel_deg = 20.0f;
  float max_center_dy_ratio = 0.6f;   // |dy| / max bar length
  bool reject_inner_bar = true;       // a third bar inside the gap is illegal
  float inner_bar_length_ratio = 0.75f;

  // --- independent evidence: the white number between the bars -------------
  bool enable_number_check = true;
  float number_brightness_ratio = 0.45f;  // relative to dimmer bar's mean
  float number_min_fraction = 0.05f;      // of the sampled inter-bar strip
  int number_min_pixels = 6;

  // --- key point refinement ------------------------------------------------
  bool refine_corners = true;
  float min_refine_length_px = 14.0f;  // far-away bars are too small to refine
  float refine_search_ratio = 0.30f;   // +-30% of bar length around coarse end
  float refine_brightness_ratio = 0.5f;

  // --- conflict resolution -------------------------------------------------
  float nms_iou = 0.4f;

  static Params defaults() { return Params{}; }
};

// Load a parameter file (OpenCV FileStorage YAML, %YAML:1.0). Missing keys
// keep their default value, which lets one file be a sparse override.
bool loadParams(const std::string& path, Params& out, std::string& error);

}  // namespace armor
