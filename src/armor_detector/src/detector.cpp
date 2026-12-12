#include "armor_detector/detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace armor {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr float kNominalGapLengthRatio = 2.45f;  // 135 mm / 55 mm (26 season)

struct Bar {
  cv::Point2f center;
  float length{0.f};
  float width{0.f};
  cv::Point2f axis;  // unit vector pointing "down" (axis.y >= 0)
  Color color{Color::Red};
  float chroma{0.f};      // mean(R - B) over the filled contour
  float brightness{0.f};  // mean luma over the filled contour
  int contour_index{-1};
};

struct Candidate {
  int left{-1};
  int right{-1};
  std::array<cv::Point2f, 4> corners{};
  float score{0.f};
  float number_fraction{0.f};
};

float sampleBilinear(const cv::Mat& img, float x, float y) {
  if (img.empty() || x < 0.f || y < 0.f || x > static_cast<float>(img.cols - 1) ||
      y > static_cast<float>(img.rows - 1)) {
    return 0.f;
  }
  const int x0 = static_cast<int>(std::floor(x));
  const int y0 = static_cast<int>(std::floor(y));
  const int x1 = std::min(x0 + 1, img.cols - 1);
  const int y1 = std::min(y0 + 1, img.rows - 1);
  const float fx = x - static_cast<float>(x0);
  const float fy = y - static_cast<float>(y0);
  const uchar* r0 = img.ptr<uchar>(y0);
  const uchar* r1 = img.ptr<uchar>(y1);
  const float v00 = r0[x0], v10 = r0[x1], v01 = r1[x0], v11 = r1[x1];
  return (v00 * (1.f - fx) + v10 * fx) * (1.f - fy) +
         (v01 * (1.f - fx) + v11 * fx) * fy;
}

cv::Rect boundingRectOfQuad(const std::array<cv::Point2f, 4>& quad, const cv::Size& size) {
  float min_x = std::numeric_limits<float>::max();
  float min_y = std::numeric_limits<float>::max();
  float max_x = std::numeric_limits<float>::lowest();
  float max_y = std::numeric_limits<float>::lowest();
  for (const auto& p : quad) {
    min_x = std::min(min_x, p.x);
    min_y = std::min(min_y, p.y);
    max_x = std::max(max_x, p.x);
    max_y = std::max(max_y, p.y);
  }
  const int x0 = std::max(0, static_cast<int>(std::floor(min_x)));
  const int y0 = std::max(0, static_cast<int>(std::floor(min_y)));
  const int x1 = std::min(size.width, static_cast<int>(std::ceil(max_x)) + 1);
  const int y1 = std::min(size.height, static_cast<int>(std::ceil(max_y)) + 1);
  return cv::Rect(x0, y0, std::max(0, x1 - x0), std::max(0, y1 - y0));
}

float iouOfQuads(const std::array<cv::Point2f, 4>& a,
                 const std::array<cv::Point2f, 4>& b, const cv::Size& size) {
  const cv::Rect ra = boundingRectOfQuad(a, size);
  const cv::Rect rb = boundingRectOfQuad(b, size);
  const int inter = (ra & rb).area();
  const int uni = ra.area() + rb.area() - inter;
  return uni > 0 ? static_cast<float>(inter) / static_cast<float>(uni) : 0.f;
}

// Longest edge of the min-area-rect box gives the true bar axis. OpenCV's
// RotatedRect width/height swap depending on pose (lecture fig. 5), so those
// fields must never be trusted directly for length/width.
bool barAxisFromContour(const std::vector<cv::Point>& contour, cv::Point2f* center,
                        float* length, float* width, cv::Point2f* axis) {
  if (contour.size() < 3) return false;
  const cv::RotatedRect rect = cv::minAreaRect(contour);
  if (rect.size.width <= 0.f || rect.size.height <= 0.f) return false;
  cv::Point2f box[4];
  rect.points(box);
  float best_len = 0.f;
  cv::Point2f best_edge;
  for (int i = 0; i < 4; ++i) {
    const cv::Point2f e = box[(i + 1) % 4] - box[i];
    const float len = std::sqrt(e.x * e.x + e.y * e.y);
    if (len > best_len) {
      best_len = len;
      best_edge = e;
    }
  }
  if (best_len <= 1e-6f) return false;
  cv::Point2f a = best_edge / best_len;
  if (a.y < 0.f || (a.y == 0.f && a.x < 0.f)) a = -a;  // canonical: points down/right
  *center = rect.center;
  *length = std::max(rect.size.width, rect.size.height);
  *width = std::min(rect.size.width, rect.size.height);
  *axis = a;
  return true;
}

// Mean color / brightness inside the (filled) contour, measured on the
// original image. Only the contour bounding box is scanned, which keeps the
// per-contour cost proportional to the bar itself.
bool measureBarPhotometry(const cv::Mat& bgr, const cv::Mat& gray,
                          const std::vector<cv::Point>& contour, float* chroma,
                          float* brightness) {
  cv::Rect roi = cv::boundingRect(contour) & cv::Rect(0, 0, bgr.cols, bgr.rows);
  if (roi.width <= 0 || roi.height <= 0) return false;

  cv::Mat local_mask = cv::Mat::zeros(roi.size(), CV_8U);
  std::vector<std::vector<cv::Point>> shifted(1);
  shifted[0].reserve(contour.size());
  for (const auto& p : contour) shifted[0].emplace_back(p.x - roi.x, p.y - roi.y);
  cv::drawContours(local_mask, shifted, -1, 255, cv::FILLED);

  double sum_r = 0.0, sum_b = 0.0, sum_gray = 0.0;
  int n = 0;
  for (int y = 0; y < roi.height; ++y) {
    const uchar* mask_row = local_mask.ptr<uchar>(y);
    const cv::Vec3b* bgr_row = bgr.ptr<cv::Vec3b>(roi.y + y);
    const uchar* gray_row = gray.ptr<uchar>(roi.y + y);
    for (int x = 0; x < roi.width; ++x) {
      if (mask_row[x] == 0) continue;
      const cv::Vec3b& px = bgr_row[roi.x + x];
      sum_b += px[0];
      sum_gray += gray_row[roi.x + x];
      sum_r += px[2];
      ++n;
    }
  }
  if (n == 0) return false;
  *chroma = static_cast<float>((sum_r - sum_b) / n);
  *brightness = static_cast<float>(sum_gray / n);
  return true;
}

std::vector<Bar> extractBars(const cv::Mat& bgr, const cv::Mat& gray,
                             const Params& params, int* contour_count) {
  cv::Mat mask;
  cv::threshold(gray, mask, params.gray_threshold, 255, cv::THRESH_BINARY);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  *contour_count = static_cast<int>(contours.size());

  std::vector<Bar> bars;
  bars.reserve(contours.size());
  for (std::size_t i = 0; i < contours.size(); ++i) {
    const auto& contour = contours[i];
    if (cv::contourArea(contour) < params.min_bar_area_px) continue;

    Bar bar;
    if (!barAxisFromContour(contour, &bar.center, &bar.length, &bar.width, &bar.axis)) {
      continue;
    }
    if (bar.length < params.min_bar_length_px || bar.width < 1.0f ||
        bar.width > params.max_bar_width_px) {
      continue;
    }
    if (bar.length / bar.width < params.min_bar_aspect) continue;

    const float cos_tilt = std::min(1.f, std::max(0.f, std::fabs(bar.axis.y)));
    const float tilt_deg = static_cast<float>(std::acos(cos_tilt) * 180.0 / kPi);
    if (tilt_deg > params.max_bar_tilt_deg) continue;

    if (!measureBarPhotometry(bgr, gray, contour, &bar.chroma, &bar.brightness)) continue;
    if (std::fabs(bar.chroma) < params.min_color_chroma) continue;  // e.g. a white tube
    bar.color = bar.chroma > 0.f ? Color::Red : Color::Blue;
    bar.contour_index = static_cast<int>(i);
    bars.push_back(bar);
  }
  return bars;
}

// Sample the inter-bar strip and count pixels that are bright w.r.t. the
// bars. The number sticker is the independent evidence that a bar pair is a
// real armor plate and not two unrelated lights.
bool hasNumberEvidence(const cv::Mat& gray, const std::array<cv::Point2f, 4>& quad,
                       float bar_brightness, const Params& params, float* fraction) {
  *fraction = 0.f;
  const cv::Point2f& lt = quad[0];
  const cv::Point2f& rt = quad[1];
  const cv::Point2f& rb = quad[2];
  const cv::Point2f& lb = quad[3];

  // Middle 40% of the gap, spanning from the top edge to the bottom edge.
  const cv::Point2f poly[4] = {
      lt + (rt - lt) * 0.30f,
      lt + (rt - lt) * 0.70f,
      lb + (rb - lb) * 0.70f,
      lb + (rb - lb) * 0.30f,
  };

  std::array<cv::Point2f, 4> quad_poly = {poly[0], poly[1], poly[2], poly[3]};
  const cv::Rect roi = boundingRectOfQuad(quad_poly, gray.size());
  if (roi.width < 2 || roi.height < 2) return false;

  cv::Mat local_mask = cv::Mat::zeros(roi.size(), CV_8U);
  std::vector<cv::Point> shifted(4);
  for (int i = 0; i < 4; ++i) {
    shifted[i] = cv::Point(static_cast<int>(std::lround(poly[i].x)) - roi.x,
                           static_cast<int>(std::lround(poly[i].y)) - roi.y);
  }
  cv::fillConvexPoly(local_mask, shifted, 255);

  const float threshold = params.number_brightness_ratio * bar_brightness;
  int bright = 0, total = 0;
  for (int y = 0; y < roi.height; ++y) {
    const uchar* mask_row = local_mask.ptr<uchar>(y);
    const uchar* gray_row = gray.ptr<uchar>(roi.y + y);
    for (int x = 0; x < roi.width; ++x) {
      if (mask_row[x] == 0) continue;
      ++total;
      if (static_cast<float>(gray_row[roi.x + x]) > threshold) ++bright;
    }
  }
  if (total == 0) return false;
  *fraction = static_cast<float>(bright) / static_cast<float>(total);
  return bright >= params.number_min_pixels && *fraction >= params.number_min_fraction;
}

// Refine a bar endpoint along its axis: walk from the bar centre outward on
// the original luma profile and take the 50%-of-peak crossing (sub-pixel).
cv::Point2f refineEndpoint(const cv::Mat& gray, const Bar& bar, bool top,
                           const Params& params, const cv::Point2f& coarse) {
  if (!params.refine_corners || bar.length < params.min_refine_length_px) {
    return coarse;
  }
  const cv::Point2f dir = top ? -bar.axis : bar.axis;
  const float search = params.refine_search_ratio * bar.length;
  const float start = std::max(0.f, 0.5f * bar.length - search);
  const float end = 0.5f * bar.length + search;

  std::vector<float> dist;
  std::vector<float> value;
  for (float t = start; t <= end + 1e-3f; t += 0.5f) {
    const cv::Point2f p = bar.center + dir * t;
    dist.push_back(t);
    value.push_back(sampleBilinear(gray, p.x, p.y));
  }
  if (dist.size() < 3) return coarse;

  const float peak = *std::max_element(value.begin(), value.end());
  if (peak < 20.f) return coarse;
  const float threshold = peak * params.refine_brightness_ratio;

  // First drop below the half-peak level after having been above it.
  bool started = false;
  for (std::size_t k = 0; k < value.size(); ++k) {
    if (value[k] >= threshold) {
      started = true;
      continue;
    }
    if (!started || k == 0) continue;
    const float v0 = value[k - 1], v1 = value[k];
    const float t0 = dist[k - 1], t1 = dist[k];
    const float alpha = (v0 - threshold) / std::max(1e-6f, v0 - v1);
    const float t_cross = t0 + alpha * (t1 - t0);
    const cv::Point2f refined = bar.center + dir * t_cross;
    if (cv::norm(refined - coarse) > 2.0f * search) return coarse;
    return refined;
  }
  return coarse;  // no edge found inside the search window
}

std::array<cv::Point2f, 4> buildCorners(const cv::Mat& gray, const std::vector<Bar>& bars,
                                        int left, int right, const Params& params) {
  const Bar& bl = bars[left];
  const Bar& br = bars[right];
  const cv::Point2f lt_coarse = bl.center - bl.axis * (0.5f * bl.length);
  const cv::Point2f lb_coarse = bl.center + bl.axis * (0.5f * bl.length);
  const cv::Point2f rt_coarse = br.center - br.axis * (0.5f * br.length);
  const cv::Point2f rb_coarse = br.center + br.axis * (0.5f * br.length);
  return {refineEndpoint(gray, bl, true, params, lt_coarse),
          refineEndpoint(gray, br, true, params, rt_coarse),
          refineEndpoint(gray, br, false, params, rb_coarse),
          refineEndpoint(gray, bl, false, params, lb_coarse)};
}

float quadArea(const std::array<cv::Point2f, 4>& q) {
  float area = 0.f;
  for (int i = 0; i < 4; ++i) {
    const cv::Point2f& p = q[i];
    const cv::Point2f& n = q[(i + 1) % 4];
    area += p.x * n.y - n.x * p.y;
  }
  return 0.5f * std::fabs(area);
}

// Is there another (same-color) bar strictly inside the pair's horizontal
// span? An armor plate contains a number, never a third light bar.
bool hasInnerBar(const std::vector<Bar>& bars, int i, int j,
                 const Params& params) {
  if (!params.reject_inner_bar) return false;
  const Bar& a = bars[i];
  const Bar& b = bars[j];
  const float lo = std::min(a.center.x, b.center.x);
  const float hi = std::max(a.center.x, b.center.x);
  const float min_len = params.inner_bar_length_ratio * std::min(a.length, b.length);
  const float mid_y = 0.5f * (a.center.y + b.center.y);
  for (std::size_t k = 0; k < bars.size(); ++k) {
    if (static_cast<int>(k) == i || static_cast<int>(k) == j) continue;
    const Bar& c = bars[k];
    if (c.color != a.color) continue;
    if (c.center.x <= lo || c.center.x >= hi) continue;
    if (c.length < min_len) continue;
    if (std::fabs(c.center.y - mid_y) > 0.6f * std::max(a.length, b.length)) continue;
    return true;
  }
  return false;
}

}  // namespace

Detector::Detector(const Params& params) : params_(params) {}

bool Detector::detect(const cv::Mat& bgr, Result& result, std::string& error) const {
  result = Result{};
  error.clear();

  if (bgr.empty()) {
    error = "empty image";
    return false;
  }
  if (bgr.type() != CV_8UC3) {
    error = "expected an 8-bit 3-channel BGR image";
    return false;
  }
  if (bgr.cols < 2 || bgr.rows < 2) {
    error = "image is too small";
    return false;
  }

  cv::Mat gray;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);

  std::vector<Bar> bars = extractBars(bgr, gray, params_, &result.stats.contours);
  result.stats.bars = static_cast<int>(bars.size());
  if (bars.size() < 2) return true;

  // Deterministic bar order: left-to-right, then top-to-bottom.
  std::sort(bars.begin(), bars.end(), [](const Bar& a, const Bar& b) {
    if (a.center.x != b.center.x) return a.center.x < b.center.x;
    return a.center.y < b.center.y;
  });

  std::vector<Candidate> candidates;
  const float max_parallel_cos =
      std::cos(params_.max_parallel_deg * static_cast<float>(kPi) / 180.f);

  for (std::size_t i = 0; i < bars.size(); ++i) {
    for (std::size_t j = i + 1; j < bars.size(); ++j) {
      const Bar& a = bars[i];
      const Bar& b = bars[j];
      if (a.color != b.color) continue;

      const float dot = std::fabs(a.axis.x * b.axis.x + a.axis.y * b.axis.y);
      if (dot < max_parallel_cos) continue;

      const float length_ratio =
          std::max(a.length, b.length) / std::min(a.length, b.length);
      if (length_ratio > params_.max_length_ratio) continue;

      // Object model: the two bars are parallel and sit side by side, i.e.
      // their centre offset is perpendicular to the bar axis. This is roll
      // invariant -- a y difference alone is NOT a valid rejection criterion
      // for a rolled plate (the bars keep the same perpendicular offset while
      // their y difference grows with the roll angle).
      cv::Point2f mean_axis = a.axis + b.axis;
      const float axis_norm = std::sqrt(mean_axis.x * mean_axis.x +
                                        mean_axis.y * mean_axis.y);
      if (axis_norm < 1e-6f) continue;
      mean_axis /= axis_norm;
      const cv::Point2f perp(-mean_axis.y, mean_axis.x);
      const cv::Point2f delta = b.center - a.center;
      const float along = std::fabs(delta.x * mean_axis.x + delta.y * mean_axis.y);
      const float across = std::fabs(delta.x * perp.x + delta.y * perp.y);
      if (along > params_.max_center_dy_ratio * std::max(a.length, b.length)) {
        continue;
      }

      const float gap = across;
      const float gap_ratio = gap / (0.5f * (a.length + b.length));
      if (gap_ratio < params_.min_gap_length_ratio ||
          gap_ratio > params_.max_gap_length_ratio) {
        continue;
      }

      ++result.stats.pairs;

      if (hasInnerBar(bars, static_cast<int>(i), static_cast<int>(j), params_)) {
        continue;
      }

      const std::array<cv::Point2f, 4> coarse =
          buildCorners(gray, bars, static_cast<int>(i), static_cast<int>(j), params_);
      // Roll prior: both bars must still read top/bottom in image coordinates.
      if (coarse[0].y >= coarse[3].y - 1.f || coarse[1].y >= coarse[2].y - 1.f) {
        continue;
      }
      if (quadArea(coarse) < 4.f) continue;

      const float bar_brightness = std::min(a.brightness, b.brightness);
      if (params_.enable_number_check) {
        float fraction = 0.f;
        if (!hasNumberEvidence(gray, coarse, bar_brightness, params_, &fraction)) {
          continue;
        }
        Candidate candidate;
        candidate.left = static_cast<int>(i);
        candidate.right = static_cast<int>(j);
        candidate.corners = coarse;
        candidate.number_fraction = fraction;

        const float ratio_error =
            std::fabs(gap_ratio - kNominalGapLengthRatio) / kNominalGapLengthRatio;
        const float parallel_score =
            std::exp(-std::pow((std::acos(std::min(1.f, dot)) * 180.f / kPi) / 12.f, 2.f));
        const float ratio_score = std::exp(-std::pow(ratio_error / 0.25f, 2.f));
        const float balance = 1.f - std::fabs(a.length - b.length) /
                                        std::max(a.length, b.length) * 0.5f;
        const float evidence = std::min(1.f, fraction * 2.5f);
        candidate.score =
            0.35f * ratio_score + 0.25f * parallel_score +
            0.25f * evidence + 0.15f * balance;
        candidates.push_back(candidate);
      } else {
        Candidate candidate;
        candidate.left = static_cast<int>(i);
        candidate.right = static_cast<int>(j);
        candidate.corners = coarse;
        candidate.score = 0.5f;
        candidate.number_fraction = 1.f;
        candidates.push_back(candidate);
      }
    }
  }
  result.stats.verified = static_cast<int>(candidates.size());

  // Conflict resolution: a physical bar may appear in one instance only.
  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) {
              if (a.score != b.score) return a.score > b.score;
              if (a.left != b.left) return a.left < b.left;
              return a.right < b.right;
            });

  std::vector<Candidate> kept;
  for (const auto& candidate : candidates) {
    bool conflict = false;
    for (const auto& other : kept) {
      const bool shares_bar =
          candidate.left == other.left || candidate.left == other.right ||
          candidate.right == other.left || candidate.right == other.right;
      if (shares_bar ||
          iouOfQuads(candidate.corners, other.corners, gray.size()) > params_.nms_iou) {
        conflict = true;
        break;
      }
    }
    if (!conflict) kept.push_back(candidate);
  }

  for (const auto& candidate : kept) {
    Armor armor;
    armor.color = bars[candidate.left].color;
    armor.corners = candidate.corners;
    armor.score = candidate.score;
    result.armors.push_back(armor);
  }
  // Stable output order (not required by the contract, but reproducible).
  std::sort(result.armors.begin(), result.armors.end(),
            [](const Armor& a, const Armor& b) { return a.corners[0].x < b.corners[0].x; });
  result.stats.final = static_cast<int>(result.armors.size());
  return true;
}

}  // namespace armor
