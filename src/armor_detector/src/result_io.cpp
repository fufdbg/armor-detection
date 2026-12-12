#include "armor_detector/result_io.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace armor {
namespace {

std::string escapeJson(const std::string& in) {
  std::string out;
  out.reserve(in.size());
  for (char c : in) {
    if (c == '"' || c == '\\') out.push_back('\\');
    out.push_back(c);
  }
  return out;
}

cv::Scalar colorBgr(Color c) { return c == Color::Red ? cv::Scalar(0, 0, 255) : cv::Scalar(255, 0, 0); }

void putTextWithShadow(cv::Mat& img, const std::string& text, cv::Point org,
                       double scale, cv::Scalar color) {
  cv::putText(img, text, org + cv::Point(1, 1), cv::FONT_HERSHEY_SIMPLEX, scale,
              cv::Scalar(0, 0, 0), 2, cv::LINE_AA);
  cv::putText(img, text, org, cv::FONT_HERSHEY_SIMPLEX, scale, color, 1, cv::LINE_AA);
}

}  // namespace

std::string resultToJson(const Result& result, const std::string& frame_id,
                         double stamp_sec, double proc_ms) {
  std::ostringstream os;
  os << std::fixed << std::setprecision(4);
  os << "{\n";
  os << "  \"frame_id\": \"" << escapeJson(frame_id) << "\",\n";
  os << "  \"stamp_sec\": " << stamp_sec << ",\n";
  os << "  \"proc_ms\": " << proc_ms << ",\n";
  os << "  \"n\": " << result.armors.size() << ",\n";
  os << "  \"stats\": {\"contours\": " << result.stats.contours
     << ", \"bars\": " << result.stats.bars << ", \"pairs\": " << result.stats.pairs
     << ", \"verified\": " << result.stats.verified << ", \"final\": "
     << result.stats.final << "},\n";
  os << "  \"armors\": [\n";
  for (std::size_t i = 0; i < result.armors.size(); ++i) {
    const Armor& a = result.armors[i];
    os << "    {\"color\": \"" << colorName(a.color) << "\", \"score\": " << a.score
       << ", \"corners\": [";
    for (int k = 0; k < 4; ++k) {
      os << "[" << a.corners[k].x << ", " << a.corners[k].y << "]";
      if (k != 3) os << ", ";
    }
    os << "]}";
    if (i + 1 != result.armors.size()) os << ",";
    os << "\n";
  }
  os << "  ]\n}\n";
  return os.str();
}

bool writeTextFile(const std::string& path, const std::string& content,
                   std::string& error) {
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    error = "cannot open '" + path + "' for writing";
    return false;
  }
  out << content;
  if (!out.good()) {
    error = "failed while writing '" + path + "'";
    return false;
  }
  return true;
}

cv::Mat drawDetections(const cv::Mat& bgr, const Result& result) {
  cv::Mat marked = bgr.clone();
  const cv::Point corner_offsets[4] = {cv::Point(-20, -8), cv::Point(7, -8),
                                       cv::Point(7, 20), cv::Point(-20, 20)};
  for (const auto& armor : result.armors) {
    const cv::Scalar color = colorBgr(armor.color);
    std::vector<cv::Point> poly;
    poly.reserve(4);
    for (const auto& p : armor.corners) {
      poly.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
    }
    cv::polylines(marked, poly, true, color, 2, cv::LINE_AA);

    for (int i = 0; i < 4; ++i) {
      const cv::Point p = poly[i];
      cv::circle(marked, p, 4, color, -1, cv::LINE_AA);
      cv::circle(marked, p, 4, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
      cv::Point org = p + corner_offsets[i];
      org.x = std::max(2, std::min(marked.cols - 14, org.x));
      org.y = std::max(14, std::min(marked.rows - 4, org.y));
      putTextWithShadow(marked, std::to_string(i), org, 0.5, cv::Scalar(255, 255, 255));
    }

    // Class label above the plate, on a dark background so it never hides the
    // number sticker that the pose solver does not consume but humans check.
    cv::Rect box = cv::boundingRect(poly);
    char label[32];
    std::snprintf(label, sizeof(label), "%s %.2f", colorName(armor.color), armor.score);
    int baseline = 0;
    const cv::Size text_size =
        cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
    const int lx = std::max(0, std::min(marked.cols - text_size.width - 6, box.x));
    const int ly = std::max(0, box.y - text_size.height - 4);
    cv::rectangle(marked,
                  cv::Rect(lx, ly, text_size.width + 6, text_size.height + 2),
                  cv::Scalar(0, 0, 0), cv::FILLED);
    cv::putText(marked, label, cv::Point(lx + 3, ly + text_size.height),
                cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv::LINE_AA);
  }
  return marked;
}

cv::Mat makeDemoPanel(const cv::Mat& bgr, const cv::Mat& marked, const Result& result) {
  const int text_height = 132;
  const int width = bgr.cols + marked.cols;
  const int height = std::max(bgr.rows, marked.rows) + text_height;
  cv::Mat panel(height, width, CV_8UC3, cv::Scalar(0, 0, 0));

  bgr.copyTo(panel(cv::Rect(0, 0, bgr.cols, bgr.rows)));
  marked.copyTo(panel(cv::Rect(bgr.cols, 0, marked.cols, marked.rows)));

  putTextWithShadow(panel, "ORIGINAL", cv::Point(10, 24), 0.6, cv::Scalar(200, 200, 200));
  putTextWithShadow(panel, "DETECTION RESULT", cv::Point(bgr.cols + 10, 24), 0.6,
                    cv::Scalar(200, 200, 200));

  int y = std::max(bgr.rows, marked.rows) + 26;
  char line[256];
  std::snprintf(line, sizeof(line),
                "ArmorArray.armors = %zu   stats: contour %d -> bar %d -> pair %d -> "
                "verify %d -> final %d",
                result.armors.size(), result.stats.contours, result.stats.bars,
                result.stats.pairs, result.stats.verified, result.stats.final);
  putTextWithShadow(panel, line, cv::Point(10, y), 0.5, cv::Scalar(255, 255, 255));
  for (std::size_t i = 0; i < result.armors.size() && i < 4; ++i) {
    const Armor& a = result.armors[i];
    y += 24;
    std::snprintf(line, sizeof(line),
                  "[%zu] %s score=%.3f  P0(%.1f,%.1f) P1(%.1f,%.1f) P2(%.1f,%.1f) "
                  "P3(%.1f,%.1f)",
                  i, colorName(a.color), a.score, a.corners[0].x, a.corners[0].y,
                  a.corners[1].x, a.corners[1].y, a.corners[2].x, a.corners[2].y,
                  a.corners[3].x, a.corners[3].y);
    putTextWithShadow(panel, line, cv::Point(10, y), 0.45, cv::Scalar(0, 255, 255));
  }
  return panel;
}

}  // namespace armor
