// Offline entry point: image file -> instance list + annotated image + JSON.
// Shares the exact same core library as the ROS 2 node (chapter 6.1), so any
// on-site frame saved as PNG can be replayed here bit-for-bit.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "armor_detector/detector.hpp"
#include "armor_detector/params.hpp"
#include "armor_detector/result_io.hpp"

namespace {

void printUsage(const char* argv0) {
  std::printf(
      "usage: %s --input <image> [options]\n"
      "  --params <yaml>      detector parameter file (OpenCV FileStorage)\n"
      "  --out-marked <png>   write annotated image\n"
      "  --out-panel <png>    write original|marked + message text panel\n"
      "  --out-json <json>    write structured result (same format as the node)\n"
      "  --repeat <n>         run detection n times for timing (default 1)\n"
      "  --quiet              only print the result summary\n",
      argv0);
}

}  // namespace

int main(int argc, char** argv) {
  std::string input;
  std::string params_path;
  std::string out_marked;
  std::string out_panel;
  std::string out_json;
  int repeat = 1;
  bool quiet = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next = [&](std::string* dst) -> bool {
      if (i + 1 >= argc) return false;
      *dst = argv[++i];
      return true;
    };
    if (arg == "--input") {
      if (!next(&input)) { printUsage(argv[0]); return 2; }
    } else if (arg == "--params") {
      if (!next(&params_path)) { printUsage(argv[0]); return 2; }
    } else if (arg == "--out-marked") {
      if (!next(&out_marked)) { printUsage(argv[0]); return 2; }
    } else if (arg == "--out-panel") {
      if (!next(&out_panel)) { printUsage(argv[0]); return 2; }
    } else if (arg == "--out-json") {
      if (!next(&out_json)) { printUsage(argv[0]); return 2; }
    } else if (arg == "--repeat") {
      std::string value;
      if (!next(&value)) { printUsage(argv[0]); return 2; }
      repeat = std::max(1, std::atoi(value.c_str()));
    } else if (arg == "--quiet") {
      quiet = true;
    } else if (arg == "--help" || arg == "-h") {
      printUsage(argv[0]);
      return 0;
    } else {
      std::fprintf(stderr, "unknown argument: %s\n", arg.c_str());
      printUsage(argv[0]);
      return 2;
    }
  }

  if (input.empty()) {
    printUsage(argv[0]);
    return 2;
  }

  cv::Mat image = cv::imread(input, cv::IMREAD_COLOR);
  if (image.empty()) {
    std::fprintf(stderr, "error: cannot read image '%s'\n", input.c_str());
    return 2;
  }

  armor::Params params = armor::Params::defaults();
  if (!params_path.empty()) {
    std::string error;
    if (!armor::loadParams(params_path, params, error)) {
      std::fprintf(stderr, "error: %s\n", error.c_str());
      return 2;
    }
  }

  armor::Detector detector(params);
  armor::Result result;
  std::string error;

  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < repeat; ++i) {
    if (!detector.detect(image, result, error)) {
      std::fprintf(stderr, "error: %s\n", error.c_str());
      return 2;
    }
  }
  const auto end = std::chrono::steady_clock::now();
  const double mean_ms =
      std::chrono::duration<double, std::milli>(end - start).count() / repeat;

  if (!quiet) {
    std::printf("image: %s (%dx%d)\n", input.c_str(), image.cols, image.rows);
    std::printf("params: %s\n", params_path.empty() ? "<defaults>" : params_path.c_str());
  }
  std::printf(
      "stats: contours=%d bars=%d pairs=%d verified=%d final=%d\n",
      result.stats.contours, result.stats.bars, result.stats.pairs,
      result.stats.verified, result.stats.final);
  for (std::size_t i = 0; i < result.armors.size(); ++i) {
    const armor::Armor& a = result.armors[i];
    std::printf("armor[%zu] %s score=%.3f corners=[", i, armor::colorName(a.color),
                a.score);
    for (int k = 0; k < 4; ++k) {
      std::printf("(%.2f,%.2f)%s", a.corners[k].x, a.corners[k].y, k == 3 ? "" : ",");
    }
    std::printf("]\n");
  }
  if (repeat > 1) {
    std::printf("mean detect time: %.3f ms (%d runs)\n", mean_ms, repeat);
  }

  if (!out_marked.empty()) {
    const cv::Mat marked = armor::drawDetections(image, result);
    if (!cv::imwrite(out_marked, marked)) {
      std::fprintf(stderr, "error: cannot write '%s'\n", out_marked.c_str());
      return 2;
    }
  }
  if (!out_panel.empty()) {
    const cv::Mat marked = armor::drawDetections(image, result);
    const cv::Mat panel = armor::makeDemoPanel(image, marked, result);
    if (!cv::imwrite(out_panel, panel)) {
      std::fprintf(stderr, "error: cannot write '%s'\n", out_panel.c_str());
      return 2;
    }
  }
  if (!out_json.empty()) {
    const std::string json =
        armor::resultToJson(result, "offline", 0.0, mean_ms);
    if (!armor::writeTextFile(out_json, json, error)) {
      std::fprintf(stderr, "error: %s\n", error.c_str());
      return 2;
    }
  }

  // Contract: a valid frame with zero targets is a successful empty list.
  return 0;
}
