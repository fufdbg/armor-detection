#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "armor_detector/detector.hpp"
#include "armor_detector/params.hpp"
#include "armor_detector/result_io.hpp"

namespace {

constexpr const char* kAssetDir = ARMOR_TEST_ASSET_DIR;
constexpr const char* kOfflineConfig = ARMOR_TEST_CONFIG_DIR "/offline.yaml";

armor::Params loadOfflineParams() {
  armor::Params params;
  std::string error;
  EXPECT_TRUE(armor::loadParams(kOfflineConfig, params, error)) << error;
  return params;
}

bool cornersInsideImage(const armor::Armor& armor, const cv::Size& size) {
  for (const auto& p : armor.corners) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
    if (p.x < 0.f || p.y < 0.f || p.x > size.width || p.y > size.height) return false;
  }
  return true;
}

}  // namespace

TEST(ArmorDetector, OfflineFrameFindsRed4AndBlue2) {
  cv::Mat image = cv::imread(std::string(kAssetDir) + "/offline_frame.jpg",
                             cv::IMREAD_COLOR);
  ASSERT_FALSE(image.empty()) << "offline_frame.jpg is missing";
  ASSERT_EQ(image.size(), cv::Size(720, 432));

  armor::Detector detector(loadOfflineParams());
  armor::Result result;
  std::string error;
  ASSERT_TRUE(detector.detect(image, result, error)) << error;

  ASSERT_EQ(result.armors.size(), 2u) << armor::resultToJson(result, "test", 0.0, 0.0);
  EXPECT_EQ(result.stats.contours, 40);
  EXPECT_EQ(result.stats.final, 2);

  const armor::Armor& left = result.armors[0];
  const armor::Armor& right = result.armors[1];
  EXPECT_EQ(left.color, armor::Color::Red);
  EXPECT_EQ(right.color, armor::Color::Blue);
  EXPECT_LT(left.corners[0].x, right.corners[0].x);

  for (const auto& armor : result.armors) {
    EXPECT_TRUE(cornersInsideImage(armor, image.size()));
    EXPECT_LT(armor.corners[0].y, armor.corners[3].y);
    EXPECT_LT(armor.corners[1].y, armor.corners[2].y);
    EXPECT_LT(armor.corners[0].x, armor.corners[1].x);
    EXPECT_LT(armor.corners[3].x, armor.corners[2].x);
  }

  // Red plate is the near one: bar length ~24 px, gap ~63 px.
  const float red_len = std::hypot(left.corners[0].x - left.corners[3].x,
                                   left.corners[0].y - left.corners[3].y);
  const float red_gap = std::hypot(left.corners[1].x - left.corners[0].x,
                                   left.corners[1].y - left.corners[0].y);
  EXPECT_GT(red_len, 20.f);
  EXPECT_LT(red_len, 40.f);
  EXPECT_GT(red_gap / red_len, 1.8f);
  EXPECT_LT(red_gap / red_len, 3.2f);

  // Blue plate is far: bar length ~13 px, gap ~26 px.
  const float blue_len = std::hypot(right.corners[0].x - right.corners[3].x,
                                    right.corners[0].y - right.corners[3].y);
  const float blue_gap = std::hypot(right.corners[1].x - right.corners[0].x,
                                    right.corners[1].y - right.corners[0].y);
  EXPECT_GT(blue_len, 9.f);
  EXPECT_LT(blue_len, 18.f);
  EXPECT_GT(blue_gap / blue_len, 1.6f);
  EXPECT_LT(blue_gap / blue_len, 3.0f);
}

TEST(ArmorDetector, EmptyImageIsAnInputError) {
  armor::Detector detector;
  armor::Result result;
  std::string error;
  EXPECT_FALSE(detector.detect(cv::Mat(), result, error));
  EXPECT_FALSE(error.empty());
  EXPECT_TRUE(result.armors.empty());
}

TEST(ArmorDetector, GrayscaleImageIsRejected) {
  armor::Detector detector;
  armor::Result result;
  std::string error;
  cv::Mat gray(64, 64, CV_8UC1, cv::Scalar(0));
  EXPECT_FALSE(detector.detect(gray, result, error));
  EXPECT_FALSE(error.empty());
}

TEST(ArmorDetector, ValidFrameWithNoTargetReturnsEmptyList) {
  armor::Detector detector;
  armor::Result result;
  std::string error;
  cv::Mat black(432, 720, CV_8UC3, cv::Scalar(0, 0, 0));
  EXPECT_TRUE(detector.detect(black, result, error));
  EXPECT_TRUE(result.armors.empty());
  EXPECT_EQ(result.stats.final, 0);
}

TEST(ArmorDetector, CornerOrderSurvivesHorizontalFlip) {
  cv::Mat image = cv::imread(std::string(kAssetDir) + "/offline_frame.jpg",
                             cv::IMREAD_COLOR);
  ASSERT_FALSE(image.empty());
  cv::Mat flipped;
  cv::flip(image, flipped, 1);

  armor::Detector detector(loadOfflineParams());
  armor::Result result;
  std::string error;
  ASSERT_TRUE(detector.detect(flipped, result, error)) << error;
  ASSERT_EQ(result.armors.size(), 2u);

  // After the flip the physical left bar of each plate is still corner 0.
  for (const auto& armor : result.armors) {
    EXPECT_LT(armor.corners[0].x, armor.corners[1].x);
    EXPECT_LT(armor.corners[3].x, armor.corners[2].x);
    EXPECT_LT(armor.corners[0].y, armor.corners[3].y);
    EXPECT_LT(armor.corners[1].y, armor.corners[2].y);
  }
  EXPECT_EQ(result.armors[0].color, armor::Color::Blue);
  EXPECT_EQ(result.armors[1].color, armor::Color::Red);
}

TEST(ArmorDetector, ParamsFileOverridesDefaults) {
  armor::Params params;
  std::string error;
  ASSERT_TRUE(armor::loadParams(kOfflineConfig, params, error)) << error;
  EXPECT_EQ(params.gray_threshold, 150);
  EXPECT_FLOAT_EQ(params.min_bar_aspect, 1.6f);
  EXPECT_TRUE(params.enable_number_check);
}

TEST(ArmorDetector, MissingParamsFileFails) {
  armor::Params params;
  std::string error;
  EXPECT_FALSE(armor::loadParams("/nonexistent/armor_params.yaml", params, error));
  EXPECT_FALSE(error.empty());
}
