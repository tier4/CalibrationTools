// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <tier4_tag_utils/apriltag_hypothesis.hpp>
#include <tier4_tag_utils/camera_projection.hpp>

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace
{

sensor_msgs::msg::CameraInfo makeCameraInfo(
  const std::string & distortion_model, const std::vector<double> & d)
{
  sensor_msgs::msg::CameraInfo camera_info;
  camera_info.width = 2880;
  camera_info.height = 1860;
  camera_info.k = {1500.0, 0.0, 1430.0, 0.0, 1502.0, 937.0, 0.0, 0.0, 1.0};
  camera_info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  camera_info.p = {1250.0, 0.0, 1410.0, 0.0, 0.0, 1256.0, 940.0, 0.0, 0.0, 0.0, 1.0, 0.0};
  camera_info.distortion_model = distortion_model;
  camera_info.d = d;
  return camera_info;
}

image_geometry::PinholeCameraModel makeModel(const sensor_msgs::msg::CameraInfo & camera_info)
{
  image_geometry::PinholeCameraModel camera_model;
  camera_model.fromCameraInfo(camera_info);
  return camera_model;
}

const std::vector<double> fisheye_coeffs{0.12, -0.03, 0.02, -0.005};
const std::vector<double> plumb_bob_coeffs{-0.3, 0.1, 0.001, -0.002, -0.02};

// Points spread over the field of view, up to about 50 degrees
const std::vector<cv::Point3d> object_points{{-5.0, -1.0, 4.5}, {-4.0, 1.5, 5.0}, {-1.0, -1.0, 6.0},
                                             {0.0, 1.0, 4.0},   {1.5, -1.5, 5.0}, {3.0, 1.0, 7.0},
                                             {5.0, -1.0, 4.5},  {4.0, 1.5, 5.5}};
const cv::Matx31d rotation(0.05, -0.1, 0.02);
const cv::Matx31d translation(0.1, -0.2, 0.3);

}  // namespace

class PoseRecovery : public ::testing::TestWithParam<sensor_msgs::msg::CameraInfo>
{
};

// The pose has to be recovered from the pixels of the distorted image, for each distortion model
TEST_P(PoseRecovery, solvePnPInvertsProjectPoints)
{
  const auto camera_model = makeModel(GetParam());
  const auto image_points =
    tier4_tag_utils::projectPoints(object_points, rotation, translation, camera_model);

  for (int flags : {cv::SOLVEPNP_SQPNP, cv::SOLVEPNP_ITERATIVE}) {
    cv::Matx31d rvec, tvec;
    ASSERT_TRUE(
      tier4_tag_utils::solvePnP(object_points, image_points, camera_model, rvec, tvec, flags));
    EXPECT_LT(cv::norm(rvec - rotation), 1e-3);
    EXPECT_LT(cv::norm(tvec - translation), 1e-3);
  }
}

INSTANTIATE_TEST_SUITE_P(
  DistortionModels, PoseRecovery,
  ::testing::Values(
    makeCameraInfo("equidistant", fisheye_coeffs), makeCameraInfo("plumb_bob", {0, 0, 0, 0, 0}),
    makeCameraInfo("plumb_bob", {-0.1, 0.01, 0.001, -0.002, 0.0})));

// The coefficients of an equidistant lens were silently used as those of plumb_bob
TEST(CameraProjection, equidistantFollowsTheFisheyeModel)
{
  const auto camera_model = makeModel(makeCameraInfo("equidistant", {0.0, 0.0, 0.0, 0.0}));
  const auto pixels = tier4_tag_utils::projectPoints(
    {{1.0, 0.0, 1.0}}, cv::Matx31d::zeros(), cv::Matx31d::zeros(), camera_model);

  // r = f * theta, 45 degrees off the optical axis
  EXPECT_NEAR(pixels[0].x, 1430.0 + 1500.0 * CV_PI / 4.0, 1e-6);
  EXPECT_NEAR(pixels[0].y, 937.0, 1e-6);
}

// The results of the cameras that were already supported must not change
TEST(CameraProjection, plumbBobIsTheSameAsOpenCV)
{
  const auto camera_model = makeModel(makeCameraInfo("plumb_bob", plumb_bob_coeffs));
  std::vector<cv::Point2d> expected_points;
  cv::projectPoints(
    object_points, rotation, translation, camera_model.intrinsicMatrix(),
    camera_model.distortionCoeffs(), expected_points);
  const auto image_points =
    tier4_tag_utils::projectPoints(object_points, rotation, translation, camera_model);
  EXPECT_EQ(image_points, expected_points);

  cv::Matx31d expected_rvec, expected_tvec, rvec, tvec;
  cv::solvePnP(
    object_points, image_points, camera_model.intrinsicMatrix(), camera_model.distortionCoeffs(),
    expected_rvec, expected_tvec, false, cv::SOLVEPNP_SQPNP);
  tier4_tag_utils::solvePnP(
    object_points, image_points, camera_model, rvec, tvec, cv::SOLVEPNP_SQPNP);
  EXPECT_EQ(rvec, expected_rvec);
  EXPECT_EQ(tvec, expected_tvec);
}

// An equidistant model with null coefficients is not a pinhole, so the model has to change too
TEST(CameraProjection, rectifiedImageIsAPinhole)
{
  const auto camera_model = makeModel(
    tier4_tag_utils::toRectifiedCameraInfo(makeCameraInfo("equidistant", fisheye_coeffs)));
  const auto pixels = tier4_tag_utils::projectPoints(
    {{1.0, 0.5, 1.0}}, cv::Matx31d::zeros(), cv::Matx31d::zeros(), camera_model);

  EXPECT_NEAR(pixels[0].x, 1410.0 + 1250.0, 1e-6);
  EXPECT_NEAR(pixels[0].y, 940.0 + 1256.0 * 0.5, 1e-6);
}

TEST(CameraProjection, unsupportedDistortionIsRejected)
{
  using tier4_tag_utils::isDistortionSupported;

  EXPECT_TRUE(isDistortionSupported(makeCameraInfo("equidistant", fisheye_coeffs)));
  EXPECT_TRUE(isDistortionSupported(makeCameraInfo("plumb_bob", plumb_bob_coeffs)));
  EXPECT_TRUE(
    isDistortionSupported(makeCameraInfo("rational_polynomial", {1, 1, 0, 0, 1, 1, 1, 1})));
  EXPECT_TRUE(isDistortionSupported(makeCameraInfo("", {})));
  EXPECT_FALSE(isDistortionSupported(makeCameraInfo("equidistant", {0.1, 0.1})));
  EXPECT_FALSE(isDistortionSupported(makeCameraInfo("unknown_model", {0.1, 0.1, 0.1, 0.1})));
}

// The 3d corners of a single tag near the border of a fisheye image were off by meters
TEST(ApriltagHypothesis, cornersOfAFisheyeCamera)
{
  auto camera_model = makeModel(makeCameraInfo("equidistant", fisheye_coeffs));
  const cv::Matx31d tag_rotation(CV_PI, 0.0, 0.0);
  const std::vector<cv::Point3d> tag{
    {-0.3, 0.3, 0.0}, {0.3, 0.3, 0.0}, {0.3, -0.3, 0.0}, {-0.3, -0.3, 0.0}};
  const cv::Point3d center(4.0, 0.5, 4.0);

  tier4_tag_utils::ApriltagHypothesis hypothesis(0, camera_model);
  hypothesis.setTagSize(0.6);
  hypothesis.update(
    tier4_tag_utils::projectPoints(
      tag, tag_rotation, cv::Matx31d(center.x, center.y, center.z), camera_model),
    rclcpp::Time(1, 0));

  EXPECT_LT(cv::norm(hypothesis.getCenter3d() - center), 0.01);
}
