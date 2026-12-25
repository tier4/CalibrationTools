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

#include <opencv2/calib3d.hpp>
#include <tier4_tag_utils/camera_projection.hpp>

#include <sensor_msgs/distortion_models.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace tier4_tag_utils
{

namespace
{

constexpr std::size_t num_fisheye_coeffs = 4;

bool isFisheye(const image_geometry::PinholeCameraModel & camera_model)
{
  return camera_model.cameraInfo().distortion_model == sensor_msgs::distortion_models::EQUIDISTANT;
}

cv::Vec4d getFisheyeCoeffs(const image_geometry::PinholeCameraModel & camera_model)
{
  const auto & d = camera_model.cameraInfo().d;
  return cv::Vec4d(d.at(0), d.at(1), d.at(2), d.at(3));
}

}  // namespace

bool isDistortionSupported(const sensor_msgs::msg::CameraInfo & camera_info)
{
  namespace models = sensor_msgs::distortion_models;

  if (camera_info.distortion_model == models::EQUIDISTANT) {
    return camera_info.d.size() == num_fisheye_coeffs;
  }

  const bool no_distortion =
    std::all_of(camera_info.d.begin(), camera_info.d.end(), [](double d) { return d == 0.0; });

  return no_distortion || camera_info.distortion_model == models::PLUMB_BOB ||
         camera_info.distortion_model == models::RATIONAL_POLYNOMIAL;
}

sensor_msgs::msg::CameraInfo toRectifiedCameraInfo(const sensor_msgs::msg::CameraInfo & camera_info)
{
  sensor_msgs::msg::CameraInfo rectified = camera_info;
  rectified.k[0] = camera_info.p[0];
  rectified.k[2] = camera_info.p[2];
  rectified.k[4] = camera_info.p[5];
  rectified.k[5] = camera_info.p[6];
  rectified.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
  rectified.d.assign(5, 0.0);

  return rectified;
}

bool solvePnP(
  const std::vector<cv::Point3d> & object_points, const std::vector<cv::Point2d> & image_points,
  const image_geometry::PinholeCameraModel & camera_model, cv::Matx31d & rotation_vector,
  cv::Matx31d & translation_vector, int flags)
{
  if (!isFisheye(camera_model)) {
    return cv::solvePnP(
      object_points, image_points, camera_model.intrinsicMatrix(), camera_model.distortionCoeffs(),
      rotation_vector, translation_vector, false, flags);
  }

  // There is no fisheye PnP in OpenCV: solve it in the normalized image plane
  std::vector<cv::Point2d> normalized_points;
  cv::fisheye::undistortPoints(
    image_points, normalized_points, camera_model.intrinsicMatrix(),
    getFisheyeCoeffs(camera_model));

  // OpenCV marks the points that it can not undistort with a huge negative value
  constexpr double max_normalized_coordinate = 1e5;
  const bool undistorted =
    std::all_of(normalized_points.begin(), normalized_points.end(), [](const cv::Point2d & p) {
      return std::abs(p.x) < max_normalized_coordinate && std::abs(p.y) < max_normalized_coordinate;
    });

  if (!undistorted) {
    return false;
  }

  return cv::solvePnP(
    object_points, normalized_points, cv::Matx33d::eye(), cv::noArray(), rotation_vector,
    translation_vector, false, flags);
}

std::vector<cv::Point2d> projectPoints(
  const std::vector<cv::Point3d> & object_points, const cv::Matx31d & rotation_vector,
  const cv::Matx31d & translation_vector, const image_geometry::PinholeCameraModel & camera_model)
{
  std::vector<cv::Point2d> projected_points;

  if (isFisheye(camera_model)) {
    cv::fisheye::projectPoints(
      object_points, projected_points, rotation_vector, translation_vector,
      camera_model.intrinsicMatrix(), getFisheyeCoeffs(camera_model));
  } else {
    cv::projectPoints(
      object_points, rotation_vector, translation_vector, camera_model.intrinsicMatrix(),
      camera_model.distortionCoeffs(), projected_points);
  }

  return projected_points;
}

}  // namespace tier4_tag_utils
