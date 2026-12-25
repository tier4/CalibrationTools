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

#ifndef TIER4_TAG_UTILS__CAMERA_PROJECTION_HPP_
#define TIER4_TAG_UTILS__CAMERA_PROJECTION_HPP_

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <sensor_msgs/msg/camera_info.hpp>

#include <image_geometry/pinhole_camera_model.h>

#include <vector>

/**
 * PnP and projection according to the distortion model of the camera.
 *
 * cv::solvePnP and cv::projectPoints interpret the 4 coefficients of an equidistant (fisheye) lens
 * as those of plumb_bob without any error, so they should not be called directly with the
 * coefficients of a CameraInfo message.
 */
namespace tier4_tag_utils
{

/// Whether the functions of this file can handle the distortion of the camera
bool isDistortionSupported(const sensor_msgs::msg::CameraInfo & camera_info);

/// CameraInfo of the rectified image: a pinhole camera without distortion, whatever the lens is
sensor_msgs::msg::CameraInfo toRectifiedCameraInfo(
  const sensor_msgs::msg::CameraInfo & camera_info);

/// cv::solvePnP for image points in pixels of the (distorted) image
bool solvePnP(
  const std::vector<cv::Point3d> & object_points, const std::vector<cv::Point2d> & image_points,
  const image_geometry::PinholeCameraModel & camera_model, cv::Matx31d & rotation_vector,
  cv::Matx31d & translation_vector, int flags);

/// cv::projectPoints to pixels of the (distorted) image
std::vector<cv::Point2d> projectPoints(
  const std::vector<cv::Point3d> & object_points, const cv::Matx31d & rotation_vector,
  const cv::Matx31d & translation_vector, const image_geometry::PinholeCameraModel & camera_model);

}  // namespace tier4_tag_utils

#endif  // TIER4_TAG_UTILS__CAMERA_PROJECTION_HPP_
