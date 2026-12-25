#!/usr/bin/env python3

# Copyright 2024 TIER IV, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from interactive_camera_lidar_calibrator.calibrator import Calibrator
from interactive_camera_lidar_calibrator.utils import camera_lidar_calibrate_intrinsics
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo
from tier4_calibration_views.camera_projection import project_points
from tier4_calibration_views.utils import cv_to_transformation_matrix

K = np.array([[1000.0, 0.0, 960.0], [0.0, 1000.0, 640.0], [0.0, 0.0, 1.0]])
MODELS = {
    "equidistant": np.array([0.1, -0.01, 0.002, -0.0005]),
    "plumb_bob": np.array([-0.1, 0.01, 0.0, 0.0, 0.0]),
}
RVEC = np.array([0.1, -0.2, 0.05])
TVEC = np.array([0.3, -0.1, 0.2])
TRANSFORM = cv_to_transformation_matrix(TVEC, RVEC)


def make_pairs(distortion_model, k=K, num=40):
    rng = np.random.default_rng(0)
    depth = rng.uniform(3.0, 20.0, num)
    camera_points = np.stack(
        [depth * rng.uniform(-0.8, 0.8, num), depth * rng.uniform(-0.5, 0.5, num), depth], axis=1
    )
    points = (camera_points - TVEC) @ TRANSFORM[0:3, 0:3]
    return points, project_points(points, RVEC, TVEC, k, MODELS[distortion_model], distortion_model)


def make_calibrator(distortion_model, method, use_ransac):
    calibrator = Calibrator()
    calibrator.set_min_points(6)
    calibrator.set_inlier_error(5.0)
    calibrator.set_method(method)
    calibrator.set_ransac(use_ransac)
    calibrator.set_camera_info(K.reshape(-1), MODELS[distortion_model], distortion_model)
    return calibrator


@pytest.mark.parametrize("use_ransac", [False, True])
@pytest.mark.parametrize("method", ["iterative", "sqpnp"])
@pytest.mark.parametrize("distortion_model", list(MODELS))
def test_extrinsics(distortion_model, method, use_ransac):
    """The extrinsics are recovered for both camera families, with outliers when using RANSAC."""
    np.random.seed(0)
    points, pixels = make_pairs(distortion_model)
    if use_ransac:
        pixels[:4] += 100.0
    calibrator = make_calibrator(distortion_model, method, use_ransac)
    transform = calibrator.calibrate(list(points), list(pixels))
    np.testing.assert_allclose(transform, TRANSFORM, atol=2e-3)
    _, inliers = calibrator.calculate_reproj_error(
        list(points), list(pixels), transform_matrix=transform
    )
    assert inliers.sum() == (36 if use_ransac else 40)


@pytest.mark.parametrize("use_ransac", [False, True])
def test_failed_pnp_gives_no_transform(use_ransac):
    """A failed PnP used to be reported as a valid (and meaningless) calibration."""
    points, pixels = make_pairs("equidistant")
    pixels[:] = 1e5
    assert make_calibrator("equidistant", "sqpnp", use_ransac).calibrate(points, pixels) is None


@pytest.mark.parametrize("distortion_model", list(MODELS))
def test_intrinsics(distortion_model):
    """The intrinsics are optimized with the model of the camera, from non-planar points."""
    points, pixels = make_pairs(distortion_model)
    camera_info = CameraInfo(width=1920, height=1280, distortion_model=distortion_model)
    camera_info.k = [1020.0, 0.0, 950.0, 0.0, 985.0, 645.0, 0.0, 0.0, 1.0]
    camera_info.d = MODELS[distortion_model].tolist()

    optimized = camera_lidar_calibrate_intrinsics(points, pixels, camera_info)

    np.testing.assert_allclose(np.array(optimized.k).reshape(3, 3), K, atol=0.5)
    np.testing.assert_allclose(optimized.d, MODELS[distortion_model], atol=2e-3)
    assert optimized.distortion_model == distortion_model
    assert optimized.p[0] > 0 and optimized.p[5] > 0
