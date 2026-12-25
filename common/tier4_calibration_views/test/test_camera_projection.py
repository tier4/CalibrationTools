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

import cv2
import numpy as np
import pytest
from tier4_calibration_views.camera_projection import compute_critical_r2
from tier4_calibration_views.camera_projection import project_points
from tier4_calibration_views.camera_projection import solve_pnp

K = np.array([[1000.0, 0.0, 960.0], [0.0, 1000.0, 640.0], [0.0, 0.0, 1.0]])
D = np.array([0.1, -0.01, 0.002, -0.0005])
RVEC = np.array([0.1, -0.2, 0.05])
TVEC = np.array([0.3, -0.1, 0.2])


def make_points(num=30, max_angle_deg=60.0):
    rng = np.random.default_rng(0)
    angle = np.radians(rng.uniform(5.0, max_angle_deg, num))
    azimuth = rng.uniform(0.0, 2 * np.pi, num)
    ray = np.stack(
        [np.sin(angle) * np.cos(azimuth), np.sin(angle) * np.sin(azimuth), np.cos(angle)], axis=1
    )
    camera_points = ray * rng.uniform(3.0, 20.0, (num, 1))
    rotation, _ = cv2.Rodrigues(RVEC)
    return (camera_points - TVEC) @ rotation


def test_equidistant_projection_follows_the_model():
    """Equidistant points follow theta_d, not the pinhole model (58 px off at 30 degrees)."""
    theta = np.radians(30.0)
    theta_d = theta * (1 + D @ [theta**2, theta**4, theta**6, theta**8])
    projected = project_points(
        np.array([[np.tan(theta), 0.0, 1.0]]), np.zeros(3), np.zeros(3), K, D, "equidistant"
    )
    np.testing.assert_allclose(projected, [[1000.0 * theta_d + 960.0, 640.0]], atol=1e-6)


def test_pinhole_projection_is_unchanged():
    """Pinhole models keep giving the result of cv2.projectPoints."""
    d = np.array([-0.1, 0.01, 0.001, 0.0, 0.0])
    points = make_points()
    expected, _ = cv2.projectPoints(points, RVEC, TVEC, K, d)
    np.testing.assert_array_equal(
        project_points(points, RVEC, TVEC, K, d, "plumb_bob"), expected.reshape(-1, 2)
    )


@pytest.mark.parametrize("flags", [cv2.SOLVEPNP_ITERATIVE, cv2.SOLVEPNP_SQPNP])
@pytest.mark.parametrize(
    "distortion_model, d", [("equidistant", D), ("plumb_bob", np.array([-0.1, 0.01, 0, 0, 0]))]
)
def test_solve_pnp_recovers_the_pose(distortion_model, d, flags):
    """The pose is wrong when fisheye coefficients are given to cv2.solvePnP."""
    points = make_points(max_angle_deg=60.0 if distortion_model == "equidistant" else 35.0)
    pixels = project_points(points, RVEC, TVEC, K, d, distortion_model)
    retval, rvec, tvec = solve_pnp(points, pixels, K, d, distortion_model, flags)
    assert retval
    np.testing.assert_allclose(rvec.ravel(), RVEC, atol=1e-4)
    np.testing.assert_allclose(tvec.ravel(), TVEC, atol=1e-3)


def test_solve_pnp_rejects_pixels_outside_of_the_model():
    """cv2.fisheye.undistortPoints returns arbitrary points there, which would spoil the pose."""
    points = make_points()
    pixels = project_points(points, RVEC, TVEC, K, D, "equidistant")
    pixels[0] = [9000.0, 640.0]
    with pytest.raises(ValueError, match="outside of the valid area"):
        solve_pnp(points, pixels, K, D, "equidistant", cv2.SOLVEPNP_ITERATIVE)


def test_critical_r2_is_where_the_distorted_radius_folds():
    """Points past the fold would be drawn over unrelated parts of the image."""
    # theta * (1 - theta^2 / 3 / 0.64) has its maximum at theta = 0.8
    d = np.array([-1.0 / (3 * 0.64), 0.0, 0.0, 0.0])
    np.testing.assert_allclose(compute_critical_r2(d, "equidistant"), np.tan(0.8) ** 2)
    assert compute_critical_r2(np.zeros(4), "equidistant") == np.inf
    # r * (1 - r^2 / 3) has its maximum at r = 1
    np.testing.assert_allclose(
        compute_critical_r2(np.array([-1.0 / 3, 0, 0, 0, 0]), "plumb_bob"), 1.0
    )
