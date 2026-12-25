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

"""
Projection, PnP and refinement for the camera models of sensor_msgs/CameraInfo.

plumb_bob / rational_polynomial use the pinhole functions of OpenCV; equidistant (Kannala-Brandt,
4 coefficients) uses cv2.fisheye. The coefficients of the two families are not interchangeable:
cv2.projectPoints reads 4 coefficients as (k1, k2, p1, p2) and silently returns wrong pixels.
"""

import cv2
import numpy as np

EQUIDISTANT = "equidistant"
PINHOLE_MODELS = ("plumb_bob", "rational_polynomial")
SUPPORTED_DISTORTION_MODELS = PINHOLE_MODELS + (EQUIDISTANT,)

# Columns of the cv2.fisheye.projectPoints jacobian: f(2), c(2), k(4), rvec(3), tvec(3), alpha
FISHEYE_POSE_COLUMNS = list(range(8, 14))
FISHEYE_INTRINSICS_COLUMNS = [0, 1, 2, 3, 4, 5]  # fx, fy, cx, cy, k1, k2


def project_points(object_points, rvec, tvec, k, d, distortion_model):
    """Project (N, 3) points to (N, 2) distorted pixels."""
    if distortion_model == EQUIDISTANT:
        # cv2.fisheye rejects non-contiguous arrays, e.g., a column of a transformation matrix
        projected, _ = cv2.fisheye.projectPoints(
            np.ascontiguousarray(object_points, dtype=np.float64).reshape(-1, 1, 3),
            np.ascontiguousarray(rvec, dtype=np.float64).reshape(3, 1),
            np.ascontiguousarray(tvec, dtype=np.float64).reshape(3, 1),
            k,
            d,
        )
    else:
        projected, _ = cv2.projectPoints(object_points, rvec, tvec, k, d)

    return projected.reshape(-1, 2)


def compute_critical_r2(d, distortion_model):
    """
    Smallest (x^2 + y^2) / z^2 at which the distorted radius starts decreasing (inf if none).

    Points beyond it fold back into the image and must not be drawn.
    """
    d = np.asarray(d, dtype=np.float64).flatten()

    if distortion_model == EQUIDISTANT:
        # d/dtheta of theta * (1 + k1*theta^2 + k2*theta^4 + k3*theta^6 + k4*theta^8)
        k1, k2, k3, k4 = d
        theta2 = _min_positive_root([9 * k4, 7 * k3, 5 * k2, 3 * k1, 1])
        theta = np.sqrt(theta2)
        return np.tan(theta) ** 2 if theta < 0.5 * np.pi else np.inf

    if d.shape[0] < 2:
        return np.inf

    # Calculate critical r^2, such that the distorted radial coordinate
    # r*(1+k1*r^2+k2*r^4+k3*r^6)/(1+k4*r^2+k5*r^4+k6*r^6) starts decreasing.
    # Note that if p1, p2 (tangential distortion) are non-zero,
    # then the 'folding boundary' cannot be determined by r^2 alone,
    # and this calculation is only an approximation.
    k1, k2 = d[0:2]
    k3 = d[4] if d.shape[0] >= 5 else 0
    k4, k5, k6 = d[5:8] if d.shape[0] >= 8 else (0, 0, 0)

    return _min_positive_root(
        [
            k3 * k6,
            3 * k3 * k5 - k2 * k6,
            5 * k3 * k4 + k2 * k5 - 3 * k1 * k6,
            7 * k3 + 3 * k2 * k4 - k1 * k5 - 5 * k6,
            5 * k2 + k1 * k4 - 3 * k5,
            3 * k1 - k4,
            1,
        ]
    )


def _min_positive_root(coeffs):
    roots = np.roots(coeffs)
    real_roots = roots[np.isclose(roots.imag, 0.0)].real
    positive_roots = real_roots[real_roots > 0.0]
    return np.min(positive_roots) if len(positive_roots) > 0 else np.inf


def solve_pnp(object_points, image_points, k, d, distortion_model, flags):
    """Pose (retval, rvec, tvec) from (N, 3) points and their (N, 2) distorted pixels."""
    if distortion_model != EQUIDISTANT:
        return cv2.solvePnP(object_points, image_points, k, d, flags=flags)

    # cv2.solvePnP has no fisheye model: solve on the undistorted, normalized points
    normalized = cv2.fisheye.undistortPoints(image_points.reshape(-1, 1, 2), k, d).reshape(-1, 2)

    # undistortPoints returns arbitrary values for pixels that the model cannot produce
    rays = np.column_stack([normalized, np.ones(len(normalized))])
    error = np.linalg.norm(
        project_points(rays, np.zeros(3), np.zeros(3), k, d, distortion_model) - image_points,
        axis=1,
    )
    invalid = ~(error < 1.0)
    if invalid.any():
        raise ValueError(
            f"Pixels outside of the valid area of the equidistant model: {image_points[invalid]}"
        )

    retval, rvec, tvec = cv2.solvePnP(object_points, normalized, np.eye(3), None, flags=flags)

    if retval and flags == cv2.SOLVEPNP_ITERATIVE:
        # As in the pinhole case, the iterative method minimizes the error in distorted pixels
        _, _, rvec, tvec = refine_fisheye(
            object_points, image_points, k, d, rvec, tvec, FISHEYE_POSE_COLUMNS
        )

    return retval, rvec, tvec


def refine_fisheye(object_points, image_points, k, d, rvec, tvec, free_columns, max_iters=100):
    """
    Minimize the reprojection error (Levenberg-Marquardt) over the given jacobian columns.

    cv2.fisheye.calibrate is not used since it initializes the pose from a homography, i.e., it
    needs planar targets. Returns the refined (k, d, rvec, tvec).
    """
    object_points = np.asarray(object_points, dtype=np.float64).reshape(-1, 1, 3)
    image_points = np.asarray(image_points, dtype=np.float64).reshape(-1, 2)

    def unpack(params):
        fx, fy, cx, cy = params[0:4]
        new_k = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
        return new_k, params[4:8], params[8:11].reshape(3, 1), params[11:14].reshape(3, 1)

    def evaluate(params):
        new_k, new_d, new_rvec, new_tvec = unpack(params)
        projected, jacobian = cv2.fisheye.projectPoints(
            object_points, new_rvec, new_tvec, new_k, new_d
        )
        residual = (projected.reshape(-1, 2) - image_points).reshape(-1)
        return residual, jacobian[:, free_columns]

    params = np.concatenate(
        [[k[0, 0], k[1, 1], k[0, 2], k[1, 2]], np.ravel(d), np.ravel(rvec), np.ravel(tvec)]
    ).astype(np.float64)
    residual, jacobian = evaluate(params)
    damping = 1e-3

    for _ in range(max_iters):
        hessian = jacobian.T @ jacobian
        gradient = jacobian.T @ residual
        step = np.linalg.lstsq(
            hessian + damping * np.diag(np.diag(hessian)), -gradient, rcond=None
        )[0]
        new_params = params.copy()
        new_params[free_columns] += step
        new_residual, new_jacobian = evaluate(new_params)

        cost, new_cost = residual @ residual, new_residual @ new_residual
        if new_cost < cost:
            params, residual, jacobian = new_params, new_residual, new_jacobian
            damping = max(damping * 0.1, 1e-12)
            if cost - new_cost <= 1e-12 * cost:
                break
        else:
            damping *= 10.0
            if damping > 1e12:
                break

    return unpack(params)
