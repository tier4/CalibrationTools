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

import os
import subprocess
import sys

import pytest

pytest.importorskip("PySide2")
pytest.importorskip("ros2_numpy")
pytest.importorskip("tier4_sensor_calibration_msgs")

# Run in a subprocess since the failure mode is a segmentation fault of the interpreter
SCRIPT = """
import os
import sys
from unittest.mock import MagicMock

from PySide2.QtCore import QTimer
from PySide2.QtWidgets import QApplication
import numpy as np
from sensor_msgs.msg import CameraInfo
from tier4_calibration_views.image_view_ui import ImageViewUI

app = QApplication([])
ros_interface = MagicMock()
ros_interface.get_parent_to_child_transform.side_effect = lambda transform: transform
ui = ImageViewUI(ros_interface)
ui.resize(1200, 800)
ui.show()

camera_info = CameraInfo()
camera_info.width, camera_info.height = 1920, 1280
camera_info.distortion_model = sys.argv[1]
camera_info.d = [0.1, -0.01, 0.002, -0.0005]
camera_info.k = [1000.0, 0.0, 960.0, 0.0, 1000.0, 640.0, 0.0, 0.0, 1.0]
camera_info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
camera_info.p = [1000.0, 0.0, 960.0, 0.0, 0.0, 1000.0, 640.0, 0.0, 0.0, 0.0, 1.0, 0.0]
if sys.argv[2] == "error":
    ui.image_view.draw_pointcloud = MagicMock(side_effect=RuntimeError("overlay"))

image = np.zeros((1280, 1920, 3), np.uint8)
pointcloud = np.random.default_rng(0).random((2000, 4)) * [10, 6, 20, 100] + [-5, -3, 2, 0]
ticks = 0


def tick():
    global ticks
    ticks += 1
    ui.sensor_data_ros_callback(image, camera_info, pointcloud, 0.01)
    if ticks == 2:
        ui.transform_ros_callback(np.eye(4))
    if ticks == 8:
        ui.image_view.thread.quit()
        ui.image_view.thread.wait()
        drawn = ui.image_view.rendered_image.toImage()
        colored = any(
            drawn.pixelColor(x, y).value() > 0
            for x in range(5, drawn.width() - 5, 3)
            for y in range(5, drawn.height() - 5, 3)
        )
        print("source_set", ui.source_camera_info is not None)
        print("drawn", colored)
        print("errors", ros_interface.get_logger().error.call_count)
        print(ui.camera_info_source_status_text.toPlainText())
        sys.stdout.flush()
        os._exit(0)


timer = QTimer()
timer.timeout.connect(tick)
timer.start(100)
app.exec_()
"""


def run_view(distortion_model, mode="normal"):
    result = subprocess.run(
        [sys.executable, "-c", SCRIPT, distortion_model, mode],
        env={**os.environ, "QT_QPA_PLATFORM": "offscreen"},
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.returncode == 0, result.stderr
    return result.stdout


@pytest.mark.parametrize("distortion_model", ["plumb_bob", "equidistant"])
def test_view_draws_the_pointcloud(distortion_model):
    """An equidistant camera info used to be dropped, which crashed the view once the tf came."""
    output = run_view(distortion_model)
    assert "source_set True" in output
    assert "drawn True" in output


def test_view_reports_an_unsupported_model():
    """Without a usable camera info the view keeps running, and says once why there is no overlay."""
    output = run_view("double_sphere")
    assert "source_set False" in output
    assert "errors 1\n" in output
    assert "unsupported distortion model 'double_sphere'" in output


def test_view_survives_a_drawing_error():
    """An exception that leaves the QPainter active makes Qt crash the process."""
    assert "drawn False" in run_view("plumb_bob", "error")


def test_rectified_images_use_the_pinhole_model():
    """use_rectified raised a TypeError, and P describes a pinhole camera even for fisheye lenses."""
    from unittest.mock import MagicMock

    from sensor_msgs.msg import CameraInfo
    from tier4_calibration_views.image_view_ros_interface import ImageViewRosInterface

    camera_info = CameraInfo()
    camera_info.header.frame_id = "camera"
    camera_info.distortion_model = "equidistant"
    camera_info.d = [0.1, -0.01, 0.002, -0.0005]
    camera_info.p = [900.0, 0.0, 950.0, 0.0, 0.0, 910.0, 630.0, 0.0, 0.0, 0.0, 1.0, 0.0]
    interface = MagicMock(image_frame="camera", use_rectified=True)

    ImageViewRosInterface.camera_info_callback(interface, camera_info)

    assert interface.camera_info.distortion_model == "plumb_bob"
    assert list(interface.camera_info.d) == [0.0] * 5
    assert list(interface.camera_info.k) == [900.0, 0.0, 950.0, 0.0, 910.0, 630.0, 0.0, 0.0, 1.0]
