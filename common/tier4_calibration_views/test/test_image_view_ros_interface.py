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

import threading
from unittest.mock import MagicMock

from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image

pytest.importorskip("ros2_numpy")
pytest.importorskip("tier4_sensor_calibration_msgs")

from tier4_calibration_views import image_view_ros_interface  # noqa: E402
from tier4_calibration_views.image_view_ros_interface import ImageViewRosInterface  # noqa: E402


def make_interface():
    """Interface whose UI callbacks record if another thread could take its lock meanwhile."""
    interface = MagicMock(lock=threading.RLock(), image_frame="camera", lidar_frame="lidar")
    lock_was_free = []

    def ui_callback(*args):
        def try_lock():
            acquired = interface.lock.acquire(blocking=False)
            if acquired:
                interface.lock.release()
            lock_was_free.append(acquired)

        thread = threading.Thread(target=try_lock)
        thread.start()
        thread.join()

    interface.transform_callback.side_effect = ui_callback
    interface.sensor_data_callback.side_effect = ui_callback
    return interface, lock_was_free


def test_transform_is_notified_without_the_lock():
    """The UI froze when it asked for a transform, with its lock held, during this callback."""
    interface, lock_was_free = make_interface()
    transform = TransformStamped()
    transform.transform.translation.x = 1.0
    interface.tf_buffer.lookup_transform.return_value = transform

    ImageViewRosInterface.timer_callback(interface)

    assert lock_was_free == [True]
    assert interface.transform_callback.call_args[0][0][0, 3] == 1.0


def test_sensor_data_is_notified_without_the_lock(monkeypatch):
    """Same deadlock as the transform, with the synchronized image and pointcloud."""
    interface, lock_was_free = make_interface()
    dtype = [("x", "f4"), ("y", "f4"), ("z", "f4")]
    monkeypatch.setattr(
        image_view_ros_interface.ros2_numpy,
        "numpify",
        lambda msg: np.zeros(5, dtype=dtype),
        raising=False,
    )
    image = np.zeros((4, 6, 3), np.uint8)
    interface.use_compressed = False
    interface.bridge.imgmsg_to_cv2.return_value = image
    interface.camera_info = CameraInfo(width=6)
    interface.delay_tolerance = 0.06
    interface.image_queue = [Image()]
    interface.pointcloud_queue = [Image()]  # only the header is used

    ImageViewRosInterface.check_sync(interface)

    assert lock_was_free == [True]
    sent_image, sent_camera_info, sent_points, _ = interface.sensor_data_callback.call_args[0]
    assert sent_image is image
    assert sent_camera_info.width == 6
    assert sent_points.shape == (5, 4)
    assert interface.image_queue == [] and interface.pointcloud_queue == []
