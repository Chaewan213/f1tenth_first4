"""Capture one ROS BEV frame and its HSV mask without moving the vehicle."""
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    rclpy.init()
    node = rclpy.create_node('c2_save_mask')
    bridge = CvBridge()
    saved = []
    output = Path.home() / 'c2_bev_mask.png'

    def callback(msg):
        image = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([18, 50, 60], np.uint8),
                           np.array([36, 255, 255], np.uint8))
        view = np.hstack([image, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)])
        if not cv2.imwrite(str(output), view):
            raise RuntimeError('Could not save image: ' + str(output))
        print('MASK_PIXELS:', cv2.countNonZero(mask), flush=True)
        print('SAVED:', output, flush=True)
        saved.append(True)

    sub = node.create_subscription(
        Image, '/c2_check/debug_bev', callback, qos_profile_sensor_data)
    print('Waiting up to 30 seconds for /c2_check/debug_bev ...', flush=True)
    deadline = time.monotonic() + 30
    try:
        while not saved and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
        if not saved:
            print('NO_IMAGE: Check that the bag player and model node are running.', flush=True)
    except KeyboardInterrupt:
        print('Cancelled.', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if saved else 1


if __name__ == '__main__':
    raise SystemExit(main())
