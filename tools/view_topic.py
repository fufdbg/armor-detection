#!/usr/bin/env python3
"""Minimal topic viewer that always subscribes with SensorDataQoS (best effort).

rqt_image_view may subscribe reliably, in which case it shows nothing for the
best-effort image topics published here. This viewer avoids that pitfall.

  python3 tools/view_topic.py --topic /image_raw
  python3 tools/view_topic.py --topic /armor_detection/panel --width 1200

Press q or Esc to quit.
"""
import argparse
import sys

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/armor_detection/panel')
    ap.add_argument('--width', type=int, default=1200)
    args = ap.parse_args()

    rclpy.init()
    node = Node('topic_viewer')
    bridge = CvBridge()
    latest = {'image': None}

    def on_image(msg):
        try:
            latest['image'] = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            print('conversion failed:', exc, file=sys.stderr)

    node.create_subscription(Image, args.topic, on_image, qos_profile_sensor_data)
    cv2.namedWindow('viewer', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('viewer', args.width, int(args.width * 0.7))

    print(f'viewing {args.topic} (best effort); press q or Esc to quit')
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.02)
        image = latest['image']
        if image is not None:
            scale = args.width / max(1, image.shape[1])
            shown = cv2.resize(image, None, fx=scale, fy=scale)
            cv2.imshow('viewer', shown)
        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord('q')):
            break

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
