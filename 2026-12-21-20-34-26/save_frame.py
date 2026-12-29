#!/usr/bin/env python3
"""Save one frame from a ROS image topic for FAST-Calib2 calibration.

Usage:
    python3 save_frame.py /camera/image_raw /path/to/mid.bmp [--width 640 --height 480 --timeout 30]

Notes:
    - FAST-Calib2 reads the image with cv::imread and validates its resolution
      against camera_width / camera_height in qr_params.yaml.
    - Make sure the sensor and target are static while recording the bag and
      capturing this frame; the two are not timestamp-matched by the algorithm.
"""

import argparse
import os
import sys
import time

import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("topic", help="ROS image topic, e.g. /camera/image_raw")
    ap.add_argument("output", help="Output image path (.bmp or .png)")
    ap.add_argument("--width", type=int, default=0,
                    help="Expected image width (0 = no check, recommend 640)")
    ap.add_argument("--height", type=int, default=0,
                    help="Expected image height (0 = no check, recommend 480)")
    ap.add_argument("--timeout", type=float, default=30.0,
                    help="Seconds to wait for the first frame")
    args = ap.parse_args()

    out_dir = os.path.dirname(os.path.abspath(args.output))
    if out_dir and not os.path.isdir(out_dir):
        os.makedirs(out_dir)

    rospy.init_node("save_calib_frame", anonymous=True)
    bridge = CvBridge()
    received = {"img": None, "stamp": None}

    def callback(msg):
        if received["img"] is None:
            try:
                cv_img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            except Exception as e:
                rospy.logerr("cv_bridge conversion failed: %s" % e)
                return
            received["img"] = cv_img
            received["stamp"] = msg.header.stamp

    sub = rospy.Subscriber(args.topic, Image, callback, queue_size=1)
    rospy.loginfo("Waiting for one frame on %s (timeout %.1fs)..." %
                  (args.topic, args.timeout))

    start = time.time()
    while not rospy.is_shutdown() and received["img"] is None:
        if time.time() - start > args.timeout:
            rospy.logerr("Timeout: no image received on %s" % args.topic)
            sub.unregister()
            sys.exit(1)
        time.sleep(0.05)

    img = received["img"]
    h, w = img.shape[:2]
    rospy.loginfo("Frame received: %dx%d, stamp=%.3f" %
                  (w, h, received["stamp"].to_sec() if received["stamp"] else 0.0))

    if args.width and w != args.width:
        rospy.logerr("Width mismatch: got %d, expected %d. Do NOT resize the "
                     "image; fix camera_width in qr_params.yaml or the capture "
                     "resolution instead." % (w, args.width))
        sub.unregister()
        sys.exit(2)
    if args.height and h != args.height:
        rospy.logerr("Height mismatch: got %d, expected %d. Do NOT resize the "
                     "image; fix camera_height in qr_params.yaml or the capture "
                     "resolution instead." % (h, args.height))
        sub.unregister()
        sys.exit(2)

    if not cv2.imwrite(args.output, img):
        rospy.logerr("Failed to write %s (check extension .bmp/.png)" % args.output)
        sub.unregister()
        sys.exit(3)

    rospy.loginfo("Saved: %s" % args.output)
    sub.unregister()


if __name__ == "__main__":
    main()
