#!/usr/bin/env python3
"""Extract one image frame from a ROS bag for FAST-Calib2 calibration.

FAST-Calib2 does NOT read image topics from the bag: it calls cv::imread on
image_path, and its rosbag::View only queries lidar_topic. So if you record
both lidar and image topics together, you still need to export one frame to
a standalone .bmp/.png file.

Usage:
    python3 extract_image_from_bag.py mid.bag /camera/image_raw mid.bmp
    python3 extract_image_from_bag.py mid.bag /camera/image_raw mid.bmp --index 5 --width 640 --height 480
"""

import argparse
import os
import sys

import cv2
import rosbag
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("bag", help="Input ROS bag path")
    ap.add_argument("topic", help="Image topic inside the bag, e.g. /camera/image_raw")
    ap.add_argument("output", help="Output image path (.bmp or .png)")
    ap.add_argument("--index", type=int, default=0,
                    help="0-based frame index to extract (default: 0)")
    ap.add_argument("--width", type=int, default=0,
                    help="Expected width (0 = no check, recommend 640)")
    ap.add_argument("--height", type=int, default=0,
                    help="Expected height (0 = no check, recommend 480)")
    args = ap.parse_args()

    if args.index < 0:
        sys.exit("ERROR: --index must be >= 0")

    out_dir = os.path.dirname(os.path.abspath(args.output))
    if out_dir and not os.path.isdir(out_dir):
        os.makedirs(out_dir)

    bridge = CvBridge()
    count = 0
    found = False
    try:
        bag = rosbag.Bag(args.bag, "r")
    except Exception as e:
        sys.exit("ERROR: cannot open bag %s: %s" % (args.bag, e))

    try:
        info = bag.get_type_and_topic_info().topics
        if args.topic not in info:
            sys.exit("ERROR: topic %s not in bag. Available topics:\n  %s" %
                     (args.topic, "\n  ".join(sorted(info.keys()))))
        total = info[args.topic].message_count
        print("Bag topic %s: %d image messages, extracting index %d" %
              (args.topic, total, args.index))

        for topic_name, msg, t in bag.read_messages(topics=[args.topic]):
            if count == args.index:
                img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                h, w = img.shape[:2]
                print("Frame stamp=%.3f, resolution=%dx%d" %
                      (t.to_sec(), w, h))
                if args.width and w != args.width:
                    sys.exit("ERROR: width %d != expected %d. Do NOT resize; "
                             "fix camera_width or capture resolution." %
                             (w, args.width))
                if args.height and h != args.height:
                    sys.exit("ERROR: height %d != expected %d. Do NOT resize; "
                             "fix camera_height or capture resolution." %
                             (h, args.height))
                if not cv2.imwrite(args.output, img):
                    sys.exit("ERROR: failed to write %s" % args.output)
                print("Saved: %s" % args.output)
                found = True
                break
            count += 1
    finally:
        bag.close()

    if not found:
        sys.exit("ERROR: only %d frames in %s, cannot extract index %d" %
                 (count, args.topic, args.index))


if __name__ == "__main__":
    main()
