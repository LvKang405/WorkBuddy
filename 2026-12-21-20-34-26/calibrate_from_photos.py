#!/usr/bin/env python3
"""Offline camera calibration from a folder of chessboard photos.

Produces intrinsics in the exact format FAST-Calib2 needs:
  fx fy cx cy + k1 k2 p1 p2  (k3 fixed to 0, OpenCV native order)

The underlying algorithm is cv2.calibrateCamera(), the same one used by
ROS camera_calibration / cameracalibrator.py. So results are equivalent.

Usage:
  python3 calibrate_from_photos.py /path/to/photos --size 8x6 --square 0.021

Outputs a YAML snippet you can paste into config/qr_params.yaml.
"""
import argparse
import glob
import os
import sys

import cv2
import numpy as np


IMAGE_EXTS = ("*.jpg", "*.jpeg", "*.png", "*.bmp", "*.tif", "*.tiff")


def collect_images(folder):
    paths = []
    for ext in IMAGE_EXTS:
        paths.extend(glob.glob(os.path.join(folder, ext)))
        paths.extend(glob.glob(os.path.join(folder, ext.upper())))
    return sorted(set(paths))


def main():
    ap = argparse.ArgumentParser(
        description="Calibrate camera intrinsics from photos for FAST-Calib2")
    ap.add_argument("folder", help="folder containing chessboard photos")
    ap.add_argument("--size", default="8x6",
                    help="interior corners as NxM (default: 8x6)")
    ap.add_argument("--square", type=float, default=0.021,
                    help="square side length in meters (default: 0.021)")
    ap.add_argument("--out", default="", help="optional path to save result YAML")
    ap.add_argument("--max-views", type=int, default=60,
                    help="max valid views used for optimization (default: 60, uniformly sampled)")
    ap.add_argument("--show", action="store_true",
                    help="show detected corners for each image (press any key)")
    args = ap.parse_args()

    try:
        cols, rows = (int(x) for x in args.size.lower().replace("x", " ").split())
    except ValueError:
        sys.exit("ERROR: --size must look like 8x6 (interior corners).")

    pattern = (cols, rows)
    images = collect_images(args.folder)
    if not images:
        sys.exit("ERROR: no images found in %s" % args.folder)
    print("Found %d images in %s" % (len(images), args.folder))

    # Object points: (0,0,0), (1,0,0), ... scaled by square size
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    objp *= args.square

    objpoints, imgpoints, used_files = [], [], []
    size_ref = None
    cb_flags = (cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    for path in images:
        img = cv2.imread(path)
        if img is None:
            print("  [skip] unreadable: %s" % os.path.basename(path))
            continue
        h, w = img.shape[:2]
        if size_ref is None:
            size_ref = (w, h)
        elif (w, h) != size_ref:
            print("  [skip] %s has resolution %dx%d != %dx%d"
                  % (os.path.basename(path), w, h, size_ref[0], size_ref[1]))
            continue

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, pattern, flags=cb_flags)
        if not found:
            print("  [skip] no board: %s" % os.path.basename(path))
            continue

        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        objpoints.append(objp)
        imgpoints.append(corners)
        used_files.append(path)
        print("  [ok]   %s (%d/%d)" % (os.path.basename(path),
                                       len(objpoints), len(images)), flush=True)

        if args.show:
            vis = img.copy()
            cv2.drawChessboardCorners(vis, pattern, corners, found)
            cv2.imshow("corners", vis)
            cv2.waitKey(300)

    if args.show:
        cv2.destroyAllWindows()

    n = len(objpoints)
    if n < 4:
        sys.exit("\nERROR: only %d valid views. Need at least 4 (recommend 15-25)."
                 % n)
    print("\nValid views detected: %d, resolution: %dx%d" % (n, size_ref[0], size_ref[1]))

    # Uniformly subsample to keep nonlinear optimization fast while retaining
    # the full pose coverage of the photo set.
    if args.max_views > 0 and n > args.max_views:
        idx = np.linspace(0, n - 1, args.max_views).astype(int)
        objpoints = [objpoints[i] for i in idx]
        imgpoints = [imgpoints[i] for i in idx]
        used_files = [used_files[i] for i in idx]
        print("Using %d uniformly sampled views for optimization" % len(objpoints),
              flush=True)
    print("Running calibrateCamera ...", flush=True)

    # OpenCV 4.2 returns 5 distortion coefficients [k1, k2, p1, p2, k3].
    # FAST-Calib2 uses the first 4 in exactly this order.
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, size_ref, None, None)

    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    k1, k2, p1, p2 = dist.ravel()[:4]

    result = (
        "# Paste these lines into config/qr_params.yaml (Camera intrinsics)\n"
        "# Resolution MUST equal the images you feed to FAST-Calib2.\n"
        "camera_width: %d\n"
        "camera_height: %d\n"
        "fx: %.15f\n"
        "fy: %.15f\n"
        "cx: %.15f\n"
        "cy: %.15f\n"
        "k1: %.15f\n"
        "k2: %.15f\n"
        "p1: %.15f\n"
        "p2: %.15f\n"
    ) % (size_ref[0], size_ref[1], fx, fy, cx, cy, k1, k2, p1, p2)

    print("\nRMS reprojection error: %.3f px  (clean run: < 0.5 px)" % rms)
    print("\n===== Paste into FAST-Calib2 config/qr_params.yaml =====")
    print(result, end="")

    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(result)
        print("Saved to %s" % args.out)


if __name__ == "__main__":
    main()
