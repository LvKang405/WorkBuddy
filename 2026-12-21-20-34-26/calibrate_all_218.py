#!/usr/bin/env python3
"""Full calibration using ALL valid views, no outlier rejection, no subsampling."""
import glob
import os
import sys
import time

import cv2
import numpy as np

FOLDER = "/mnt/f/Data/Lite3/merged_png"
COLS, ROWS = 10, 15
SQUARE = 0.015
CACHE = "/root/corners_218.npz"


def detect():
    files = sorted(glob.glob(os.path.join(FOLDER, "*.png")))
    objp = np.zeros((COLS * ROWS, 3), np.float32)
    objp[:, :2] = np.mgrid[0:COLS, 0:ROWS].T.reshape(-1, 2) * SQUARE
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    O, I, names = [], [], []
    t0 = time.time()
    for f in files:
        g = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if g is None:
            continue
        ok, c = cv2.findChessboardCorners(g, (COLS, ROWS), flags=flags)
        if not ok:
            continue
        c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1), crit)
        O.append(objp)
        I.append(c)
        names.append(os.path.basename(f))
    print("Detected %d/%d views in %.1fs" % (len(O), len(files), time.time() - t0), flush=True)
    np.savez(CACHE, O=np.array(O), I=np.array(I), names=np.array(names))
    return np.array(O), np.array(I), names


def main():
    if os.path.exists(CACHE):
        z = np.load(CACHE, allow_pickle=True)
        O, I, names = z["O"], z["I"], list(z["names"])
        print("Loaded cached corners: %d views" % len(O), flush=True)
    else:
        O, I, names = detect()

    size_ref = (640, 480)
    t0 = time.time()
    print("Running calibrateCamera on ALL %d views ..." % len(O), flush=True)
    rms, K, dist, rv, tv = cv2.calibrateCamera(
        list(O), list(I), size_ref, None, None)
    print("Done in %.1fs" % (time.time() - t0), flush=True)

    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    k1, k2, p1, p2 = dist.ravel()[:4]

    result = (
        "# FAST-Calib2 intrinsics: ALL %d views, no outlier rejection\n"
        "# RMS reprojection error: %.4f px\n"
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
    ) % (len(O), rms, size_ref[0], size_ref[1], fx, fy, cx, cy, k1, k2, p1, p2)

    print("\nRMS = %.4f px" % rms)
    print(result, end="")
    out = "/root/intrinsics_all218.yaml"
    with open(out, "w", encoding="utf-8") as f:
        f.write(result)
    print("Saved to " + out, flush=True)


if __name__ == "__main__":
    main()
