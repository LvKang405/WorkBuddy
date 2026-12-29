#!/usr/bin/env python3
"""Robust offline chessboard calibration with outlier rejection.

Detects corners once for all photos, then iteratively drops views whose
reprojection error exceeds a threshold. Outputs FAST-Calib2 intrinsics.

Usage:
  python3 calibrate_robust.py /path/to/photos --size 10x15 --square 0.015
"""
import argparse
import glob
import os
import sys

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--size", default="10x15", help="interior corners NxM")
    ap.add_argument("--square", type=float, default=0.015, help="square size in meters")
    ap.add_argument("--thresh", type=float, default=2.0, help="outlier error threshold in px")
    ap.add_argument("--max-views", type=int, default=80, help="max views in final optimization")
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    cols, rows = (int(x) for x in args.size.lower().replace("x", " ").split())
    pattern = (cols, rows)
    files = sorted(set(glob.glob(os.path.join(args.folder, "*.png")) +
                       glob.glob(os.path.join(args.folder, "*.jpg"))))
    if not files:
        sys.exit("No images found")

    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * args.square

    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    O, I, names, size_ref = [], [], [], None
    for f in files:
        g = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if g is None:
            continue
        if size_ref is None:
            size_ref = (g.shape[1], g.shape[0])
        elif (g.shape[1], g.shape[0]) != size_ref:
            continue
        ok, c = cv2.findChessboardCorners(g, pattern, flags=flags)
        if not ok:
            continue
        c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1), crit)
        O.append(objp)
        I.append(c)
        names.append(os.path.basename(f))
    print("Detected corners in %d / %d images, resolution %dx%d"
          % (len(O), len(files), size_ref[0], size_ref[1]), flush=True)
    if len(O) < 10:
        sys.exit("Too few valid views")

    # Seed with a small evenly-spaced subset for fast initial solve
    seed = np.linspace(0, len(O) - 1, 30).astype(int)
    rms, K, dist, _, _ = cv2.calibrateCamera(
        [O[i] for i in seed], [I[i] for i in seed], size_ref, None, None)
    print("Seed RMS: %.3f px" % rms, flush=True)

    for it in range(4):
        errs = []
        for o, im in zip(O, I):
            rv, tv = _pose(o, im, K, dist, size_ref)
            proj, _ = cv2.projectPoints(o, rv, tv, K, dist)
            e = np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - im.reshape(-1, 2)) ** 2, axis=1)))
            errs.append(e)
        errs = np.array(errs)
        keep = np.where(errs <= args.thresh)[0]
        print("Iter %d: good=%d/%d  median=%.3f  thresh=%.1f"
              % (it + 1, len(keep), len(O), np.median(errs), args.thresh), flush=True)
        if len(keep) < 10:
            break
        # For the final solve cap view count evenly across the ordered good set
        if len(keep) > args.max_views:
            keep = keep[np.linspace(0, len(keep) - 1, args.max_views).astype(int)]
        rms, K, dist, _, _ = cv2.calibrateCamera(
            [O[i] for i in keep], [I[i] for i in keep], size_ref, None, None)
        print("  -> new RMS %.3f px, fx=%.2f fy=%.2f cx=%.2f cy=%.2f"
              % (rms, K[0, 0], K[1, 1], K[0, 2], K[1, 2]), flush=True)

    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    k1, k2, p1, p2 = dist.ravel()[:4]
    result = (
        "# FAST-Calib2 camera intrinsics (from %d photos, RMS %.3f px)\n"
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
    ) % (len(keep), rms, size_ref[0], size_ref[1], fx, fy, cx, cy, k1, k2, p1, p2)

    print("\n===== Final result =====")
    print(result, end="")
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(result)
        print("Saved to %s" % args.out)


def _pose(o, im, K, dist, size_ref):
    ok, rv, tv = cv2.solvePnP(o, im.reshape(-1, 1, 2).astype(np.float64), K, dist)
    return rv, tv


if __name__ == "__main__":
    main()
