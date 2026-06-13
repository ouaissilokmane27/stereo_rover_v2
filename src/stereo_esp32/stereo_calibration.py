#!/usr/bin/env python3
"""
Stereo Calibration Tool - ESP32-CAM
Capture chessboard images from both cameras and compute:
  - Intrinsic parameters (K, D) per camera
  - Extrinsic parameters (R, T) between cameras
  - Rectification maps
  - Q reprojection matrix

Usage:
    python3 stereo_calibration.py \
        --left  http://10.36.190.240/capture \
        --right http://10.36.190.55/capture \
        --rows 6 --cols 9 --square 0.025
"""

import cv2
import numpy as np
import requests
import argparse
import os
import json
from pathlib import Path


def fetch_frame(url: str) -> np.ndarray | None:
    """Grab a single JPEG from an ESP32-CAM /capture endpoint."""
    try:
        resp = requests.get(url, timeout=5)
        arr  = np.frombuffer(resp.content, np.uint8)
        return cv2.imdecode(arr, cv2.IMREAD_COLOR)
    except Exception as e:
        print(f'Error fetching {url}: {e}')
        return None


def collect_images(left_url, right_url, save_dir, n_images=30):
    """Interactively capture calibration image pairs."""
    Path(save_dir).mkdir(parents=True, exist_ok=True)
    count = 0
    print(f'\nPress SPACE to capture, Q to quit. Need {n_images} pairs.')
    while count < n_images:
        left  = fetch_frame(left_url)
        right = fetch_frame(right_url)
        if left is None or right is None:
            continue
        preview = np.hstack([
            cv2.resize(left,  (320, 240)),
            cv2.resize(right, (320, 240))
        ])
        cv2.putText(preview, f'Captured: {count}/{n_images}',
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,0), 2)
        cv2.imshow('Stereo Calibration — L | R', preview)
        key = cv2.waitKey(1) & 0xFF
        if key == ord(' '):
            cv2.imwrite(f'{save_dir}/left_{count:03d}.jpg',  left)
            cv2.imwrite(f'{save_dir}/right_{count:03d}.jpg', right)
            print(f'  Saved pair {count}')
            count += 1
        elif key == ord('q'):
            break
    cv2.destroyAllWindows()
    return count


def calibrate(save_dir, rows, cols, square_size, image_size=(320, 240)):
    """Run stereo calibration and save parameters."""
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-6)

    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_size

    obj_points, left_points, right_points = [], [], []
    used = 0

    left_files  = sorted(Path(save_dir).glob('left_*.jpg'))
    right_files = sorted(Path(save_dir).glob('right_*.jpg'))

    for lf, rf in zip(left_files, right_files):
        img_l = cv2.imread(str(lf))
        img_r = cv2.imread(str(rf))
        gray_l = cv2.cvtColor(cv2.resize(img_l, image_size), cv2.COLOR_BGR2GRAY)
        gray_r = cv2.cvtColor(cv2.resize(img_r, image_size), cv2.COLOR_BGR2GRAY)

        ret_l, corners_l = cv2.findChessboardCorners(gray_l, (cols, rows), None)
        ret_r, corners_r = cv2.findChessboardCorners(gray_r, (cols, rows), None)

        if ret_l and ret_r:
            corners_l = cv2.cornerSubPix(gray_l, corners_l, (11,11), (-1,-1), criteria)
            corners_r = cv2.cornerSubPix(gray_r, corners_r, (11,11), (-1,-1), criteria)
            obj_points.append(objp)
            left_points.append(corners_l)
            right_points.append(corners_r)
            used += 1
            print(f'  ✓ {lf.name}')
        else:
            print(f'  ✗ {lf.name} — corners not found')

    print(f'\nUsing {used} valid pairs for calibration...')
    if used < 10:
        print('⚠  Need at least 10 pairs — capture more images.')
        return None

    # Individual calibration
    ret_l, K_l, D_l, _, _ = cv2.calibrateCamera(
        obj_points, left_points, image_size, None, None)
    ret_r, K_r, D_r, _, _ = cv2.calibrateCamera(
        obj_points, right_points, image_size, None, None)

    # Stereo calibration
    flags = (cv2.CALIB_FIX_INTRINSIC)
    ret_s, K_l, D_l, K_r, D_r, R, T, E, F = cv2.stereoCalibrate(
        obj_points, left_points, right_points,
        K_l, D_l, K_r, D_r, image_size,
        criteria=criteria, flags=flags
    )

    # Stereo rectification
    R_l, R_r, P_l, P_r, Q, roi_l, roi_r = cv2.stereoRectify(
        K_l, D_l, K_r, D_r, image_size, R, T,
        alpha=0, flags=cv2.CALIB_ZERO_DISPARITY
    )

    baseline = abs(T[0][0])
    print(f'\n✅  Stereo RMS error : {ret_s:.4f}')
    print(f'   Baseline         : {baseline*100:.1f} cm')

    # Save as JSON (easy to load in stereo_node.py)
    params = {
        'image_size': list(image_size),
        'baseline_m': float(baseline),
        'left':  {'K': K_l.tolist(), 'D': D_l.tolist(),
                  'R': R_l.tolist(), 'P': P_l.tolist()},
        'right': {'K': K_r.tolist(), 'D': D_r.tolist(),
                  'R': R_r.tolist(), 'P': P_r.tolist()},
        'Q': Q.tolist(),
        'R': R.tolist(),
        'T': T.tolist(),
        'rms': float(ret_s)
    }
    out_path = os.path.join(save_dir, 'stereo_params.json')
    with open(out_path, 'w') as f:
        json.dump(params, f, indent=2)
    print(f'\n📄  Parameters saved → {out_path}')
    print('   Copy these values into stereo_node.py or the YAML config.')
    return params


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--left',    default='http://10.36.190.240/capture')
    ap.add_argument('--right',   default='http://10.36.190.55/capture')
    ap.add_argument('--dir',     default='calib_images')
    ap.add_argument('--rows',    type=int, default=6)
    ap.add_argument('--cols',    type=int, default=9)
    ap.add_argument('--square',  type=float, default=0.025, help='square size in metres')
    ap.add_argument('--n',       type=int, default=30, help='number of pairs to capture')
    ap.add_argument('--only-calibrate', action='store_true',
                    help='skip capture, use existing images in --dir')
    args = ap.parse_args()

    if not args.only_calibrate:
        collect_images(args.left, args.right, args.dir, args.n)

    calibrate(args.dir, args.rows, args.cols, args.square)


if __name__ == '__main__':
    main()
