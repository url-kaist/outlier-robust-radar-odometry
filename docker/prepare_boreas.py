#!/usr/bin/env python3
"""Convert a Boreas sequence (radar/*.png, applanix/radar_poses.csv) into ORORA's MulRan input.

Boreas uses the same Navtech polar encoding with 3360 bins, but stamps in microseconds:
file names and per-azimuth times are rewritten in nanoseconds. The relative ground truth
(gt/radar_odometry.csv) follows mulran_generate_gt: time of the second scan, x, y, yaw with
x forward, y left and z up (the Boreas radar frame is y right and z down, hence the signs).
"""
import argparse
import os

import cv2
import numpy as np


def rotation(roll, pitch, yaw):
    """Boreas (pyboreas) convention: C_enu_sensor = roll * pitch * yaw, passive matrices."""
    cr, sr, cp, sp, cy, sy = (np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch),
                              np.cos(yaw), np.sin(yaw))
    return (np.array([[1, 0, 0], [0, cr, sr], [0, -sr, cr]])
            @ np.array([[cp, 0, -sp], [0, 1, 0], [sp, 0, cp]])
            @ np.array([[cy, sy, 0], [-sy, cy, 0], [0, 0, 1]]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("boreas_dir")
    parser.add_argument("out_dir")
    args = parser.parse_args()
    polar_dir = os.path.join(args.out_dir, "polar_oxford_form")
    os.makedirs(polar_dir, exist_ok=True)
    os.makedirs(os.path.join(args.out_dir, "gt"), exist_ok=True)

    with open(os.path.join(args.boreas_dir, "applanix", "radar_poses.csv")) as f:
        next(f)
        rows = [line.strip().split(",") for line in f if line.strip()]
    poses = {}
    for r in rows:
        v = [float(x) for x in r[1:]]
        pose = np.eye(4)
        pose[:3, :3] = rotation(v[6], v[7], v[8])
        pose[:3, 3] = v[:3]
        poses[int(r[0])] = pose

    stamps = sorted(int(n[:-4]) for n in os.listdir(os.path.join(args.boreas_dir, "radar"))
                    if n.endswith(".png") and int(n[:-4]) in poses)
    with open(os.path.join(args.out_dir, "gt", "radar_odometry.csv"), "w") as gt:
        for i, t in enumerate(stamps):
            img = cv2.imread(os.path.join(args.boreas_dir, "radar", "%d.png" % t), cv2.IMREAD_GRAYSCALE)
            times = img[:, :8].copy().view("<i8") * 1000
            img[:, :8] = times.view(np.uint8)
            cv2.imwrite(os.path.join(polar_dir, "%d.png" % (t * 1000)), img)
            if i:
                rel = np.linalg.inv(poses[stamps[i - 1]]) @ poses[t]
                gt.write("%d,%.6f,%.6f,%.8f\n" % (t * 1000, rel[0, 3], -rel[1, 3],
                                                  -np.arctan2(rel[1, 0], rel[0, 0])))
    print("[prepare] %d Boreas scans converted" % len(stamps))


if __name__ == "__main__":
    main()
