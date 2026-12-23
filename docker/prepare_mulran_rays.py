#!/usr/bin/env python3
"""Convert MulRan radar "ray" CSV files into the polar_oxford_form PNGs that ORORA reads.

Same layout as mulran2oxfordFormat.m of MulRan's file player: 8 bytes ray time (ns),
2 bytes encoder count (of 5600), 1 byte valid flag, then the 3360 range bins.
"""
import argparse
import os

import cv2
import numpy as np


def convert(src, dst):
    with open(src) as f:
        rows = [line.rstrip().split(",") for line in f if line.strip()]
    times = np.array([int(r[0]) for r in rows], dtype="<i8")
    encoder = np.array([int(r[2]) for r in rows], dtype="<u2")
    power = np.array([r[4:] for r in rows], dtype=np.float32).round().astype(np.uint8)
    n = len(rows)
    header = np.hstack([times.view(np.uint8).reshape(n, 8),
                        encoder.view(np.uint8).reshape(n, 2),
                        np.full((n, 1), 255, np.uint8)])
    cv2.imwrite(dst, np.hstack([header, power]))
    return power.shape


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ray_dir")
    parser.add_argument("out_dir")
    args = parser.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    names = sorted(n for n in os.listdir(args.ray_dir) if n.endswith(".csv"))
    shapes = {convert(os.path.join(args.ray_dir, n), os.path.join(args.out_dir, n[:-4] + ".png"))
              for n in names}
    print("[prepare] %d scans converted, azimuths x bins: %s" % (len(names), sorted(shapes)))


if __name__ == "__main__":
    main()
